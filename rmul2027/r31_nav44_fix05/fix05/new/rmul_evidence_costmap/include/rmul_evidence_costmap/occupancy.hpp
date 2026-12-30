#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace rmul_evidence_costmap
{
using Point = std::array<double, 3>;
constexpr unsigned Hit = 1, Free = 2, Near = 4, Protect = 8, NoReturn = 16, WeakNear = 32, NearAbsence = 64;

// Wire-only tag. NearAbsence is an internal trace bit, never a wire input.
constexpr unsigned UpperReturn = 64;
inline bool insideHistory(const Point & world,double x,double y,double resolution,
  double radius,int64_t now,int64_t hit,int64_t stamp,bool previouslyExcluded=false)
{
  if (!(radius>0.) || hit<=0 || now<stamp || (!previouslyExcluded && now-stamp>350000000LL) ||
      stamp-hit<500000000LL) {return false;}
  // Half diagonal covers voxel extent. Another 5 cm covers pose/grid offsets.
  return std::hypot(world[0]-x,world[1]-y)+resolution*.707107+.05<radius;
}
struct Key
{
  int x, y, z;
  bool operator==(const Key & other) const
  {return x == other.x && y == other.y && z == other.z;}
};
struct KeyHash
{
  size_t operator()(const Key & key) const
  {
    size_t h = std::hash<int>{}(key.x);
    h ^= std::hash<int>{}(key.y) + 0x9e3779b9 + (h << 6) + (h >> 2);
    h ^= std::hash<int>{}(key.z) + 0x9e3779b9 + (h << 6) + (h >> 2);
    return h;
  }
};
struct Ray
{
  Point endpoint, origin;
  unsigned flags{0};
};
struct Parameters
{
  double xy{0.05}, z{0.0625}, min_height{0.06}, max_height{0.85};
  double hit{0.85}, miss{0.15}, entry{1.0}, exit{0.3}, clip{2.0};
  double immature_decay{0.2}, recent_hit_hold{0.0}, min_range{0.1}, endpoint_margin{0.2}, max_range{5.0};
  double stale_hold_s{0.0}, stale_decay{0.0};
  unsigned maturity_hits{5};
  // Only enable with the live, unfiltered hit overlay.
  bool transient_floor_seed{false};
};
struct State
{
  struct Group { int64_t start{},end{}; unsigned native{},support{},frames{},levels{}; bool independent{}; } group;
  struct Surface {bool alone{}, joined{}; unsigned paths{},frames{},sectors{}; int64_t lastPath{},start{},end{};} surface;
  bool strong_support{false}, near_surface{false};
  struct Fringe {
    int64_t last{0}, first{0};
    unsigned frames{0}, sectors{0}, joint{0};
    bool column{false};
  } fringe;
  struct UpperProof {int64_t first{},covered{};unsigned frames{},sides{};bool central{};} upper;
  int64_t isolated_seed{}, last_free{};
  unsigned crossing_frames{0};
  int64_t first_crossing{0}, last_crossing{0};
  int64_t first_pass{0}, last_pass{0};
  // Bounded, per-voxel history of independent measured views.
  Point first_origin{}, first_direction{};
  int64_t view_begin{0}, view_last{0};
  unsigned views{0}, separated{0}, sides{0};
  unsigned pass_count{0}, pass_sectors{0};
  int64_t last_background{0};
  Point last_position{};
  bool has_position{false};
  double score{0};
  unsigned hits{0};
  bool occupied{false}, near{false}, weak_near_confirmed{false};
  int64_t last_hit{0}, first_absence{0}, last_absence{0};
  unsigned absence_frames{0};
  unsigned weak_near_frames{0};
  int64_t last_weak_near{0};
};
class Occupancy
{
public:
  explicit Occupancy(Parameters params) : p_(params)
  {
    if (!(p_.xy > 0 && p_.z > 0 && p_.max_height > p_.min_height &&
      p_.hit > 0 && p_.miss > 0 && p_.clip > p_.entry && p_.entry > p_.exit &&
      p_.exit >= 0 && p_.immature_decay >= 0 && p_.recent_hit_hold >= 0 && p_.maturity_hits > 0 &&
      p_.stale_hold_s >= 0 && p_.stale_decay >= 0 &&
      p_.min_range >= 0 && p_.endpoint_margin > 0 &&
      p_.max_range > p_.min_range + p_.endpoint_margin))
    {throw std::invalid_argument("invalid 3D occupancy parameters");}
  }
  Key key(const Point & p) const
  {
    return {static_cast<int>(std::floor(p[0] / p_.xy)),
      static_cast<int>(std::floor(p[1] / p_.xy)),
      static_cast<int>(std::floor(p[2] / p_.z))};
  }
  Point center(const Key & k) const
  {return {(k.x + .5) * p_.xy, (k.y + .5) * p_.xy, (k.z + .5) * p_.z};}
  const auto & states() const {return states_;}
  int64_t stamp() const {return last_stamp_;}

  struct Timing {
    size_t upper_rays{}, upper_candidates{};
    double upper_ms{}, decay_ms{};
  };
  bool update(const std::vector<Ray> & rays, int64_t stamp, Timing * timing=nullptr)
  {
    if (stamp <= last_stamp_ || rays.empty()) {return false;}
    constexpr unsigned strong=128;
    std::unordered_map<Key, unsigned, KeyHash> evidence;
    std::vector<Point> weak_points;
    std::unordered_map<Key,Point,KeyHash> positions;
    std::vector<Key> through;
    std::unordered_map<Key,Point,KeyHash> low_first;
    std::unordered_map<Key,bool,KeyHash> low_span;
    std::unordered_map<Key,Point,KeyHash> direct;
    std::vector<std::pair<Point,Point>> missing_segments;
    std::vector<const Ray *> upper;
    bool has_measured_return=false;
    evidence.reserve(rays.size()*4);
    for (const auto & ray : rays) {
      if (!finite(ray.endpoint) || !finite(ray.origin)) {continue;}
      Point delta;
      double dist2 = 0;
      for (size_t i = 0; i < 3; ++i) {
        delta[i] = ray.endpoint[i] - ray.origin[i];
        dist2 += delta[i] * delta[i];
      }
      const double distance = std::sqrt(dist2);
      if (distance < p_.min_range || distance > p_.max_range + 1e-4) {continue;}
      if (ray.flags==UpperReturn) {
        if (ray.endpoint[2]>p_.max_height && delta[2]>.25*distance) upper.push_back(&ray);
        continue;
      }
      if ((ray.flags & (Hit | Protect)) && ray.endpoint[2] >= p_.min_height &&
        ray.endpoint[2] <= p_.max_height)
      {
        if (ray.flags & Hit) {
          const auto cell=key(ray.endpoint);
          positions[cell]=ray.endpoint;
          if (p_.transient_floor_seed && ray.endpoint[2]<=p_.min_height+.04 && distance<=.70) {
            const auto & first=low_first.emplace(cell,ray.endpoint).first->second;
            if (std::hypot(first[0]-ray.endpoint[0],first[1]-ray.endpoint[1])>.006 ||
                std::abs(first[2]-ray.endpoint[2])>.006) low_span[cell]=true;
          }
        }
        if ((ray.flags & (WeakNear | Hit)) == (WeakNear | Hit) && !(ray.flags & Near)) {
          weak_points.push_back(ray.endpoint);
        } else {
          auto & flags=evidence[key(ray.endpoint)];
          flags |= ray.flags & (Hit | Near | Protect);
          if (ray.flags & Hit) {flags |= strong;}
        }
      }
      if ((ray.flags & Free) && distance > p_.min_range + p_.endpoint_margin) {
        has_measured_return=true;
        Point start, end;
        for (size_t i = 0; i < 3; ++i) {
          const double unit = delta[i] / distance;
          start[i] = ray.origin[i] + p_.min_range * unit;
          end[i] = ray.endpoint[i] - p_.endpoint_margin * unit;
        }
        trace(start, end, Free, evidence, &through, &direct, &ray.origin);
        // Only a measured endpoint behind the old positive surface
        // can challenge a mature near mark. Do not extend normal Free.
        if (distance<1.6 && p_.endpoint_margin>.07) {
          Point guarded;
          for (size_t i=0;i<3;++i) {
            guarded[i]=ray.endpoint[i]-.07*delta[i]/distance;
          }
          trace(end, guarded, ray.endpoint[2]<.045 ? FloorTail : MeasuredTail, evidence, nullptr, &direct, &ray.origin);
        }
      } else if (ray.flags == NoReturn && distance > .35) {
        // Native absence never creates a free cell. The short segment may
        // only contribute to a previously confirmed weak-near cell.
        Point start, middle, end;
        for (size_t i = 0; i < 3; ++i) {
          const double unit = delta[i] / distance;
          start[i] = ray.origin[i] + .25 * unit;
          middle[i] = ray.origin[i] + std::min(distance,.75) * unit;
          end[i] = ray.origin[i] + std::min(distance,1.8) * unit;
        }
        missing_segments.emplace_back(start,middle);
        trace(start, middle, NearAbsence, evidence);
        if (distance>.85) {trace(middle, end, NoReturn, evidence);}
      }
    }
    // One isolated high point above a group of low points can seed
    // the upstream vertical classifier. Require local 3-D support.
    for (const auto & point:weak_points) {
      // Co-located normal and weak positives describe a directly
      // observed near surface. Keep the strict Near policy even if
      // both beams land in one voxel or are processed in reverse order.
      const auto cell=key(point);
      if (evidence[cell] & strong) {evidence[cell] |= Near;}
      const auto prev=states_.find(cell);
      if ((prev!=states_.end() && prev->second.occupied) || supported(point,weak_points)) {
        evidence[cell] |= Hit | WeakNear;
      } else {
        // Even a rejected seed must veto new negative votes nearby.
        evidence[cell] |= Protect;
      }
    }
    if (evidence.empty() && upper.empty()) {return false;}
    const double dt = last_stamp_ > 0 ? (stamp - last_stamp_) * 1e-9 : 0.;
    last_stamp_ = stamp;

    // Decay only occupied, immature, unobserved far evidence. A near hit is
    // collision evidence until a measured free ray provides contrary evidence.
    for (auto it = states_.begin(); it != states_.end(); ) {
      auto & s = it->second;
      // A return on an intervening frame vetoes even if no beam
      // crossed this voxel on that frame. Never bank across an occlusion.
      if (s.views || s.pass_count) {
        const auto k=it->first;
        for (int dx=-2;dx<=2 && (s.views || s.pass_count);++dx)
          for (int dy=-2;dy<=2 && (s.views || s.pass_count);++dy)
            for (int dz=-2;dz<=2;++dz) {
              auto n=evidence.find({k.x+dx,k.y+dy,k.z+dz});
              if (n!=evidence.end() && (n->second & (Hit|Protect))) {
                s.views=s.pass_count=s.pass_sectors=0; break;
              }
            }
      }
      if(!s.occupied && s.isolated_seed && !s.hits && stamp-s.isolated_seed>350000000LL){
        it=states_.erase(it);
        continue;
      }
      if (!s.occupied && s.score==0. && s.last_weak_near>0 &&
        stamp-s.last_weak_near>350000000 && evidence.find(it->first)==evidence.end()) {
        it=states_.erase(it);
        continue;
      }
      if (s.occupied && !s.near && s.hits < p_.maturity_hits &&
        evidence.find(it->first) == evidence.end())
      {
        s.score *= std::exp(-p_.immature_decay * dt);
        if (s.score <= p_.exit) {
          it = states_.erase(it);
          continue;
        }
      }
      ++it;
    }
    // Associate only weak bottom returns repeatedly observed with an upper
    // surface. Keep an independent object if seen before the surface arrived.
    std::vector<Key> retire;
    for (auto & entry : states_) {
      const Key k=entry.first;
      auto & s=entry.second;
      if (k.z!=static_cast<int>(std::floor(p_.min_height/p_.z))+1 || !s.occupied || !s.weak_near_confirmed || s.strong_support) {continue;}
      auto & a=s.group;
      const auto here=evidence.find(k);
      if (here!=evidence.end() && (here->second&(Hit|Protect))) {
        a.start=a.end=0; a.frames=a.native=a.levels=0;
        unsigned upper=0, levels=0;
        for (int dx=-2;dx<=2;++dx) for (int dy=-2;dy<=2;++dy)
          for (int dz=1;dz<=4;++dz) {
            const auto n=evidence.find({k.x+dx,k.y+dy,k.z+dz});
            if (n!=evidence.end() && (n->second&Hit) && (n->second&WeakNear)) {
              ++upper; levels|=1u<<dz;
            }
          }
        if (upper>=3 && (levels&(levels-1u))) {a.support=std::min(100u,a.support+1);}
        else if (!a.support) {a.independent=true;}
        continue;
      }
      if (a.independent || a.support<1 || stamp-s.last_hit>2500000000LL) {continue;}
      bool veto=false;
      for (int dx=-3;dx<=3 && !veto;++dx) for (int dy=-3;dy<=3 && !veto;++dy)
        for (int dz=-1;dz<=6;++dz) {
          const auto n=evidence.find({k.x+dx,k.y+dy,k.z+dz});
          if (n!=evidence.end() && (n->second&(Hit|Protect))) {veto=true;break;}
        }
      if (veto) {a.frames=a.native=a.levels=0; a.end=0;continue;}
      if (!has_measured_return) {continue;}
      if (here!=evidence.end() && (here->second&NearAbsence) && ((here->second>>8)&255u)) {
        ++a.native;
      }
      unsigned levels=0;
      Key first{};bool distinct=false;
      for (const auto & w:through) {
        if (w.z<=k.z || w.z>k.z+4 || (w.x-k.x)*(w.x-k.x)+(w.y-k.y)*(w.y-k.y)>9) {continue;}
        auto n=states_.find(w);
        if (n==states_.end() || !n->second.occupied || !n->second.weak_near_confirmed ||
            std::abs(n->second.last_hit-s.last_hit)>250000000LL) {continue;}
        if (!levels) {first=w;}
        else if (w.x!=first.x || w.y!=first.y) {distinct=true;}
        levels|=1u<<(w.z-k.z);
      }
      if (distinct || (levels && a.support==1)) {
        if (!a.frames || stamp-a.end>350000000LL) {a.frames=a.levels=0; a.start=stamp;}
        a.end=stamp; ++a.frames; a.levels|=levels;
      }
      // Brief edges also need multiple interior native passes, crossed
      // heights and immature state. A single association never clears a
      // mature voxel.
      const bool brief=a.support==1 && s.hits<p_.maturity_hits && a.native>=3 &&
        (a.levels&(a.levels-1u));
      if ((brief || a.support>=2) && a.frames>=4 && a.end-a.start>=300000000LL && stamp-s.last_hit>=1100000000LL &&
          stamp-a.end<=1000000000LL) {retire.push_back(k);}
    }
    // Nearby surface associations are made on the original positive scan.
    // Independent cells and partial/occluded observations have no such path.
    for (auto & kv:states_) {
      auto & s=kv.second;
      if (!s.occupied || !s.near || !s.has_position) continue;
      auto & a=s.surface;
      const auto k=kv.first;
      auto here=evidence.find(k);
      if (here!=evidence.end() && (here->second&(Hit|Protect))) {
        a.frames=a.paths=a.sectors=0; a.end=0;
        continue;
      }
      if (!a.joined || a.alone || stamp-s.last_hit<250000000LL) continue;
      if (missing_segments.empty()) {a.frames=a.paths=a.sectors=0;a.end=0;continue;}
      const auto & orig=missing_segments.front().first;
      if (std::hypot(orig[0]-s.last_position[0],orig[1]-s.last_position[1])>1.05) continue;
      bool veto=false;
      unsigned paths=0;
      for (int dx=-3;dx<=3 && !veto;++dx) for (int dy=-3;dy<=3 && !veto;++dy)
        for (int dz=-4;dz<=4;++dz) {
          Key n{k.x+dx,k.y+dy,k.z+dz};
          auto it=evidence.find(n);
          if (it==evidence.end()) continue;
          if (it->second&(Hit|Protect)) {
            // Reject a spatially relevant return even on the near edge of
            // its voxel. A box corner 25+ cm away is not the same surface.
            const auto c=center(n);
            const auto &q=s.last_position;
            if (std::hypot(std::max(0.,std::abs(q[0]-c[0])-.5*p_.xy),
                           std::max(0.,std::abs(q[1]-c[1])-.5*p_.xy),
                           std::max(0.,std::abs(q[2]-c[2])-.5*p_.z))<=.16) {veto=true;break;}
          }
          if (it->second&0x100000u) {
            auto old=states_.find(n);
            if (old!=states_.end() && old->second.occupied && old->second.near && old->second.surface.joined &&
                old->second.last_hit>=s.last_hit-350000000LL) ++paths;
          }
        }
      if (veto || !has_measured_return || stamp-a.end>500000000LL) {
        a.frames=a.paths=a.sectors=0; a.end=0;
      }
      if (veto || !has_measured_return) continue;
      if (!a.end || stamp-a.start>2500000000LL) {a.frames=a.paths=a.sectors=0; a.start=stamp;}
      a.end=stamp;
      if (paths>=2) {++a.paths;a.lastPath=stamp;}
      // A real no-return direction can pass within 18 mm of the old point
      // while staying on the far side of a voxel boundary. Test the segment
      // itself for associated short-range surfaces. Never count a scan twice.
      unsigned observed=0;
      if (a.frames<6 || !(a.sectors&(a.sectors-1u))) {
        for (const auto & segment:missing_segments) {
          observed|=sector(segment.first,segment.second,s.last_position,.018);
          if (observed && (observed&(observed-1u))) break;
        }
        if (observed) {++a.frames; a.sectors|=observed;}
      }
      // Weak lower fringe: both voxel-interior absence and segment
      // proximity, plus repeated measured paths through its upper surface.
      // Neither counter is sufficient in isolation.
      if(s.weak_near_confirmed && !s.strong_support && !s.group.independent &&
         s.group.support>=2 && s.group.native>=5 && s.group.frames>=1 &&
         a.frames>=3 && a.paths>=5 && (a.sectors&(a.sectors-1u)) &&
         a.lastPath==stamp && stamp-a.start>=500000000LL && stamp-s.last_hit>=650000000LL){
        retire.push_back(k);
        continue;
      }
      if (!observed && a.frames<6) continue;
      // A dense, multi-sector footprint of a co-observed moving surface
      // provides earlier corroboration. Never use for singletons or
      // for returns preceding the surface. Require fresh measured paths.
      if (a.frames>=4 && a.paths>=3 && __builtin_popcount(a.sectors)>=4 &&
          a.lastPath==stamp && stamp-a.start>=350000000LL && stamp-s.last_hit>=500000000LL) {
        retire.push_back(k);
        continue;
      }
      if (stamp-a.lastPath<=1300000000LL && a.frames>=6 && a.paths>=3 && stamp-a.start>=500000000LL &&
          (a.sectors&(a.sectors-1u))) {retire.push_back(k);}
    }
    for (auto k:retire) {states_.erase(k);}
    // Snapshot the old states before the unordered evidence pass. A return
    // from this scan cannot itself create a witness for clearing a neighbour.
    for (auto & entry : states_) {
      const auto k=entry.first;
      auto & s=entry.second;
      auto & f=s.fringe;
      if (!s.occupied || !s.weak_near_confirmed || s.strong_support ||
          !s.has_position || s.hits>=p_.maturity_hits) {f={};continue;}
      const auto here=evidence.find(k);
      const unsigned flags=here==evidence.end()?0:here->second;
      if (flags&(Hit|Protect)) {f={};continue;}
      if (stamp-s.last_hit>1500000000LL || stamp-s.last_hit<350000000LL) {
        f={};continue;
      }
      if (f.frames && stamp-f.last>250000000LL) {f={};}
      if (!f.frames && !(flags&NearAbsence)) {continue;}
      bool veto=false;
      for (int dx=-3;dx<=3 && !veto;++dx)
        for (int dy=-3;dy<=3 && !veto;++dy)
          for (int dz=-2;dz<=4;++dz) {
            auto n=evidence.find({k.x+dx,k.y+dy,k.z+dz});
            if (n!=evidence.end() && (n->second&(Hit|Protect))) {veto=true;break;}
          }
      if (veto || !has_measured_return) {f={};continue;}
      const unsigned sectors=(flags>>8)&255u;
      if (!(flags&NearAbsence) || !sectors) {continue;}
      if (!f.frames) {
        for (int dz=1;dz<=2;++dz) {
          auto a=states_.find({k.x,k.y,k.z+dz});
          if (a!=states_.end() && a->second.occupied && a->second.near &&
              a->second.last_hit==s.last_hit) {f.column=true;break;}
        }
        if (!f.column) {continue;}
        f.first=stamp;
      }
      unsigned simultaneous=0;
      for (const auto & w:through) {
        if (w.z<=k.z || w.z>k.z+3 || std::abs(w.x-k.x)>2 || std::abs(w.y-k.y)>2) {continue;}
        auto n=states_.find(w);
        if (n!=states_.end() && n->second.last_hit==s.last_hit &&
            n->second.occupied && n->second.near) {++simultaneous;}
      }
      if (simultaneous>=2) {++f.joint;}
      f.last=stamp; ++f.frames; f.sectors|=sectors;
    }
    for (const auto & item : evidence) {
      const unsigned flags = item.second;
      auto existing=states_.find(item.first);
      if (!(flags & (Hit | Free)) && (existing==states_.end() || !existing->second.occupied)) {continue;}
      // Keep exactly the same prior on never-hit free cells in compact
      // 8x8x8 tiles. No surface history exists until the first hit.
      if (existing==states_.end()) {
        const Key &k=item.first;
        auto tile=Key{k.x & ~7,k.y & ~7,k.z & ~7};
        const int offset=(k.x&7)*64+(k.y&7)*8+(k.z&7);
        if(!(flags & Hit)) {
          double &prior=free_[tile][offset];
          prior=std::max(-p_.clip,prior-p_.miss);
          continue;
        }
        existing=states_.try_emplace(k).first;
        auto t=free_.find(tile);
        if(t!=free_.end()){
          existing->second.score=t->second[offset];
          t->second[offset]=0.;
        }
      }
      auto & s = existing->second;
      // A rejected weak hit still vetoes clearing. A directly observed
      // background must cross the previous return on independent scans.
      if (s.occupied && (s.near || bottom(s)) && s.has_position && (flags>>SectorOffset) &&
          !(flags & (Hit | Protect)) && stamp-s.last_hit>500000000LL) {
        bool veto=false;
        for (int dx=-2;dx<=2 && !veto;++dx) {
          for (int dy=-2;dy<=2 && !veto;++dy) {
            for (int dz=-2;dz<=2;++dz) {
              const auto n=evidence.find({item.first.x+dx,item.first.y+dy,item.first.z+dz});
              if (n!=evidence.end() && (n->second & (Hit|Protect))) {veto=true; break;}
            }
          }
        }
        if (veto || stamp-s.last_pass>450000000LL) {s.pass_count=0; s.pass_sectors=0;}
        if (!veto) {
          // Sparse re-observation requires parallax and a measured
          // endpoint behind the previous 3D return. Missing rays never vote.
          auto d=direct.find(item.first);
          if (d!=direct.end()) {
            const Point & o=d->second;
            Point v{};
            double n=0., shift=0., cosine=0.;
            for (int i=0;i<3;++i) {
              v[i]=s.last_position[i]-o[i]; n+=v[i]*v[i];
              shift+=(o[i]-s.first_origin[i])*(o[i]-s.first_origin[i]);
            }
            for (int i=0;i<3;++i) {v[i]/=std::sqrt(n); cosine+=v[i]*s.first_direction[i];}
            if (!s.views || stamp-s.view_begin>4000000000LL || stamp-s.view_last>1200000000LL) {
              s.first_origin=o; s.first_direction=v; s.view_begin=stamp;
              s.views=s.separated=s.sides=0;
            } else if (shift>=.01 && cosine<std::cos(.20)) {++s.separated;}
            s.view_last=stamp; ++s.views; s.sides|=flags>>SectorOffset;
            if (s.views>=6 && s.separated>=2 && stamp-s.view_begin>=500000000LL &&
                (s.sides & (s.sides-1u))) {s=State{}; continue;}
          }
          if (!s.pass_count) {s.first_pass=stamp;}
          s.last_pass=stamp;
          s.pass_sectors|=flags>>SectorOffset;
          ++s.pass_count;
          if (s.pass_count>=6 && stamp-s.first_pass>=500000000LL &&
              (s.pass_sectors & (s.pass_sectors-1u))) {
            s=State{};
            continue;
          }
        }
      }
      const bool weak_near=(flags & WeakNear) && !(flags & (Near | strong));
      if (weak_near) {
        if (s.last_weak_near<=0 || stamp-s.last_weak_near>350000000) {
          s.weak_near_frames=0;
        }
        s.last_weak_near=stamp;
        s.weak_near_frames=std::min(s.weak_near_frames+1u,2u);
        // A new low-confidence cell needs two nearby scans. Already
        // occupied cells keep current collision evidence immediately.
        if (!s.occupied && s.weak_near_frames<2) {continue;}
      }
      // The live overlay already stops motion on the first strong near hit.
      // Require a second scan in its hold window before persisting the voxel.
      // Without an overlay, preserve immediate occupancy.
      if (p_.transient_floor_seed && !s.occupied && (flags & Near) && (flags & Hit) &&
          (!s.isolated_seed || stamp - s.isolated_seed > 350000000LL)) {
        s.isolated_seed = stamp;
        continue;
      }
      if (p_.transient_floor_seed && !s.occupied && !s.hits && (flags & Hit) &&
          !weak_near && low_first.count(item.first) && !low_span.count(item.first) &&
          positions.at(item.first)[2]<=p_.min_height+.04 && !missing_segments.empty()) {
        bool isolated=true;
        for (int x=-1;x<=1 && isolated;++x) for(int y=-1;y<=1 && isolated;++y)
          for(int z=-1;z<=2;++z) {
            if(!x && !y && !z)continue;
            auto n=evidence.find({item.first.x+x,item.first.y+y,item.first.z+z});
            if(n!=evidence.end() && (n->second&Hit)){
              auto q=positions.find(n->first);
              if(q!=positions.end()) {
                const auto &p=positions.at(item.first);
                if(std::hypot(q->second[0]-p[0],q->second[1]-p[1],q->second[2]-p[2])<=.06){
                  isolated=false;break;
                }
              }
            }
          }
        if(isolated && (!s.isolated_seed || stamp-s.isolated_seed>350000000LL)){
          s.isolated_seed=stamp;
          continue;
        }
      }
      const bool positive=(flags & Hit) || ((flags & Protect) && s.occupied);
      if (positive) {
        const auto observed=positions.find(item.first);
        if (observed!=positions.end()) {
          s.last_position=observed->second;
          s.has_position=true;
        }
        if ((flags & (Near | strong)) && s.weak_near_confirmed) {
          s.weak_near_confirmed=false;
        }
        if (flags & (Near | strong)) {s.strong_support=true;}
        // An ordinary hit at the edge of a weak-near object shares
        // the close-range beam geometry. Explicit Near always wins.
        if (!s.near && (flags & strong) && !s.near_surface) {
          for (int dx=-2;dx<=2 && !s.near_surface;++dx) {
            for (int dy=-2;dy<=2 && !s.near_surface;++dy) {
              for (int dz=-1;dz<=1;++dz) {
                auto n=evidence.find({item.first.x+dx,item.first.y+dy,item.first.z+dz});
                if (n!=evidence.end() && (n->second & WeakNear)) {
                  s.near_surface=true;
                  break;
                }
              }
            }
          }
        }
        s.crossing_frames=0;
        s.absence_frames=0; s.first_absence=0; s.last_absence=0;
        s.pass_count=0; s.pass_sectors=0;
        s.last_free=0;
        s.last_hit=stamp;
        if ((flags&(Near|WeakNear)) && s.has_position) {
          unsigned count=0, levels=0;
          for (int dx=-2;dx<=2;++dx) for (int dy=-2;dy<=2;++dy)
            for (int dz=-4;dz<=4;++dz) {
              auto it=evidence.find({item.first.x+dx,item.first.y+dy,item.first.z+dz});
              if (it!=evidence.end() && (it->second&Hit) && (it->second&(Near|WeakNear))) {
                ++count;levels|=1u<<(dz+4);
              }
            }
          if (count>=5 && __builtin_popcount(levels)>=3) s.surface.joined=true;
          else if (!s.surface.joined && count<=1) s.surface.alone=true;
        }
        s.score = std::min(p_.clip, s.score + p_.hit);
        s.hits = std::min(s.hits + 1u, p_.maturity_hits);
        if ((flags & Near) || weak_near) {
          if (flags & Near) {s.weak_near_confirmed=false;}
          else if (!s.near) {s.weak_near_confirmed=true;}
          s.near = true;
          s.score = std::max(s.score, std::min(p_.clip, p_.entry + p_.hit));
        }
      } else if ((flags & Free) && (s.near || s.near_surface) &&
        !(flags & 0x100000u) && !(flags & (NearAbsence|NoReturn))) {
        continue;
      } else if ((flags & Free) && (!(s.near || s.near_surface) || (flags & 0x100000u)) && (!s.occupied || s.last_hit<=0 || stamp-s.last_hit>p_.recent_hit_hold*1e9)) {
        // A measured background near the silhouette can miss the object
        // while passing through the voxel. Adjacent returns veto Free too.
        if (s.near && s.occupied) {
          bool edge=false;
          for (int dx=-2;dx<=2 && !edge;++dx)
            for (int dy=-2;dy<=2 && !edge;++dy)
              for (int dz=-2;dz<=2;++dz) {
                auto n=evidence.find({item.first.x+dx,item.first.y+dy,item.first.z+dz});
                if (n!=evidence.end() && (n->second & (Hit|Protect))) {edge=true; break;}
              }
          if (edge) {continue;}
        }
        s.absence_frames=0; s.first_absence=0; s.last_absence=0;
        // Isolated, established near returns may be grazed by occasional
        // unrelated background beams. Do not bank misses across long gaps.
        if (s.near && s.surface.alone && s.strong_support && s.hits>=p_.maturity_hits && !bottom(s)) {
          if (!s.last_free || stamp-s.last_free>450000000LL) s.score=p_.clip;
          s.last_free=stamp;
        }
        s.score = std::max(-p_.clip, s.score - p_.miss);
      } else if (s.occupied && (((flags & NoReturn) && !s.near) ||
        ((flags & NearAbsence) && s.near_surface && !s.near) ||
        ((flags & (NoReturn | NearAbsence)) && s.weak_near_confirmed))) {
        const bool close=s.weak_near_confirmed;
        if (s.near && s.strong_support) {continue;}
        const int neighborhood=close || s.near_surface ? 2 : 1;
        // Neighbor returns protect the edge of a real object even when a
        // narrow beam misses one voxel. Do not clear on a single no-return.
        bool neighbor_positive=false;
        for (int dx=-neighborhood;dx<=neighborhood && !neighbor_positive;++dx) {
          for (int dy=-neighborhood;dy<=neighborhood && !neighbor_positive;++dy) {
            for (int dz=-neighborhood;dz<=neighborhood;++dz) {
              const auto neighbor=evidence.find({item.first.x+dx,item.first.y+dy,item.first.z+dz});
              if (neighbor!=evidence.end() && (neighbor->second & (Hit | Protect))) {
                neighbor_positive=true; break;
              }
            }
          }
        }
        // Repeated native no-return beams through the interior of this
        // voxel may accelerate clearing. Silence has no vote.
        // Require a measured endpoint beyond the object in a nearby
        // beam as well as native crossings. Pure invalid scans and an
        // unrelated wall on the opposite side cannot release this cell.
        bool background=false;
        if (has_measured_return && (close || s.near_surface) && !neighbor_positive) {
          // Allow the visible portion of a previously marked object
          // to support its edge. Actual beam coverage is mandatory in
          // the target voxel itself, including the blind lower edge.
          for (const auto & k:through) {
            const double dx=(k.x-item.first.x)*p_.xy;
            const double dy=(k.y-item.first.y)*p_.xy;
            const double dz=(k.z-item.first.z)*p_.z;
            if (dx*dx+dy*dy+dz*dz<.26*.26) {background=true; break;}
          }
          if (background) {s.last_background=stamp;}
          if (!background && s.last_background>s.last_hit &&
              stamp-s.last_background<=550000000LL) {
            // Earlier crossed surface may already have left the active map.
            // Require a current measured free path in the same neighborhood.
            for (int dx=-2;dx<=2 && !background;++dx) {
              for (int dy=-2;dy<=2 && !background;++dy) {
                for (int dz=-2;dz<=2;++dz) {
                  auto n=evidence.find({item.first.x+dx,item.first.y+dy,item.first.z+dz});
                  if (n!=evidence.end() && (n->second & Free)) {background=true; break;}
                }
              }
            }
          }
          if (!background) {
            s.crossing_frames=0;
            s.absence_frames=0;
            s.first_absence=0;
            s.last_absence=0;
            continue;
          }
        }
        if (!has_measured_return && (close || s.near_surface)) {
          s.crossing_frames=0;
          s.absence_frames=0;
          continue;
        }
        // A transient weak edge needs native coverage in this cell, a local
        // measured path now, plus measured crossings of co-observed surfaces.
        const auto & f=s.fringe;
        if (close && background && !neighbor_positive && f.last==stamp &&
            f.column && f.joint>=3 && f.frames>=5 && stamp-f.first>=400000000LL &&
            (f.sectors&(f.sectors-1u))) {
          s=State{};
          continue;
        }
        const unsigned sectors=(flags>>8)&255u;
        const bool diverse=sectors && (sectors & (sectors-1u));
        if (background && !neighbor_positive &&
          diverse && stamp-s.last_hit>=350000000LL) {
          if (stamp-s.last_crossing>250000000LL) {s.crossing_frames=0;}
          if (s.crossing_frames==0) {s.first_crossing=stamp;}
          s.last_crossing=stamp;
          ++s.crossing_frames;
          if (s.crossing_frames>=5 && stamp-s.first_crossing>=350000000LL) {s.score=0.;}
        } else {s.crossing_frames=0;}
        // NearAbsence on an ordinary edge is eligible only for the
        // dense crossing rule. Never feed isolated edge misses to decay.
        if (!close && (flags & NearAbsence) && !(flags & NoReturn) && s.score>0.) {
          continue;
        }
        if (neighbor_positive) {s.last_background=0;}
        if (neighbor_positive || (s.last_hit>0 && stamp-s.last_hit<(close?1200000000LL:750000000LL))) {
          s.absence_frames=0; s.first_absence=0; s.last_absence=0;
        } else {
          // The non-repetitive MID360 observes some near voxels only
          // intermittently. Count distinct measured negative frames within
          // a bounded window, without accumulating across prolonged gaps.
          const int64_t allowed_gap=close?1000000000LL:450000000LL;
          if (s.last_absence<=0 || stamp-s.last_absence>allowed_gap ||
            (close && s.first_absence>0 && stamp-s.first_absence>5000000000LL)) {
            s.absence_frames=0; s.first_absence=stamp;
          }
          s.last_absence=stamp;
          s.absence_frames=std::min(s.absence_frames+1u,20u);
          const unsigned required_frames=close?15:8;
          const int64_t required_duration=close?1400000000LL:700000000LL;
          if (s.absence_frames>=required_frames && stamp-s.first_absence>=required_duration) {
            // Every confirmed near scan contributes weak negative
            // evidence. Apply the accumulated votes only after the full
            // 15-frame/1.4s gate, rather than waiting for another dozen
            // scans after that gate already passed.
            s.score=std::max(-p_.clip,s.score-(close?.15*required_frames:.25));
          }
        }
      }
      s.occupied = s.score > (s.occupied ? p_.exit : p_.entry);
      if (!positive && s.score <= 0.) {
        s.surface={};s.group={};s.strong_support=false; s.near_surface=false; s.last_background=0;
        s.crossing_frames=0;
        s.hits = 0;
        s.near = false;
        s.weak_near_confirmed=false;
      }
    }
    using Clock = std::chrono::steady_clock;
    const auto upper_start = Clock::now();
    if (timing) {*timing = {}; timing->upper_rays = upper.size();}
    // Origins vary during a scan. Distance to their bounding box is a
    // lower bound on distance to every ray origin, including during turns.
    constexpr double upper_range = .80;
    Point lo{}, hi{};
    if (!upper.empty()) {
      lo = hi = upper.front()->origin;
      for (const auto * ray : upper) {
        for (int i=0; i<3; ++i) {
          lo[i] = std::min(lo[i], ray->origin[i]);
          hi[i] = std::max(hi[i], ray->origin[i]);
        }
      }
    }
    const auto in_range = [&](const Point & p) {
      if (upper.empty() || p[2]<=lo[2]) return false;
      double d2=0.;
      for (int i=0; i<3; ++i) {
        const double d = p[i] - std::clamp(p[i],lo[i],hi[i]);
        d2 += d*d;
      }
      return d2 <= upper_range*upper_range + 1e-12;
    };

    // Index only this frame's vetoes, and only if a query is needed.
    // A 5x5x5 window intersects at most eight 8x8x8 tiles. Test the exact
    // voxel offsets inside each tile, including across negative coordinates.
    std::unordered_map<Key,std::vector<Key>,KeyHash> veto_tiles;
    bool indexed=false;
    const auto vetoed = [&](const Key & k) {
      if (!indexed) {
        for (const auto & item : evidence) {
          if (!(item.second & (Hit|Protect))) continue;
          const auto & n=item.first;
          veto_tiles[{n.x & ~7,n.y & ~7,n.z & ~7}].push_back(n);
        }
        indexed=true;
      }
      if (veto_tiles.empty()) return false;
      for (int x=(k.x-2)&~7; x<=k.x+2; x+=8)
        for (int y=(k.y-2)&~7; y<=k.y+2; y+=8)
          for (int z=(k.z-2)&~7; z<=k.z+2; z+=8) {
            const auto tile=veto_tiles.find({x,y,z});
            if (tile==veto_tiles.end()) continue;
            for (const auto & n : tile->second) {
              if (std::abs(n.x-k.x)<=2 && std::abs(n.y-k.y)<=2 && std::abs(n.z-k.z)<=2)
                return true;
            }
          }
      return false;
    };

    // Challenge only an existing high, near positive. Never seed free
    // space or change the normal hit thresholds or footprint.
    for (auto &kv:states_) {
      auto &s=kv.second;
      if (!s.occupied || !s.near || !s.has_position ||
          s.last_position[2]<.35 || s.last_position[2]>p_.max_height) continue;
      auto &proof=s.upper;
      if (stamp-s.last_hit<500000000LL || (proof.covered && stamp-proof.covered>450000000LL) ||
          (proof.first && stamp-proof.first>4000000000LL)) proof={};
      if (stamp-s.last_hit<500000000LL || (upper.empty() && !proof.frames)) continue;
      const bool reachable=in_range(s.last_position);
      // A nearby hit must still cancel an existing proof outside the scan.
      if (!reachable && !proof.frames) continue;
      if (vetoed(kv.first)) {proof={};continue;}
      if (!reachable) continue;
      if (timing) ++timing->upper_candidates;
      unsigned sides=0;
      for (const auto *ray:upper) {
        const auto &p=s.last_position;
        const auto &o=ray->origin;
        const auto &b=ray->endpoint;
        double dx=b[0]-o[0],dy=b[1]-o[1],dz=b[2]-o[2];
        double x=p[0]-o[0],y=p[1]-o[1],z=p[2]-o[2];
        if (z<=0 || x*x+y*y+z*z>upper_range*upper_range) continue;
        double l2=dx*dx+dy*dy+dz*dz;
        double u=(x*dx+y*dy+z*dz)/l2;
        if (u<=0 || u>=1 || (1-u)*(1-u)*l2<p_.endpoint_margin*p_.endpoint_margin) continue;
        double ex=u*dx-x,ey=u*dy-y,ez=u*dz-z;
        // Continuous measured coverage within 2.5 cm keeps a short run
        // alive; paths within 1.8 cm vote and 1.0 cm establishes central pass.
        const double miss2=ex*ex+ey*ey+ez*ez;
        if (miss2>.025*.025) continue;
        proof.covered=stamp;
        if (miss2>.018*.018) continue;
        if (miss2<=.010*.010) proof.central=true;
        // Require different sides of the return. A repeated grazing
        // beam may not establish clearance on its own.
        sides|=(ex<-.001?1u:0u)|(ex>.001?2u:0u)|(ey<-.001?4u:0u)|(ey>.001?8u:0u);
      }
      if (!sides) {if (!proof.frames) proof={}; continue;}
      if (!proof.frames) proof.first=stamp;
      ++proof.frames;proof.sides|=sides;
      const bool mature=s.hits>=p_.maturity_hits;
      if (proof.central && proof.frames>=(mature?6u:4u) && stamp-proof.first>=(mature?500000000LL:300000000LL) &&
          ((proof.sides&3u)==3u || (proof.sides&12u)==12u)) s=State{};
    }
    const auto decay_start = Clock::now();
    // Smooth blind-zone decay: preserve live obstacles and 5x5x5 Hit/Protect
    // neighborhoods, but gradually clear unconfirmed history after stale_hold_s.
    if (p_.stale_hold_s > 0. && p_.stale_decay > 0. && dt > 0.) {
      const double step_dt = std::min(dt, 1.0);
      const int64_t hold_ns = static_cast<int64_t>(p_.stale_hold_s * 1e9);
      for (auto it=states_.begin(); it!=states_.end(); ) {
        auto & s=it->second;
        if (!s.occupied) {
          const bool seed_active =
            (s.isolated_seed>0 && stamp-s.isolated_seed<=350000000LL) ||
            (s.last_weak_near>0 && stamp-s.last_weak_near<=350000000LL);
          if (!seed_active) {
            if (s.score<=0.) {
              if (!s.last_hit || stamp-s.last_hit>=500000000LL) {
                if (s.score<0.) {
                  const Key & k=it->first;
                  const Key tile{k.x & ~7,k.y & ~7,k.z & ~7};
                  const int offset=(k.x&7)*64+(k.y&7)*8+(k.z&7);
                  free_[tile][offset]=s.score;
                }
                it=states_.erase(it);
                continue;
              }
            } else if (s.last_hit>0 && stamp-s.last_hit>=hold_ns && !vetoed(it->first)) {
              s.score = std::max(0., s.score - p_.stale_decay * step_dt);
              if (s.score <= p_.exit) {
                it=states_.erase(it);
                continue;
              }
            }
          }
          ++it;
          continue;
        }
        if (s.last_hit>0 && stamp-s.last_hit>=hold_ns && !vetoed(it->first)) {
          s.score = std::max(0., s.score - p_.stale_decay * step_dt);
          if (s.score <= p_.exit) {
            it=states_.erase(it);
            continue;
          }
        }
        ++it;
      }
    }
    if (timing) {
      using Ms = std::chrono::duration<double,std::milli>;
      timing->upper_ms = Ms(decay_start-upper_start).count();
      timing->decay_ms = Ms(Clock::now()-decay_start).count();
    }
    return true;
  }
  void prune(double xmin, double ymin, double xmax, double ymax)
  {
    for(auto it=free_.begin();it!=free_.end();){
      const auto k=it->first;
      const auto a=center(k),b=center({k.x+7,k.y+7,k.z});
      if(b[0]<xmin || a[0]>=xmax || b[1]<ymin || a[1]>=ymax){it=free_.erase(it);continue;}
      if(a[0]<xmin || b[0]>=xmax || a[1]<ymin || b[1]>=ymax)
        for(int x=0;x<8;++x)for(int y=0;y<8;++y){
          auto c=center({k.x+x,k.y+y,k.z});
          if(c[0]<xmin || c[0]>=xmax || c[1]<ymin || c[1]>=ymax)
            std::fill_n(it->second.data()+x*64+y*8,8,0.);
        }
      ++it;
    }
    for (auto it = states_.begin(); it != states_.end(); ) {
      const auto p = center(it->first);
      if (p[0] < xmin || p[0] >= xmax || p[1] < ymin || p[1] >= ymax) {
        it = states_.erase(it);
      } else {++it;}
    }
  }

private:
  // Endpoints on the floor can be less than 20 cm behind a 6 cm hit.
  // Only test the old 3D return. This never carves the whole endpoint margin.
  static constexpr unsigned FloorTail=1u<<18;
  bool bottom(const State & s) const {
    return s.has_position && s.last_position[2]>=p_.min_height &&
           s.last_position[2]<=p_.min_height+.065;
  }
  static constexpr unsigned MeasuredTail=1u<<21;
  static constexpr unsigned SectorOffset=22;
  static unsigned sector(const Point & a,const Point & b,const Point & q, double radius=.018)
  {
    double dot=0.,len2=0.;
    for (int axis=0;axis<3;++axis) {
      dot+=(q[axis]-a[axis])*(b[axis]-a[axis]);
      len2+=(b[axis]-a[axis])*(b[axis]-a[axis]);
    }
    if (len2<1e-10 || dot<=0 || dot>=len2) {return 0;}
    unsigned octant=0;
    double offset=0.;
    for (int axis=0;axis<3;++axis) {
      const double e=a[axis]+dot/len2*(b[axis]-a[axis])-q[axis];
      if (e>0.) {octant |= 1u<<axis;}
      offset+=e*e;
    }
    return offset<radius*radius ? 1u<<(SectorOffset+octant) : 0;
  }
  static bool supported(const Point & point, const std::vector<Point> & scan)
  {
    unsigned dense=0;
    std::vector<double> heights;
    for (const auto & q:scan) {
      const double dx=q[0]-point[0], dy=q[1]-point[1], dz=q[2]-point[2];
      const double xy=dx*dx+dy*dy;
      if (xy>.11*.11) {continue;}
      if (xy+dz*dz<=.045*.045 && ++dense>=8) {return true;}
      heights.push_back(q[2]);
    }
    std::sort(heights.begin(),heights.end());
    size_t first=0;
    for (size_t j=1;j<heights.size();++j) {
      if (heights[j]-heights[j-1]>.085) {first=j;}
      if (j-first>=4 && heights[j]-heights[first]>=.125 &&
        point[2]>=heights[first] && point[2]<=heights[j]) {return true;}
    }
    // A sparse upstream-qualified target without competing height
    // support keeps the two-scan admission path. Only reject a candidate
    // when an extended group can be examined for internal consistency.
    return dense==heights.size();
  }
  static bool finite(const Point & p)
  {return std::all_of(p.begin(), p.end(), [](double v) {return std::isfinite(v) && std::abs(v) < 1e5;});}
  // Exact 3D voxel traversal (Amanatides-Woo). Boundary ties advance all
  // axes so a zero-length contact at a corner is not free-space evidence.
  void trace(const Point & start, const Point & end, unsigned flag,
    std::unordered_map<Key, unsigned, KeyHash> & evidence, std::vector<Key> * through=nullptr,
    std::unordered_map<Key,Point,KeyHash> * direct=nullptr, const Point * origin=nullptr)
  {
    const Point resolution{p_.xy, p_.xy, p_.z};
    auto initial = key(start);
    std::array<int,3> index{initial.x, initial.y, initial.z}, step{};
    Point next{}, increment{};
    for (size_t i = 0; i < 3; ++i) {
      const double d = end[i] - start[i];
      if (std::abs(d) < 1e-12) {
        next[i] = increment[i] = std::numeric_limits<double>::infinity();
      } else {
        step[i] = d > 0 ? 1 : -1;
        const double boundary = (index[i] + (step[i] > 0 ? 1 : 0)) * resolution[i];
        next[i] = std::max(0., (boundary - start[i]) / d);
        increment[i] = resolution[i] / std::abs(d);
      }
    }
    double t = 0.;
    while (t < 1. - 1e-12) {
      const double crossing = std::min({next[0], next[1], next[2], 1.});
      if (crossing > t + 1e-12) {
        Key cell{index[0], index[1], index[2]};
        const double low = cell.z * p_.z;
        if (low + p_.z > p_.min_height && low <= p_.max_height) {
          const auto old=states_.find(cell);
          const bool has_old=old!=states_.end();
          // No-return observations cannot create unknown/free state.
          if (direct && origin && has_old && old->second.occupied && old->second.near &&
              old->second.has_position && sector(start,end,old->second.last_position,.010)) {
            direct->emplace(cell,*origin);
          }
          if (flag==MeasuredTail || flag==FloorTail) {
            if (has_old && old->second.occupied && (old->second.near || (flag==FloorTail && bottom(old->second))) &&
              old->second.has_position) {
              const unsigned region=sector(start,end,old->second.last_position,old->second.near?.018:.012);
              if (region) {evidence[cell]|=region;}
            }
          } else if (flag==Free) {
            auto & bits=evidence[cell];
            bits |= flag;
            if (has_old && old->second.occupied && old->second.near &&
                old->second.has_position) {
              bits |= sector(start,end,old->second.last_position);
            }
            if (through && !(bits & 0x100000u) && has_old &&
                old->second.occupied && old->second.has_position &&
                (old->second.near || old->second.near_surface)) {
              const auto & point=old->second.last_position;
              double dot=0.,length=0.;
              for (int i=0;i<3;++i) {
                dot+=(point[i]-start[i])*(end[i]-start[i]);
                length+=(end[i]-start[i])*(end[i]-start[i]);
              }
              const double u=dot/length;
              double offset=0.;
              for (int i=0;i<3;++i) {
                const double e=start[i]+u*(end[i]-start[i])-point[i];
                offset+=e*e;
              }
              if (u>0. && u<1. && offset<.012*.012) {
                if (old->second.weak_near_confirmed || old->second.near_surface) {
                  through->push_back(cell);
                }
                bits |= 0x100000u;
              }
            }
          } else {
            if (has_old && old->second.occupied &&
              (flag!=NearAbsence || old->second.weak_near_confirmed ||
                (old->second.near_surface && !old->second.near))) {
              auto & votes=evidence[cell];
              votes |= flag;
              if (flag==NearAbsence || flag==NoReturn) {
                // Count distinct parts of the cell interior sampled by real
                // native no-return directions. Duplicate rays have one vote.
                const auto target=center(cell);
                unsigned sector=0;
                bool interior=true;
                for (size_t i=0;i<3;++i) {
                  const double mid=start[i]+.5*(t+crossing)*(end[i]-start[i]);
                  if (std::abs(mid-target[i])>.44*resolution[i]) {interior=false; break;}
                  if (mid>target[i]) {sector |= 1u<<i;}
                }
                if (interior) {votes |= 256u<<sector;}
              }
            }
          }
        }
      }
      if (crossing >= 1. - 1e-12) {break;}
      for (size_t i = 0; i < 3; ++i) {
        if (next[i] <= crossing + 1e-12) {
          index[i] += step[i];
          next[i] += increment[i];
        }
      }
      t = crossing;
    }
  }
  Parameters p_;
  std::unordered_map<Key,std::array<double,512>,KeyHash> free_;
  std::unordered_map<Key, State, KeyHash> states_;
  int64_t last_stamp_{0};
};
}  // namespace rmul_evidence_costmap
