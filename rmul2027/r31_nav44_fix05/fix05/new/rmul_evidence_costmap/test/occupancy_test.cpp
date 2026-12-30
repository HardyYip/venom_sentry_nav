#include "rmul_evidence_costmap/occupancy.hpp"
#include <cassert>
#include <iostream>
using namespace rmul_evidence_costmap;
int main()
{
  Parameters p; p.miss=.45;
  Occupancy map(p);
  Point target{.55,.025,.12}, origin{.025,.025,.12}, behind{1.1,.025,.12};
  Ray cone{target,origin,Hit|Near}, wall{behind,origin,Hit|Free};
  Key cell=map.key(target);
  Parameters live=p;
  live.transient_floor_seed=true;
  Occupancy history(live);
  assert(history.update({cone,cone},1000000000));
  assert(!history.states().at(cell).occupied);
  assert(history.update({cone},1500000000));
  assert(!history.states().at(cell).occupied);
  assert(history.update({cone},1600000000));
  assert(history.states().at(cell).occupied);
  assert(map.update({cone},1000000000));
  assert(map.states().at(cell).occupied);
  // Same scan positive wins over crossing free rays.
  for (int i=1;i<=5;++i) {
    assert(map.update({wall,cone},1000000000+i*100000000LL));
    assert(map.states().at(cell).occupied);
  }
  // Several scans off-axis: no free evidence at the cone.
  Ray elsewhere{{1.2,.7,.12},{.025,.6,.12},Hit|Free};
  assert(map.update({elsewhere},8000000000));
  assert(map.states().at(cell).occupied);
  assert(!map.update({wall},8000000000));
  for (int i=1;i<=4;++i) map.update({wall},8000000000+i*100000000LL);
  assert(!map.states().at(cell).occupied);
  // A new near obstacle must mark immediately even in a previously free cell.
  assert(map.update({cone},9000000000));
  assert(map.states().at(cell).occupied);
  map.prune(-.1,-.2,.3,.3);
  assert(map.states().find(cell)==map.states().end());
  // Native no-return directions have weaker semantics than measured
  // free rays. They require repeated observations, never create new cells,
  // and cannot erase the near obstacle or an adjacent positive return.
  Occupancy weak(p);
  Point far{1.05,.025,.12}, far_neighbor{1.05,.075,.12};
  Ray far_hit{far,origin,Hit};
  Ray absence{{1.7,.025,.12},origin,NoReturn};
  Ray neighbor_hit{far_neighbor,origin,Hit};
  Key far_cell=weak.key(far);
  for (int i=0;i<8;++i) weak.update({cone,far_hit},1000000000+i*100000000LL);
  for (int i=0;i<30;++i) {
    weak.update({absence,neighbor_hit},2000000000+i*100000000LL);
    assert(weak.states().at(far_cell).occupied);
    assert(weak.states().at(weak.key(target)).occupied);
  }
  for (int i=0;i<30;++i) {
    weak.update({absence},5000000000+i*100000000LL);
  }
  assert(!weak.states().at(far_cell).occupied);
  assert(weak.states().at(weak.key(target)).occupied);
  Occupancy unknown(p);
  assert(!unknown.update({absence},1000000000));
  assert(unknown.states().empty());
  Occupancy weak_near(p);
  Ray weak_cone{target,origin,Hit|WeakNear};
  assert(weak_near.update({weak_cone},1000000000LL));
  assert(!weak_near.states().at(cell).occupied);
  assert(weak_near.update({weak_cone},2000000000LL));
  assert(!weak_near.states().at(cell).occupied);
  assert(weak_near.update({weak_cone},2100000000LL));
  assert(weak_near.states().at(cell).occupied && weak_near.states().at(cell).near);
  Ray close_absence{{.85,.025,.12},origin,NoReturn};
  for (int i=0;i<50;++i) {
    weak_near.update({close_absence,weak_cone},2200000000LL+i*100000000LL);
    assert(weak_near.states().at(cell).occupied);
  }
  for (int i=0;i<35;++i) {
    weak_near.update({close_absence},8000000000LL+i*100000000LL);
  }
  // Absence alone is insufficient. Supply actual background measurements.
  assert(weak_near.states().at(cell).occupied);
  for (int i=0;i<35;++i) {
    weak_near.update({close_absence,wall},12000000000LL+i*100000000LL);
  }
  assert(!weak_near.states().at(cell).occupied);
  // Blind-zone stale decay: retain during hold window, clear after hold+decay, keep live hits.
  Parameters stale_p = p;
  stale_p.stale_hold_s = 8.0;
  stale_p.stale_decay = 0.6;
  Occupancy stale_map(stale_p);
  Point live_pt{1.2, 0.2, 0.25};
  Ray live_ray{live_pt, origin, Hit};
  Key live_cell = stale_map.key(live_pt);
  for (int i = 0; i < 6; ++i) {
    assert(stale_map.update({cone, live_ray}, 1000000000LL + i * 100000000LL));
  }
  assert(stale_map.states().at(cell).occupied);
  assert(stale_map.states().at(live_cell).occupied);
  for (int i = 1; i <= 75; ++i) {
    assert(stale_map.update({live_ray}, 1500000000LL + i * 100000000LL));
  }
  assert(stale_map.states().at(cell).occupied);
  assert(stale_map.states().at(live_cell).occupied);
  for (int i = 76; i <= 125; ++i) {
    assert(stale_map.update({live_ray}, 1500000000LL + i * 100000000LL));
  }
  assert(stale_map.states().count(cell)==0);
  assert(stale_map.states().at(live_cell).occupied);
  // A return in the next tile at offset two vetoes decay, offset three does not.
  Occupancy edge(stale_p);
  Key k{-1,-1,7};
  Ray marked{edge.center(k),origin,Hit|Near};
  assert(edge.update({marked},1000000000LL));
  const double score=edge.states().at(k).score;
  assert(edge.update({{edge.center({1,1,9}),origin,Protect}},9100000000LL));
  assert(edge.states().at(k).score==score);
  assert(edge.update({{edge.center({2,1,9}),origin,Protect}},9200000000LL));
  assert(edge.states().at(k).score<score);

  // Only the second origin is within range. Opposite passes clear the mark.
  Occupancy moving(p);
  Point high{.6,.02,.7};
  Key high_key=moving.key(high);
  assert(moving.update({{high,{.2,.02,.4},Hit|Near}},1000000000LL));
  std::vector<Ray> beams{
    {{.9,.02,1.0},{-.4,.02,.4},UpperReturn},
    {{1.,.01,1.0},{.2,.02,.4},UpperReturn},
    {{1.,.03,1.0},{.2,.02,.4},UpperReturn}};
  for (int i=0;i<4;++i) {
    assert(moving.update(beams,1600000000LL+i*100000000LL));
    assert(moving.states().at(high_key).occupied==(i<3));
  }
  // Cleared free-ray cells recycle back into free tiles while preserving negative prior.
  Occupancy recycle(stale_p);
  Point mid{1.05,.025,.12};
  Ray mid_hit{mid,origin,Hit}, mid_clear{{1.8,.025,.12},origin,Hit|Free};
  Key mid_key=recycle.key(mid);
  assert(recycle.update({mid_hit},1000000000LL));
  for (int i=1;i<=6;++i) assert(recycle.update({mid_clear},1600000000LL+i*100000000LL));
  assert(recycle.states().count(mid_key)==0);
  // Negative prior preserved: two hits still needed to climb back above entry (1.0).
  assert(recycle.update({mid_hit},2500000000LL));
  assert(!recycle.states().at(mid_key).occupied);
  std::cout<<"PASS near immediate mark, hit veto, occlusion retention, free-ray clearing, stale decay, duplicate rejection, reentry, rolling prune\n";
}
