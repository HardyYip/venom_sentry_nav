#include "rmul_evidence_costmap/occupancy.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include <memory>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <chrono>
#include <mutex>

namespace rmul_evidence_costmap
{
class EvidenceLayer : public nav2_costmap_2d::CostmapLayer
{
public:
  void onInitialize() override
  {
    auto node = node_.lock();
    Parameters p;
    auto number = [&](const std::string & name, double & value) {
      declareParameter(name, rclcpp::ParameterValue(value));
      node->get_parameter(getFullName(name), value);
    };
    p.xy = layered_costmap_->getCostmap()->getResolution();
    number("z_resolution",p.z);
    number("min_obstacle_height",p.min_height);
    number("max_obstacle_height",p.max_height);
    number("hit",p.hit);
    number("miss",p.miss);
    number("entry_threshold",p.entry);
    number("exit_threshold",p.exit);
    number("score_clip",p.clip);
    number("immature_decay",p.immature_decay);
    number("recent_hit_hold",p.recent_hit_hold);
    number("stale_hold_s",p.stale_hold_s);
    number("stale_decay",p.stale_decay);
    number("raytrace_min_range",p.min_range);
    number("raytrace_max_range",p.max_range);
    number("endpoint_margin",p.endpoint_margin);
    number("sensor_timeout",timeout_);
    number("body_history_radius",body_history_radius_);
    if (!(body_history_radius_>=0. && body_history_radius_<=.30)) {
      throw std::invalid_argument("invalid body history radius");
    }
    number("current_mark_persistence",current_mark_persistence_);
    p.transient_floor_seed = current_mark_persistence_ >= .35;
    min_height_=p.min_height;max_height_=p.max_height;
    int hits = p.maturity_hits;
    declareParameter("maturity_hits",rclcpp::ParameterValue(hits));
    node->get_parameter(getFullName("maturity_hits"),hits);
    if (hits <= 0 || !(timeout_ > 0.) || current_mark_persistence_<0. || current_mark_persistence_>timeout_) {throw std::invalid_argument("invalid evidence timing");}
    p.maturity_hits = static_cast<unsigned>(hits);
    declareParameter("topic",rclcpp::ParameterValue(std::string("/rmul_demo/ray_evidence")));
    node->get_parameter(getFullName("topic"),topic_);
    declareParameter("enabled",rclcpp::ParameterValue(true));
    node->get_parameter(getFullName("enabled"),enabled_);
    core_ = std::make_unique<Occupancy>(p);
    default_value_ = nav2_costmap_2d::FREE_SPACE;
    matchSize();
    current_ = false;
    last_received_ = 0;
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    subscription_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      topic_, rclcpp::SensorDataQoS().keep_last(1), [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
        receive(*msg);
      }, options);
  }
  void activate() override {std::lock_guard<std::mutex> lock(mutex_); active_ = true; current_ = false; RCLCPP_INFO(logger_, "Evidence layer activated");}
  void deactivate() override {std::lock_guard<std::mutex> lock(mutex_); active_ = false; current_ = false; RCLCPP_INFO(logger_, "Evidence frames received=%zu applied=%zu timing_rejected=%zu",received_.load(),applied_.load(),timing_rejected_.load());}
  bool isClearable() override {return false;}
  // A Nav2 recovery may reset its master grid; measured occupied evidence
  // must survive that operation. The next update reprojects existing cells.
  void reset() override {std::lock_guard<std::mutex> lock(mutex_); current_ = false;}

  void updateBounds(double base_x, double base_y, double, double * min_x, double * min_y,
    double * max_x, double * max_y) override
  {
    BoundsGuard guard(mutex_, bounds_waiters_, cv_);
    if (!enabled_ || !core_) {return;}
    auto master = layered_costmap_->getCostmap();
    // This layer is rebuilt from world keys every update. Align its index
    // origin exactly to the master rather than independently rounding a
    // rolling-window shift (which can diverge by one cell at float boundaries).
    if (getOriginX()!=master->getOriginX() || getOriginY()!=master->getOriginY() ||
      getSizeInCellsX()!=master->getSizeInCellsX() || getSizeInCellsY()!=master->getSizeInCellsY()) {
      resizeMap(master->getSizeInCellsX(),master->getSizeInCellsY(),master->getResolution(),
        master->getOriginX(),master->getOriginY());
    }
    const double xmin = master->getOriginX(), ymin = master->getOriginY();
    const double xmax = xmin + getSizeInCellsX() * getResolution();
    const double ymax = ymin + getSizeInCellsY() * getResolution();
    const auto now = clock_->now().nanoseconds();
    core_->prune(xmin,ymin,xmax,ymax);
    resetMap(0,0,getSizeInCellsX(),getSizeInCellsY());
    // Keep only previously validated interior exclusions while the source
    // stalls. A new hit, changed footprint position or missing state revokes
    // exclusion. This does not change current_ or authorize navigation.
    const bool report=now-last_report_>=1000000000LL;
    if (report) {last_report_=now;}
    unsigned logged=0;
    std::unordered_map<Key,int64_t,KeyHash> interior;
    for (const auto & item : core_->states()) {
      if (!item.second.occupied) {continue;}
      const auto world = core_->center(item.first);
      // Suppress stale history strictly within the current circular base.
      // Do not destroy world memory, suppress live hits, or touch other layers.
      if (item.second.last_hit>0 && core_->stamp()-item.second.last_hit>=500000000LL) {
        const auto old=interior_.find(item.first);
        const bool retained=old!=interior_.end() && old->second==item.second.last_hit;
        const bool fresh=active_ && last_received_>0 && now>=core_->stamp() &&
          now-core_->stamp()<=timeout_*1e9 && now-last_received_<=timeout_*1e9;
        if ((fresh || retained) && insideHistory(world,base_x,base_y,getResolution(),
            body_history_radius_,now,item.second.last_hit,core_->stamp(),retained)) {
          interior.emplace(item.first,item.second.last_hit);
          continue;
        }
      }
      if (report && logged<32 && std::hypot(world[0]-base_x,world[1]-base_y)<.75 &&
          now-item.second.last_hit>500000000LL) {
        const auto & s=item.second;
        RCLCPP_INFO(logger_, "Residual %d %d %d age=%.2f near=%d weak=%d strong=%d support=%u independent=%d pass=%u group=%u native=%u absence=%u",
          item.first.x,item.first.y,item.first.z,(now-s.last_hit)*1e-9,
          int(s.near),int(s.weak_near_confirmed),int(s.strong_support),s.group.support,
          int(s.group.independent),s.pass_count,s.group.frames,s.group.native,s.absence_frames);
        ++logged;
      }
      unsigned int x, y;
      if (master->worldToMap(world[0],world[1],x,y)) {setCost(x,y,nav2_costmap_2d::LETHAL_OBSTACLE);}
    }
    interior_.swap(interior);
    // Preserve exact current measured marking coordinates as an observation
    // overlay. Old evidence uses the probabilistic volume; only actual,
    // source-fresh current returns enter this bounded overlay.
    while (!current_marks_.empty() && now-current_marks_.front().first>current_mark_persistence_*1e9) {
      current_marks_.pop_front();
    }
    for (const auto & frame : current_marks_) {
      for (const auto & point : frame.second) {
        unsigned int x,y;
        if (master->worldToMap(point[0],point[1],x,y)) {setCost(x,y,nav2_costmap_2d::LETHAL_OBSTACLE);}
      }
    }
    if (core_->states().size()>0) {RCLCPP_INFO_ONCE(logger_, "Evidence projection %zu states window [%.2f %.2f %.2f %.2f]",core_->states().size(),xmin,ymin,xmax,ymax);}
    current_ = active_ && last_received_ > 0 &&
      now - last_received_ <= timeout_ * 1e9 &&
      now - core_->stamp() <= timeout_ * 1e9;
    // Recompute the bounded rolling costmap, including cells that disappeared,
    // so the following inflation layer withdraws their old inflation.
    *min_x = std::min(*min_x,xmin);
    *min_y = std::min(*min_y,ymin);
    *max_x = std::max(*max_x,xmax);
    *max_y = std::max(*max_y,ymax);
  }
  void updateCosts(nav2_costmap_2d::Costmap2D & master,
    int min_i,int min_j,int max_i,int max_j) override
  {
    if (enabled_) {updateWithMax(master,min_i,min_j,max_i,max_j);}
  }

private:
  void receive(const sensor_msgs::msg::PointCloud2 & msg)
  {
    auto node = node_.lock();
    ++received_;
    RCLCPP_INFO_ONCE(logger_, "Evidence received frame=%s width=%u height=%u step=%u row=%u bytes=%zu",msg.header.frame_id.c_str(),msg.width,msg.height,msg.point_step,msg.row_step,msg.data.size());
    if (!node || msg.header.frame_id != layered_costmap_->getGlobalFrameID() ||
      msg.width == 0 || msg.height != 1 || msg.is_bigendian ||
      msg.point_step != 28 || msg.row_step != msg.width * 28u ||
      msg.data.size() != msg.row_step)
    {RCLCPP_WARN_ONCE(logger_, "Invalid evidence layout or frame");return;}
    const auto now = clock_->now().nanoseconds();
    const auto stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
    if (stamp <= 0 || now - stamp > timeout_ * 1e9 || stamp - now > 100000000) {++timing_rejected_;RCLCPP_WARN_ONCE(logger_,"Evidence timing rejected age %.3f",(now-stamp)*1e-9);return;}
    const std::array<std::string,7> names{"x","y","z","origin_x","origin_y","origin_z","flags"};
    for (size_t i = 0; i < names.size(); ++i) {
      auto field = std::find_if(msg.fields.begin(),msg.fields.end(),[&](const auto & f) {
        return f.name == names[i] && f.offset == 4*i &&
          f.datatype == sensor_msgs::msg::PointField::FLOAT32 && f.count == 1;
      });
      if (field == msg.fields.end()) {RCLCPP_WARN_ONCE(logger_,"Evidence field rejected: %s",names[i].c_str());return;}
    }
    sensor_msgs::PointCloud2ConstIterator<float> x(msg,"x"),y(msg,"y"),z(msg,"z"),
      ox(msg,"origin_x"),oy(msg,"origin_y"),oz(msg,"origin_z"),flags(msg,"flags");
    std::vector<Ray> rays;
    rays.reserve(msg.width);
    for (; x != x.end(); ++x,++y,++z,++ox,++oy,++oz,++flags) {
      if (!std::isfinite(*flags) || *flags < 1 || *flags > UpperReturn || std::floor(*flags) != *flags) {continue;}
      const auto bits=static_cast<unsigned>(*flags);
      if ((bits & NoReturn) && bits!=NoReturn) {continue;}
      rays.push_back({{*x,*y,*z},{*ox,*oy,*oz},bits});
    }
    using Clock = std::chrono::steady_clock;
    using Ms = std::chrono::duration<double,std::milli>;
    Occupancy::Timing timing;
    const auto waiting=Clock::now();
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait(lock, [this]() { return bounds_waiters_.load(std::memory_order_acquire) == 0; });
    const auto acquired=Clock::now();
    if (active_ && core_->update(rays,stamp,&timing)) {
      last_received_ = now; ++applied_;
      if (current_mark_persistence_>0.) {
        std::vector<Point> marks;
        for (const auto & ray : rays) {
          const auto & p=ray.endpoint;
          if ((ray.flags&Hit) && std::isfinite(p[0]) && std::isfinite(p[1]) &&
            p[2]>=min_height_ && p[2]<=max_height_) {
            if (ray.flags & WeakNear) {
              const auto state=core_->states().find(core_->key(p));
              if (state==core_->states().end() || !state->second.occupied) {continue;}
            }
            marks.push_back(p);
          }
        }
        current_marks_.emplace_back(stamp,std::move(marks));
        while (!current_marks_.empty() && stamp-current_marks_.front().first>current_mark_persistence_*1e9) {
          current_marks_.pop_front();
        }
      }
      const auto states=core_->states().size();
      lock.unlock();
      const double held=Ms(Clock::now()-acquired).count();
      const double wait=Ms(acquired-waiting).count();
      RCLCPP_INFO_ONCE(logger_, "Evidence applied: %zu rays, %zu states",rays.size(),states);
      if (held+wait>=50.) {
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
          "%s slow evidence: wait=%.2fms held=%.2fms upper=%.2fms decay=%.2fms "
          "rays=%zu upper_rays=%zu candidates=%zu states=%zu",
          node->get_name(),wait,held,timing.upper_ms,timing.decay_ms,
          rays.size(),timing.upper_rays,timing.upper_candidates,states);
      }
    } else {
      RCLCPP_WARN_ONCE(logger_, "Evidence rejected by core: active=%d rays=%zu",active_,rays.size());
    }
  }
  struct BoundsGuard {
    std::atomic<unsigned> & waiters;
    std::condition_variable & cv;
    std::unique_lock<std::mutex> lock;
    BoundsGuard(std::mutex & m, std::atomic<unsigned> & w, std::condition_variable & c)
    : waiters(w), cv(c)
    {
      waiters.fetch_add(1, std::memory_order_acq_rel);
      lock = std::unique_lock<std::mutex>(m);
    }
    ~BoundsGuard()
    {
      waiters.fetch_sub(1, std::memory_order_acq_rel);
      if (lock.owns_lock()) {lock.unlock();}
      cv.notify_all();
    }
  };
  std::unordered_map<Key,int64_t,KeyHash> interior_;
  int64_t last_report_{0};
  std::mutex mutex_;
  std::condition_variable cv_;
  std::atomic<unsigned> bounds_waiters_{0};
  std::unique_ptr<Occupancy> core_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  std::string topic_;
  double body_history_radius_{0.};
  double timeout_{.35};
  double current_mark_persistence_{0.},min_height_{.06},max_height_{.85};
  std::deque<std::pair<int64_t,std::vector<Point>>> current_marks_;
  int64_t last_received_{0};
  bool active_{false};
  std::atomic<size_t> received_{0}, applied_{0}, timing_rejected_{0};
};
}
PLUGINLIB_EXPORT_CLASS(rmul_evidence_costmap::EvidenceLayer, nav2_costmap_2d::Layer)
