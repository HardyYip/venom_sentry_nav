// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <functional>
#include <limits>
#include <mutex>
#include <queue>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <nav2_core/exceptions.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_navfn_planner/navfn_planner.hpp>
#include <opencv2/imgproc.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "inflation_escape.hpp"
#include "observed_motion.hpp"
#include "rmul_c072_planner/msg/observed_obstacles.hpp"

namespace rmul_c072_planner
{
using nav2_costmap_2d::Costmap2D;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using pb_omni_pid_pursuit_controller::observed_motion::Point;
using pb_omni_pid_pursuit_controller::observed_motion::Tracker;
using Cloud = sensor_msgs::msg::PointCloud2;
using Pose = geometry_msgs::msg::PoseStamped;

class ReserveNavfn : public nav2_navfn_planner::NavfnPlanner
{
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map) override
  {
    NavfnPlanner::configure(parent, name, tf, map);
    footprint_radius_ = map->getLayeredCostmap()->getCircumscribedRadius();
    if (!std::isfinite(footprint_radius_) || footprint_radius_ <= 0.) {
      throw std::runtime_error("Global costmap requires a valid robot footprint");
    }
    auto node = parent.lock();
    if (!node) {
      throw std::runtime_error("Missing planner node");
    }
    const auto horizon_parameter = name + ".moving_route_prediction_seconds";
    if (!node->has_parameter(horizon_parameter)) {
      node->declare_parameter(horizon_parameter, 2.25);
    }
    moving_route_prediction_seconds_ = node->get_parameter(horizon_parameter).as_double();
    if (!std::isfinite(moving_route_prediction_seconds_) ||
      moving_route_prediction_seconds_ < 0.5 || moving_route_prediction_seconds_ > 4.0)
    {
      throw std::invalid_argument("moving_route_prediction_seconds must be in [0.5, 4.0]");
    }
    const auto padding_parameter = name + ".static_route_preference_m";
    if (!node->has_parameter(padding_parameter)) {
      node->declare_parameter(padding_parameter, 0.);
    }
    static_route_preference_ = node->get_parameter(padding_parameter).as_double();
    if (!std::isfinite(static_route_preference_) ||
      static_route_preference_ < 0. || static_route_preference_ > 0.25)
    {
      throw std::invalid_argument("static_route_preference_m must be in [0, 0.25]");
    }
    const auto escape_parameter = name + ".allow_inflation_escape";
    if (!node->has_parameter(escape_parameter)) {
      node->declare_parameter(escape_parameter, false);
    }
    allow_inflation_escape_ = node->get_parameter(escape_parameter).as_bool();
    const auto mode = name + ".single_mid_odom";
    if (!node->has_parameter(mode)) node->declare_parameter(mode, false);
    single_ = node->get_parameter(mode).as_bool();
    observations_ = node->create_publisher<msg::ObservedObstacles>("c072/observed_obstacles", rclcpp::SensorDataQoS());
    background_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "map", rclcpp::QoS(1).transient_local().reliable(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> locked(tracks_mutex_);
        if (msg->info.resolution > 0.0 && msg->data.size() ==
          static_cast<std::size_t>(msg->info.width) * msg->info.height)
        {
          background_ = msg;
        }
      });
    const std::array<std::string, 2> sources{single_ ? "/rmul_demo/obstacles" : "mid/geometric_obstacles", "odin/obstacles"};
    for (std::size_t i = 0; i < (single_ ? 1u : sources.size()); ++i) {
      cloud_subs_[i] = node->create_subscription<Cloud>(
        sources[i], rclcpp::SensorDataQoS(), [this, i](Cloud::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> locked(tracks_mutex_);
          pending_[i].push_back(msg);
          if (pending_[i].size() > 4) {
            pending_[i].pop_front();
          }
        });
    }
    timer_ = node->create_wall_timer(std::chrono::milliseconds(40), [this]() {processClouds();});
  }

  void activate() override
  {
    NavfnPlanner::activate();
    observations_->on_activate();
  }

  void deactivate() override
  {
    observations_->on_deactivate();
    NavfnPlanner::deactivate();
  }

  void cleanup() override
  {
    timer_.reset();
    background_sub_.reset();
    for (auto & sub : cloud_subs_) {sub.reset();}
    {
      std::lock_guard<std::mutex> locked(tracks_mutex_);
      background_.reset();
      observations_.reset();
      for (auto & tracker : trackers_) {tracker.clear();}
      for (auto & queue : pending_) {queue.clear();}
    }
    previous_path_.poses.clear();
    NavfnPlanner::cleanup();
  }

  nav_msgs::msg::Path createPlan(const Pose & start, const Pose & goal) override
  {
    std::lock_guard<std::mutex> serial(plan_mutex_);
    Costmap2D original;
    {
      std::lock_guard<Costmap2D::mutex_t> locked(*costmap_->getMutex());
      original = *costmap_;
    }
    const auto resolution = original.getResolution();
    if (resolution <= 0.0 || original.getSizeInCellsX() < 2 || original.getSizeInCellsY() < 2) {
      throw nav2_core::PlannerException("Global costmap missing");
    }
    Pose plan_start = start;
    if (allow_inflation_escape_) {
      using namespace inflation_escape;
      const inflation_escape::Point origin{start.pose.position.x, start.pose.position.y};
      const inflation_escape::Point target{goal.pose.position.x, goal.pose.position.y};
      if (inflation_escape::clearance(original, target, normal_clearance_m) <
        normal_clearance_m || inscribed(original, target))
      {
        throw nav2_core::PlannerException("Requested goal is inside the inner obstacle reserve");
      }
      if (inflation_escape::clearance(original, origin, normal_clearance_m) <
        normal_clearance_m || inscribed(original, origin))
      {
        const double escape_radius =
          (single_ && footprint_radius_ > 0.0) ? (footprint_radius_ + 0.01) : padded_radius_m;
        const auto endpoint = find(original, origin, target, escape_radius);
        if (!endpoint) {
          throw nav2_core::PlannerException("Inflated start has no physically clear outward segment");
        }
        plan_start.pose.position.x = endpoint->x;
        plan_start.pose.position.y = endpoint->y;
      }
    }
    const bool escaping = distance(plan_start.pose.position, start.pose.position) > 1.e-6;
    const auto finish = [&](nav_msgs::msg::Path path) {
      if (escaping && !path.poses.empty()) {
        // Keep the validated segment from the actual robot to the ordinary planner start.
        path.poses.insert(path.poses.begin(), {start, plan_start});
        RCLCPP_INFO_THROTTLE(logger_, *clock_, 1500,
          "C072 retained a %.2f m outward segment for an inflated start",
          distance(start.pose.position, plan_start.pose.position));
      }
      return path;
    };
    Costmap2D preferred(original);
    std::vector<std::array<double,7>> swept;
    const bool moving = addPredictions(preferred,swept);
    if(single_ && !escaping) {
      auto direct=straightCorridor(original,start,goal);
      if(direct.poses.empty())direct=offsetLane(original,start,goal);
      // A wall edge moving along the wall need not force a U-turn.
      // Reject the shortcut for any predicted overlap along the lane.
      bool conflict=false;
      // Points newly revealed along a stationary wall can cause an
      // apparent tangential motion. Only change the route preference
      // when a long, measured wall supports this interpretation.
      // Tracks and local collision checks are never filtered.
      const double dx=goal.pose.position.x-start.pose.position.x;
      const double dy=goal.pose.position.y-start.pose.position.y;
      const double span=std::max(.001,std::hypot(dx,dy));
      const double ux=dx/span,uy=dy/span;
      auto wall=[&](const auto &q){
        const double lateral=ux*q[4]-uy*q[3];
        if(std::abs(lateral)>.05 || std::abs(ux*q[3]+uy*q[4])<.1)return false;
        int supported=0;
        for(int i=-12;i<=12;++i){
          bool hit=false;
          for(int j=-4;j<=4;++j){
            unsigned x,y;
            if(original.worldToMap(q[5]+i*.10*ux-j*.05*uy,q[6]+i*.10*uy+j*.05*ux,x,y) &&
                original.getCost(x,y)==LETHAL_OBSTACLE){hit=true;break;}
          }
          if(hit)++supported;
        }
        return supported>=10;
      };
      for(const auto &q:swept){
        if(direct.poses.empty())break;
        // Require the centre to stay outside the measured lane.
        if(wall(q) && std::abs(ux*(q[1]-start.pose.position.y)-uy*(q[0]-start.pose.position.x))>.45)continue;
        for(const auto &wp:direct.poses)if(std::hypot(wp.pose.position.x-q[0],wp.pose.position.y-q[1])<q[2]){
          conflict=true;break;
        }
        if(conflict)break;
      }
      if(!conflict && !direct.poses.empty()){
        previous_path_=direct;previous_goal_=goal;previous_selected_=clock_->now().seconds();
        RCLCPP_INFO_THROTTLE(logger_, *clock_, 1000,"C072 paired corridor certified");
        return direct;
      }
    }
    const double margin = .50 + resolution / std::sqrt(2.);
    struct RestoreMap
    {
      Costmap2D * & slot;
      Costmap2D * original;
      ~RestoreMap() {slot = original;}
    } guard{costmap_, costmap_};
    const auto blocked = lethalMask(original);
    cv::Mat distance;
    cv::distanceTransform(blocked, distance, cv::DIST_L2, cv::DIST_MASK_PRECISE);
    if (!moving && static_route_preference_ > 0.) {
      preferStaticClearance(preferred, distance, margin);
    }


    // Break symmetry during static departures. Bias the opposite side only
    // on a new private snapshot. All validity checks still use original.
    if (single_ && !moving && !escaping && !previous_path_.poses.empty() &&
        previous_goal_.header.frame_id==goal.header.frame_id &&
        this->distance(previous_goal_.pose.position,goal.pose.position)<.03 &&
        this->distance(previous_path_.poses.front().pose.position,start.pose.position)<.18 &&
        clock_->now().seconds()-previous_selected_>=0. &&
        clock_->now().seconds()-previous_selected_<3.) {
      const auto &o=start.pose.position;
      const auto dir=departure(previous_path_,o);
      const double dx=goal.pose.position.x-o.x,dy=goal.pose.position.y-o.y;
      const double det=dx*dir.y-dy*dir.x;
      if(std::abs(det)>.35*std::hypot(dx,dy)) {
        for(unsigned y=0;y<preferred.getSizeInCellsY();++y)
          for(unsigned x=0;x<preferred.getSizeInCellsX();++x) {
            double wx,wy;
            preferred.mapToWorld(x,y,wx,wy);
            const double cross=dx*(wy-o.y)-dy*(wx-o.x);
            if(cross*det>=0. || std::hypot(wx-o.x,wy-o.y)>1.6)continue;
            const auto cost=preferred.getCost(x,y);
            if(cost<200)preferred.setCost(x,y,cost+18);
          }
      }
    }

    // Use the C072 planner and its existing tolerance/orientation parameters.
    // Only the private planning snapshot is changed.
    for (double extra : {resolution / 2., 0.}) {
      Costmap2D planning_grid(preferred);
      for (unsigned int y = 0; y < original.getSizeInCellsY(); ++y) {
        for (unsigned int x = 0; x < original.getSizeInCellsX(); ++x) {
          if (distance.at<float>(y, x) * resolution <= margin + extra) {
            planning_grid.setCost(x, y, LETHAL_OBSTACLE);
          }
        }
      }
      costmap_ = &planning_grid;
      try {
        auto path = NavfnPlanner::createPlan(plan_start, goal);
        if (validPath(original, plan_start, path, margin)) {
          RCLCPP_INFO_THROTTLE(logger_, *clock_, 3000,
            "C072 clearance checked %zu global waypoints", path.poses.size());
          return escaping ? finish(std::move(path)) :
            stablePlan(original, start, goal, std::move(path), margin, moving);
        }
      } catch (const nav2_core::PlannerException &) {
        // Retry once with a wider grid for the interpolated NavFn segments.
      }
      costmap_ = &original;
    }
    // C072's local controller still enforces the independent hard reserve.
    // A stale or overly conservative global cell must not abort the entire
    // behavior tree before that controller can choose a safe local trajectory.
    // Fallback relaxes the extra static cell reserve. The finite predicted
    // occupancy costs still apply to the centre of the vehicle.
    // NavFn clears its discretized start cell in place. Keep the measured
    // snapshot intact for both the retained route and any recovery search.
    Costmap2D ordinary(moving ? preferred : original);
    costmap_ = &ordinary;
    auto original_path = NavfnPlanner::createPlan(plan_start, goal);
    costmap_ = &original;
    if (!original_path.poses.empty()) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 3000,
        "C072 ordinary NavFn route used with mandatory local clearance");
      return escaping ? finish(std::move(original_path)) :
        stablePlan(original, start, goal, std::move(original_path), margin, moving);
    }
    if (!escaping) {
      auto retained = stablePlan(original, start, goal, nav_msgs::msg::Path{}, margin, moving);
      if (!retained.poses.empty()) {
        return retained;
      }
    }
    auto recovered = recoverGridPath(original, preferred, distance, plan_start, goal, margin);
    if (recovered.poses.empty()) {
      return recovered;
    }
    RCLCPP_INFO_THROTTLE(logger_, *clock_, 1500,
      "C072 recovered a clearance-checked grid route after NavFn returned no path");
    return escaping ? finish(std::move(recovered)) :
      stablePlan(original, start, goal, std::move(recovered), margin, moving);
  }

private:
  bool single_{false};
  std::mutex plan_mutex_, tracks_mutex_;
  nav_msgs::msg::Path previous_path_;
  Pose previous_goal_;
  double previous_selected_{-1.};
  bool allow_inflation_escape_{false};
  double footprint_radius_{0.};
  double moving_route_prediction_seconds_{2.25};
  double static_route_preference_{0.};
  std::array<Tracker, 2> trackers_;
  std::array<std::deque<Cloud::ConstSharedPtr>, 2> pending_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr background_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr background_sub_;
  std::array<rclcpp::Subscription<Cloud>::SharedPtr, 2> cloud_subs_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp_lifecycle::LifecyclePublisher<msg::ObservedObstacles>::SharedPtr observations_;

  static double distance(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b)
  {
    return std::hypot(a.x - b.x, a.y - b.y);
  }

  static Point departure(const nav_msgs::msg::Path & path, const geometry_msgs::msg::Point & start)
  {
    for (const auto & pose : path.poses) {
      const auto & p = pose.pose.position;
      if (distance(p, start) >= .65) {return {p.x - start.x, p.y - start.y};}
    }
    return {};
  }

  nav_msgs::msg::Path stablePlan(const Costmap2D & map, const Pose & start, const Pose & goal,
    nav_msgs::msg::Path candidate, double margin, bool moving)
  {
    const double now = clock_->now().seconds();
    // Goal preparation can observe the preview route for up to eight seconds.
    // Carry its corridor into the first navigation replan only while it is
    // still valid on this snapshot and no measured obstacle is moving.
    constexpr double preview_handoff_seconds = 9.;
    const auto & origin = start.pose.position;
    if (!moving && !previous_path_.poses.empty() && now >= previous_selected_ &&
      now - previous_selected_ <= preview_handoff_seconds &&
      previous_goal_.header.frame_id == goal.header.frame_id &&
      distance(previous_goal_.pose.position, goal.pose.position) <= .03)
    {
      const auto near = std::min_element(previous_path_.poses.begin(), previous_path_.poses.end(),
        [&origin](const Pose & a, const Pose & b) {
          return distance(a.pose.position, origin) < distance(b.pose.position, origin);
        });
      if (distance(near->pose.position, origin) <= .20) {
        nav_msgs::msg::Path retained;
        retained.header = previous_path_.header;
        retained.header.stamp = clock_->now();
        retained.poses.assign(near, previous_path_.poses.end());
        const auto old_direction = departure(retained, origin);
        const auto new_direction = departure(candidate, origin);
        const bool reversal =
          old_direction.x * new_direction.x + old_direction.y * new_direction.y < (single_ ? .5 : 0.);
        if ((candidate.poses.empty() || reversal) && validPath(map, start, retained, margin)) {
          retained.poses.back().pose.orientation = goal.pose.orientation;
          RCLCPP_INFO_THROTTLE(logger_, *clock_, 1500,
            "C072 retained revalidated corridor %.2f s after preview or replan",
            now - previous_selected_);
          return retained;
        }
      }
    }
    if (!candidate.poses.empty()) {
      previous_path_ = candidate;
      previous_goal_ = goal;
      previous_selected_ = now;
    }
    return candidate;
  }

  void preferStaticClearance(Costmap2D & map, const cv::Mat & distance, double margin) const
  {
    const double resolution = map.getResolution();
    for (int y = 0; y < distance.rows; ++y) {
      const auto * distances = distance.ptr<float>(y);
      for (int x = 0; x < distance.cols; ++x) {
        const auto existing = map.getCost(x, y);
        if (existing >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
          continue;
        }
        const double reserve = distances[x] * resolution - margin;
        if (reserve > static_route_preference_) {
          continue;
        }
        const double risk = 1. - std::max(0., reserve) / static_route_preference_;
        const auto extra_cost = static_cast<unsigned char>(244. * std::sqrt(risk));
        map.setCost(x, y, std::max(existing, extra_cost));
      }
    }
  }

  static cv::Mat lethalMask(const Costmap2D & costmap)
  {
    cv::Mat mask(costmap.getSizeInCellsY(), costmap.getSizeInCellsX(), CV_8UC1);
    for (int y = 0; y < mask.rows; ++y) {
      for (int x = 0; x < mask.cols; ++x) {
        mask.at<unsigned char>(y, x) = costmap.getCost(x, y) >= LETHAL_OBSTACLE ? 0 : 255;
      }
    }
    return mask;
  }

  // Certify a straight centreline against complete grid squares. Expanding
  // each square by a square is conservative for a circular 0.50 m reserve.
  // Compute a continuous lane through paired walls in route coordinates.
  // Expand every occupied cell by its projected half width plus the lane
  // reserve. Each segment is bounded by the intersection at both ends.
  nav_msgs::msg::Path offsetLane(const Costmap2D &map,const Pose &a,const Pose &b)
  {
    const auto &o=a.pose.position;
    const double dx=b.pose.position.x-o.x,dy=b.pose.position.y-o.y;
    double len=std::hypot(dx,dy);const double r=map.getResolution();
    if(!(len>.4 && len<10.) || footprint_radius_>.300001 || r>.051)return nav_msgs::msg::Path{};
    double u=dx/len,v=dy/len;
    // Anchor nearly cardinal corridors to the grid, preserving the
    // exact lateral goal instead of rotating a tight grid fit on replan.
    if(std::abs(dy)<.22 && std::abs(v)<.14){u=std::copysign(1.,dx);v=0.;}
    if(std::abs(dx)<.22 && std::abs(u)<.14){v=std::copysign(1.,dy);u=0.;}
    len=dx*u+dy*v;
    const double target=dy*u-dx*v;
    const int n=std::ceil(len/(r*.5));
    const double ds=len/n;
    std::vector<double> lo(n+1,-.26),hi(n+1,.26),y(n+1);
    std::set<int> lft,rgt;
    for(unsigned j=0;j<map.getSizeInCellsY();++j)for(unsigned i=0;i<map.getSizeInCellsX();++i){
      const auto c=map.getCost(i,j);
      if(c<nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)continue;
      double x,z;map.mapToWorld(i,j,x,z);x-=o.x;z-=o.y;
      const double s=x*u+z*v,t=z*u-x*v;
      const double pad=r*.5+(c>=LETHAL_OBSTACLE?.45:1.e-6);
      const double extent=pad*(std::abs(u)+std::abs(v));
      if(s< -extent||s>len+extent||std::abs(t)>.26+extent)continue;
      if(c==LETHAL_OBSTACLE && std::abs(t)<.74)
        (t>0?lft:rgt).insert(static_cast<int>(std::floor(s/.32)));
      for(int k=std::max(0,int(std::floor((s-extent)/ds)));k<=std::min(n,int(std::ceil((s+extent)/ds)));++k){
        // Intersect constraints in grid axes. Projecting the wall and
        // reserve together onto the changing route normal can otherwise
        // reject an exactly fitting lane after a small heading change.
        double lower=-1e6,upper=1e6;
        auto band=[&](double delta,double lateral,double tangent){
          double w=pad+ds*std::abs(tangent);
          if(std::abs(lateral)<1.e-12)return std::abs(delta)<=w;
          double a=(delta-w)/lateral,b=(delta+w)/lateral;
          lower=std::max(lower,std::min(a,b));upper=std::min(upper,std::max(a,b));
          return lower<=upper;
        };
        if(!band(x-u*k*ds,-v,u)||!band(z-v*k*ds,u,v))continue;
        if(t>0)hi[k]=std::min(hi[k],lower);
        else lo[k]=std::max(lo[k],upper);
        if(lo[k]>hi[k]+1.e-8)return nav_msgs::msg::Path{};
      }
    }
    int paired=0;for(int k:lft)paired+=rgt.count(k);
    if(paired<2||lo[0]>1.e-8||hi[0]<-1.e-8||lo[n]>target+1.e-8||hi[n]<target-1.e-8)return nav_msgs::msg::Path{};
    lo[0]=hi[0]=0;lo[n]=hi[n]=y[n]=target;
    for(int k=n-1;k>=0;--k){
      lo[k]=std::max(lo[k],lo[k+1]-.4*ds);
      hi[k]=std::min(hi[k],hi[k+1]+.4*ds);
      if(lo[k]>hi[k]+1.e-8)return nav_msgs::msg::Path{};
    }
    for(int k=1;k<n;++k){
      double mid=lo[k]>-.259&&hi[k]<.259?.5*(hi[k]+lo[k]):0.;
      y[k]=std::max(std::max(y[k-1]-.4*ds,lo[k]),std::min(std::min(y[k-1]+.4*ds,hi[k]),mid));
    }
    for(int pass=0;pass<80;++pass)for(int k=1;k<n;++k)
      y[k]=std::max(lo[k],std::min(hi[k],.5*(y[k-1]+y[k+1])));
    nav_msgs::msg::Path path;path.header.frame_id=global_frame_;path.header.stamp=clock_->now();
    for(int k=0;k<=n;++k){
      if(k&&std::abs(y[k]-y[k-1])>.4*ds+1.e-7)return nav_msgs::msg::Path{};
      Pose p=a;p.header=path.header;
      p.pose.position.x=o.x+u*k*ds-v*y[k];p.pose.position.y=o.y+v*k*ds+u*y[k];
      unsigned i,j;
      if(!map.worldToMap(p.pose.position.x,p.pose.position.y,i,j))return nav_msgs::msg::Path{};
      if(k==n)p.pose=b.pose;
      path.poses.push_back(p);
    }
    return path;
  }

  nav_msgs::msg::Path straightCorridor(const Costmap2D &map, const Pose &a, const Pose &b)
  {
    const double x=a.pose.position.x, y=a.pose.position.y;
    const double dx=b.pose.position.x-x, dy=b.pose.position.y-y;
    const double len=std::hypot(dx,dy), res=map.getResolution();
    unsigned int mx,my;
    if (!std::isfinite(len) || len<.2 || footprint_radius_>.30+1e-6 ||
        !map.worldToMap(x,y,mx,my) || !map.worldToMap(x+dx,y+dy,mx,my)) return nav_msgs::msg::Path{};
    const double pad=.50+res*.5;
    std::set<int> left,right;
    for(unsigned j=0;j<map.getSizeInCellsY();++j) {
      for(unsigned i=0;i<map.getSizeInCellsX();++i) {
        const auto cost=map.getCost(i,j);
        if(cost<nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) continue;
        double u,v;
        map.mapToWorld(i,j,u,v);
        u-=x;v-=y;
        double lo=0.,hi=1.;
        auto intersects=[&](double center,double step,double extent){
          if(std::abs(step)<1e-12) return std::abs(center)<extent-1e-9;
          double t1=(center-extent)/step,t2=(center+extent)/step;
          lo=std::max(lo,std::min(t1,t2));hi=std::min(hi,std::max(t1,t2));
          return lo<hi;
        };
        const double e=cost>=LETHAL_OBSTACLE?pad:res*.5+1e-6;
        if(intersects(u,dx,e)&&intersects(v,dy,e)) return nav_msgs::msg::Path{};
        if(cost!=LETHAL_OBSTACLE) continue;
        double along=(u*dx+v*dy)/len, across=(v*dx-u*dy)/len;
        // Keep the already traversed wall samples during exit. Only the
        // support test looks behind us; collision checks cover the full path.
        if(along>=-1.2 && along<=len && std::abs(across)<.65)
          (across>0?left:right).insert(static_cast<int>(std::floor(along/.40)));
      }
    }
    int shared=0;
    for(int k:left) if(right.count(k)) ++shared;
    if(shared<2) return nav_msgs::msg::Path{};
    nav_msgs::msg::Path path;
    path.header.frame_id=global_frame_;path.header.stamp=clock_->now();
    const int n=static_cast<int>(std::ceil(len/(res*.5)));
    for(int k=0;k<=n;++k) {
      Pose p=a;p.header=path.header;p.pose.position.x=x+dx*k/n;p.pose.position.y=y+dy*k/n;
      if(k==n) p.pose=b.pose;
      path.poses.push_back(p);
    }
    return path;
  }

  static double clearance(const Costmap2D & map, double x, double y, double margin)
  {
    unsigned int mx, my;
    if (!map.worldToMap(x, y, mx, my)) {return 0.;}
    const auto radius = static_cast<int>(std::ceil(margin / map.getResolution())) + 1;
    double minimum = std::numeric_limits<double>::infinity();
    for (int gy = std::max(0, static_cast<int>(my) - radius);
      gy <= std::min(static_cast<int>(map.getSizeInCellsY()) - 1, static_cast<int>(my) + radius); ++gy)
    {
      for (int gx = std::max(0, static_cast<int>(mx) - radius);
        gx <= std::min(static_cast<int>(map.getSizeInCellsX()) - 1, static_cast<int>(mx) + radius); ++gx)
      {
        if (map.getCost(gx, gy) < LETHAL_OBSTACLE) {continue;}
        double wx, wy;
        map.mapToWorld(gx, gy, wx, wy);
        minimum = std::min(minimum, std::hypot(x - wx, y - wy));
      }
    }
    return minimum;
  }

  static bool validPath(const Costmap2D & map, const Pose & start, const nav_msgs::msg::Path & path,
    double margin)
  {
    if (path.poses.empty()) {return false;}
    auto from = start.pose.position;
    auto previous = clearance(map, from.x, from.y, margin);
    if (previous <= .50) {return false;}
    for (const auto & pose : path.poses) {
      const auto & to = pose.pose.position;
      const double dx = to.x - from.x, dy = to.y - from.y;
      if (!std::isfinite(dx) || !std::isfinite(dy)) {return false;}
      const auto count = std::max(1, static_cast<int>(std::ceil(
        std::hypot(dx, dy) / (map.getResolution() * .5))));
      for (int i = 1; i <= count; ++i) {
        const auto pad = clearance(map, from.x + dx * i / count, from.y + dy * i / count, margin);
        // C072 allows an outward-only exit when already inside the grid reserve.
        if (pad <= .50 || (pad <= margin && (previous > margin || pad + 1e-8 < previous))) {
          return false;
        }
        previous = pad;
      }
      from = to;
    }
    return previous > margin;
  }

  nav_msgs::msg::Path recoverGridPath(
    const Costmap2D & original, const Costmap2D & costs, const cv::Mat & distances,
    const Pose & start, const Pose & goal, double margin) const
  {
    const int width = distances.cols;
    const int height = distances.rows;
    const double resolution = original.getResolution();
    unsigned int start_x, start_y, goal_x, goal_y;
    const auto start_point = start.pose.position;
    const auto goal_point = goal.pose.position;
    if (!std::isfinite(start_point.x) || !std::isfinite(start_point.y) ||
      !std::isfinite(goal_point.x) || !std::isfinite(goal_point.y) ||
      !original.worldToMap(start.pose.position.x, start.pose.position.y, start_x, start_y) ||
      !original.worldToMap(goal.pose.position.x, goal.pose.position.y, goal_x, goal_y))
    {
      return nav_msgs::msg::Path{};
    }

    nav_msgs::msg::Path path;
    path.header.frame_id = global_frame_;
    path.header.stamp = clock_->now();
    const auto cell_pose = [&](int x, int y) {
        Pose pose;
        pose.header = path.header;
        original.mapToWorld(x, y, pose.pose.position.x, pose.pose.position.y);
        pose.pose.orientation.w = 1.0;
        return pose;
      };
    const auto clear_cell = [&](int x, int y) {
        const int edge_cells = std::min({x, y, width - 1 - x, height - 1 - y});
        return costs.getCost(x, y) < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE &&
               (edge_cells + 0.5) * resolution > margin &&
               distances.at<float>(y, x) * resolution > margin;
      };

    std::vector<double> travel(static_cast<std::size_t>(width) * height,
      std::numeric_limits<double>::infinity());
    std::vector<int> parent(travel.size(), -1);
    std::vector<bool> target(travel.size(), false);
    using Entry = std::pair<double, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
    const auto heuristic = [&](int x, int y) {
        return std::abs(x - static_cast<int>(goal_x)) + std::abs(y - static_cast<int>(goal_y));
      };
    const auto anchors = [&](unsigned int mx, unsigned int my, const auto & connect) {
        for (int y = std::max(0, static_cast<int>(my) - 2);
          y <= std::min(static_cast<int>(my) + 2, height - 1); ++y)
        {
          for (int x = std::max(0, static_cast<int>(mx) - 2);
            x <= std::min(static_cast<int>(mx) + 2, width - 1); ++x)
          {
            if (clear_cell(x, y)) {
              connect(x, y, cell_pose(x, y));
            }
          }
        }
      };
    nav_msgs::msg::Path connector;
    connector.poses.resize(1);
    anchors(start_x, start_y, [&](int x, int y, const Pose & anchor) {
        connector.poses.front() = anchor;
        if (validPath(original, start, connector, margin)) {
          const int index = y * width + x;
          travel[index] = distance(start.pose.position, anchor.pose.position) / resolution;
          parent[index] = index;
          queue.emplace(travel[index] + heuristic(x, y), index);
        }
      });
    connector.poses.front() = goal;
    bool has_target = false;
    anchors(goal_x, goal_y, [&](int x, int y, const Pose & anchor) {
        if (validPath(original, anchor, connector, margin)) {
          target[y * width + x] = true;
          has_target = true;
        }
      });
    if (!has_target) {
      return nav_msgs::msg::Path{};
    }

    // Use cardinal edges. For an occupied grid center, the minimum
    // distance to such a one-cell edge occurs at one of its endpoints.
    constexpr std::array<std::pair<int, int>, 4> neighbors{{{1, 0}, {0, 1}, {-1, 0}, {0, -1}}};
    int reached = -1;
    while (!queue.empty()) {
      const auto [priority, index] = queue.top();
      queue.pop();
      const int x = index % width, y = index / width;
      if (priority > travel[index] + heuristic(x, y)) {
        continue;
      }
      if (target[index]) {
        reached = index;
        break;
      }
      for (const auto & [dx, dy] : neighbors) {
        const int nx = x + dx, ny = y + dy;
        if (nx < 0 || ny < 0 || nx >= width || ny >= height || !clear_cell(nx, ny)) {
          continue;
        }
        const int next = ny * width + nx;
        const double next_cost = travel[index] + 1.0 + costs.getCost(nx, ny) / 63.0;
        if (next_cost < travel[next]) {
          travel[next] = next_cost;
          parent[next] = index;
          queue.emplace(next_cost + heuristic(nx, ny), next);
        }
      }
    }
    if (reached < 0) {
      return nav_msgs::msg::Path{};
    }
    for (int index = reached;; index = parent[index]) {
      path.poses.push_back(cell_pose(index % width, index / width));
      if (index == parent[index]) {
        break;
      }
    }
    std::reverse(path.poses.begin(), path.poses.end());
    path.poses.insert(path.poses.begin(), start);
    path.poses.push_back(goal);
    for (auto & pose : path.poses) {
      pose.header = path.header;
    }
    if (use_final_approach_orientation_) {
      const auto before_goal = std::find_if(path.poses.rbegin() + 1, path.poses.rend(),
        [&](const Pose & pose) {
          return distance(pose.pose.position, goal.pose.position) > 1.e-6;
        });
      if (before_goal != path.poses.rend()) {
        const auto dx = goal.pose.position.x - before_goal->pose.position.x;
        const auto dy = goal.pose.position.y - before_goal->pose.position.y;
        tf2::Quaternion orientation;
        orientation.setRPY(0.0, 0.0, std::atan2(dy, dx));
        path.poses.back().pose.orientation = tf2::toMsg(orientation);
      }
    }
    return validPath(original, start, path, margin) ? path : nav_msgs::msg::Path{};
  }

  bool nearStatic(double x, double y) const
  {
    const auto & g = *background_;
    const auto & q = g.info.origin.orientation;
    const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.z * q.z + q.y * q.y));
    const double dx = x - g.info.origin.position.x, dy = y - g.info.origin.position.y;
    const int mx = std::floor((std::cos(yaw) * dx + std::sin(yaw) * dy) / g.info.resolution);
    const int my = std::floor((-std::sin(yaw) * dx + std::cos(yaw) * dy) / g.info.resolution);
    if (mx < 0 || my < 0 || mx >= static_cast<int>(g.info.width) || my >= static_cast<int>(g.info.height)) {
      return true;
    }
    for (int j = std::max(0, my - 2); j <= std::min(static_cast<int>(g.info.height) - 1, my + 2); ++j) {
      for (int i = std::max(0, mx - 2); i <= std::min(static_cast<int>(g.info.width) - 1, mx + 2); ++i) {
        if (g.data[j * g.info.width + i] >= 65) {return true;}
      }
    }
    return false;
  }

  void processClouds()
  {
    std::lock_guard<std::mutex> lock(tracks_mutex_);
    if (!single_ && (!background_ || background_->header.frame_id != global_frame_)) {return;}
    const double now = clock_->now().seconds();
    for (std::size_t i = 0; i < trackers_.size(); ++i) {
      auto & queue = pending_[i];
      while (!queue.empty()) {
        const auto msg = queue.front();
        const auto time = rclcpp::Time(msg->header.stamp);
        const auto age = now - time.seconds();
        if (age > .5 || age < -.1) {queue.pop_front();continue;}
        tf2::Transform transform;
        try {
          tf2::fromMsg(tf_->lookupTransform(global_frame_, msg->header.frame_id, time).transform,
            transform);
        } catch (const tf2::TransformException &) {
          break;  // TF may arrive on the next spin.
        }
        queue.pop_front();
        if (single_ && (msg->header.frame_id != global_frame_ || global_frame_!="odom")) continue;
        if (msg->is_bigendian || msg->height != 1 || msg->point_step != (single_?12u:16u) ||
          msg->row_step != msg->width * msg->point_step || msg->data.size() != msg->row_step)
        {
          continue;
        }
        std::vector<Point> points;
        std::set<std::pair<int, int>> cells;
        try {
          if (msg->width) {
            sensor_msgs::PointCloud2ConstIterator<float> x(*msg, "x"), y(*msg, "y"), z(*msg, "z");
            for (; x != x.end() && points.size() < 1024; ++x, ++y, ++z) {
              if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) {continue;}
              const auto p = transform * tf2::Vector3(*x, *y, *z);
              if (p.z() < .06 || p.z() > 2. || (!single_ && nearStatic(p.x(), p.y()))) {continue;}
              if (cells.emplace(std::floor(p.x() / .025), std::floor(p.y() / .025)).second) {
                points.push_back({p.x(), p.y()});
              }
            }
          }
        } catch (const std::runtime_error &) {
          continue;
        }
        trackers_[i].update(time.seconds(), Tracker::clusters(points));
      }
    }
    auto observations = observations_;
    if (!observations || !observations->is_activated()) {return;}
    msg::ObservedObstacles update;
    update.header.stamp = clock_->now();
    update.header.frame_id = global_frame_;
    for (const auto & tracker : trackers_) {
      for (const auto & track : tracker.active(now)) {
        if (now - track.stamp > .5) {continue;}
        msg::ObservedObstacle sample;
        sample.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(track.stamp * 1.e9)));
        sample.center.x = track.center.x;
        sample.center.y = track.center.y;
        sample.velocity.x = track.velocity.x;
        sample.velocity.y = track.velocity.y;
        sample.radius = track.radius;
        update.obstacles.push_back(sample);
      }
    }
    observations->publish(update);
  }

  bool addPredictions(Costmap2D & grid,std::vector<std::array<double,7>> &swept)
  {
    std::lock_guard<std::mutex> lock(tracks_mutex_);
    const double now = clock_->now().seconds(), res = grid.getResolution();
    unsigned int confirmed = 0;
    unsigned int tentative = 0;
    const auto mark_prediction = [&](const auto & track, double horizon) {
      const auto age = std::max(0.0, now - track.stamp);
      if (age > .5) {
        return false;
      }
      for (double t = age; t <= age + horizon; t += .05) {
        const double x = track.center.x + track.velocity.x * t;
        const double y = track.center.y + track.velocity.y * t;
        swept.push_back({x,y,footprint_radius_+std::max(.20,track.radius)+.10+.05*t,track.velocity.x,track.velocity.y,track.center.x,track.center.y});
        const double radius = footprint_radius_ + std::max(.20, track.radius) + .12 + .15 * t;
        unsigned int mx, my;
        if (!grid.worldToMap(x, y, mx, my)) {continue;}
        const int extent = std::ceil(radius/res);
        for (int j = std::max(0, static_cast<int>(my) - extent);
          j <= std::min(static_cast<int>(grid.getSizeInCellsY()) - 1, static_cast<int>(my) + extent); ++j)
        {
          for (int i = std::max(0, static_cast<int>(mx) - extent);
            i <= std::min(static_cast<int>(grid.getSizeInCellsX()) - 1, static_cast<int>(mx) + extent); ++i)
          {
            double wx, wy;
            grid.mapToWorld(i, j, wx, wy);
            if (std::hypot(x - wx, y - wy) <= radius &&
              grid.getCost(i, j) < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
            {
              // A motion hypothesis shapes the route. Only actual costmap
              // occupancy participates in the independent clearance check.
              // Soften the far end of an uncertain track rather than
              // treating three seconds of motion as a stationary wall.
              const double dt=std::max(0.,t-age-1.0);
              const auto penalty=static_cast<unsigned char>(single_?250./(1.+dt*dt):250.);
              grid.setCost(i,j,std::max(grid.getCost(i,j),penalty));
            }
          }
        }
      }
      return true;
    };
    for (const auto & tracker : trackers_) {
      for (const auto & track : tracker.active(now)) {
        confirmed += mark_prediction(track, moving_route_prediction_seconds_);
      }
      // Two coherent measurements are enough for a short, soft routing
      // preference. Hard prediction still requires the confirmed tracker.
      for (const auto & track : tracker.tentative(now)) {
        tentative += mark_prediction(track, std::min(1.5, moving_route_prediction_seconds_));
      }
    }
    if (confirmed || tentative) {
      RCLCPP_INFO_THROTTLE(logger_, *clock_, 1000,
        "Planning around %u confirmed and %u tentative moving tracks", confirmed, tentative);
    }
    return confirmed || tentative;
  }
};
}  // namespace rmul_c072_planner

PLUGINLIB_EXPORT_CLASS(rmul_c072_planner::ReserveNavfn, nav2_core::GlobalPlanner)
