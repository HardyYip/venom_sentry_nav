// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <geometry_msgs/msg/twist.hpp>
#include <optional>

#include <dwb_core/exceptions.hpp>
#include <dwb_core/trajectory_critic.hpp>
#include <nav2_core/controller.hpp>
#include <nav2_core/exceptions.hpp>
#include <nav2_costmap_2d/costmap_filters/filter_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "inflation_escape.hpp"
#include "stationary_braking_bound.hpp"

namespace rmul_c072_planner
{
namespace escape = inflation_escape;

class InflationAwareController : public nav2_core::Controller
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    base_ = controllers_.createSharedInstance(
      "pb_omni_pid_pursuit_controller::CollisionAwareOmniController");
    base_->configure(parent, name, tf, costmap);
    auto node = parent.lock();
    clock_ = node->get_clock();
    logger_ = node->get_logger();
    escape_plan_ = node->create_publisher<nav_msgs::msg::Path>("local_plan", rclcpp::QoS(1));
    costmap_ = std::move(costmap);
    tf_ = std::move(tf);
    nominal_speed_ = node->get_parameter(name + ".max_speed_xy").as_double();
    speed_limit_ = nominal_speed_;
    horizon_ = node->get_parameter(name + ".sim_time").as_double();
    braking_rate_ = std::min(-node->get_parameter(name + ".decel_lim_x").as_double(),
      -node->get_parameter(name + ".decel_lim_y").as_double());
    if (!(std::isfinite(braking_rate_) && braking_rate_ > 0.0)) {
      throw nav2_core::PlannerException("Inflation approach needs a positive braking rate");
    }
    const std::string bound_parameter=name + ".enable_stationary_braking_bound";
    if (!node->has_parameter(bound_parameter)) {
      node->declare_parameter(bound_parameter,false);
    }
    stationary_bound_enabled_=node->get_parameter(bound_parameter).as_bool();
    if (stationary_bound_enabled_) {
      const std::string accel_parameter=name + ".max_accel_xy";
      if (!node->has_parameter(accel_parameter)) {
        throw nav2_core::PlannerException("Stationary braking bound requires configured acceleration");
      }
      acceleration_bound_=std::max(braking_rate_,node->get_parameter(accel_parameter).as_double());
      if (!std::isfinite(acceleration_bound_) || acceleration_bound_<=0.) {
        throw nav2_core::PlannerException("Invalid stationary braking acceleration");
      }
      actual_command_subscription_=node->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel",rclcpp::QoS(10),
        [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {observeActualCommand(*msg);});
    }
    prediction_ = critics_.createSharedInstance("rmul_c072_planner::PredictedObstacleCritic");
    prediction_->initialize(node, "EscapePredictedObstacle", name, costmap_);
    radius_ = 0.0;
    for (const auto & p : costmap_->getRobotFootprint()) {
      radius_ = std::max(radius_, std::hypot(p.x, p.y));
    }
    if (costmap_->getRobotFootprint().empty() || radius_ >= escape::normal_clearance_m) {
      throw nav2_core::PlannerException("Inflation recovery needs the configured physical footprint");
    }
    RCLCPP_INFO(logger_, "C072 footprint radius %.3f m, normal clearance %.3f m, escape clearance %.3f m",
      radius_, escape::normal_clearance_m, escape::escape_end_clearance_m);
  }

  void activate() override
  {
    base_->activate();
    escape_plan_->on_activate();
  }
  void deactivate() override
  {
    resetEscape();
    escape_plan_->on_deactivate();
    base_->deactivate();
  }
  void cleanup() override
  {
    actual_command_subscription_.reset();
    prediction_.reset();
    escape_plan_.reset();
    base_->cleanup();
    base_.reset();
    plan_.poses.clear();
    costmap_.reset();
    tf_.reset();
  }

  void setPlan(const nav_msgs::msg::Path & path) override
  {
    plan_ = path;
    base_->setPlan(path);
  }

  void setSpeedLimit(const double & speed, const bool & percentage) override
  {
    base_->setSpeedLimit(speed, percentage);
    speed_limit_ = speed == nav2_costmap_2d::NO_SPEED_LIMIT ? nominal_speed_ :
      std::clamp(percentage ? nominal_speed_ * speed / 100.0 : speed, 0.0, nominal_speed_);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override
  {
    const escape::Point current{pose.pose.position.x, pose.pose.position.y};
    if (pose.header.frame_id != costmap_->getGlobalFrameID()) {
      throw nav2_core::PlannerException("Inflation recovery requires the controller costmap frame");
    }
    const auto stamp = rclcpp::Time(pose.header.stamp).seconds();
    updateSpeed(current, stamp);
    auto * grid = costmap_->getCostmap();
    bool needs_escape;
    {
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
      const auto threshold = escaping_ ? escape::escape_end_clearance_m : escape::normal_clearance_m;
      needs_escape = escape::clearance(*grid, current, threshold) < threshold ||
        escape::inscribed(*grid, current);
    }

    if (needs_escape) {
      auto output = escapeCommand(pose, current, stamp);
      if (published_escape_plan_ && !escaping_) {
        nav_msgs::msg::Path stopped;
        stopped.header = pose.header;
        escape_plan_->publish(stopped);
        published_escape_plan_ = false;
      }
      return output;
    }
    resetEscape();
    published_escape_plan_ = false;
    const auto started = std::chrono::steady_clock::now();
    auto command = base_->computeVelocityCommands(pose, velocity, goal_checker);
    const auto scored = std::chrono::steady_clock::now();
    const auto pose_age = clock_->now().seconds() - stamp;
    limitInwardApproach(command.twist, current, tf2::getYaw(pose.pose.orientation),
      reactionDelay(pose_age));
    const auto checked = std::chrono::steady_clock::now();
    const std::chrono::duration<double, std::milli> elapsed = checked - started;
    if (elapsed.count() > 50.0) {
      const std::chrono::duration<double, std::milli> scoring = scored - started;
      const std::chrono::duration<double, std::milli> braking = checked - scored;
      RCLCPP_DEBUG_THROTTLE(logger_, *clock_, 1000,
        "C072 controller timing at %.3f: DWB %.1f ms, braking check %.1f ms",
        stamp, scoring.count(), braking.count());
    }
    return command;
  }

private:
  // Includes the command transport, smoother and measured pre-brake delay.
  static double reactionDelay(double pose_age)
  {
    // The sweep starts at the sampled pose. Account for motion since that
    // sample before allowing for transport and the measured pre-brake delay.
    return 0.25 + std::clamp(pose_age, 0.0, 0.25);
  }

  double stoppingDistance(double speed, double reaction_seconds) const
  {
    return speed * reaction_seconds + speed * speed / (2.0 * braking_rate_);
  }

  double speedForStoppingDistance(double distance, double reaction_seconds) const
  {
    const double reaction_speed = braking_rate_ * reaction_seconds;
    return std::sqrt(reaction_speed * reaction_speed + 2.0 * braking_rate_ * distance) -
           reaction_speed;
  }

  void limitInwardApproach(
    geometry_msgs::msg::Twist & twist, escape::Point current, double yaw, double reaction_seconds)
  {
    constexpr double approach_speed = 0.18;
    auto * grid = costmap_->getCostmap();
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
    // Slow before the inner reserve, then allow a crawl toward a tangent
    // while retaining the absolute clearance and inscribed-cell checks.
    const auto outer_reserve = std::max(escape::normal_clearance_m,
      escape::clearance(*grid, current, escape::escape_end_clearance_m));

    // The smoother cannot immediately turn the last velocity into a new one.
    // Check the direction in which the chassis is already moving as well as
    // the requested direction. Brake first if the current motion is unsafe.
    bool soft_approach = false;
    const double measured_speed=brakingSpeed();
    if (std::isfinite(measured_speed) && measured_speed > .04) {
      const auto heading = std::atan2(estimated_velocity_.y, estimated_velocity_.x);
      const auto distance = stoppingDistance(measured_speed, reaction_seconds);
      const auto reserve =
        measured_speed > approach_speed ? outer_reserve : escape::normal_clearance_m;
      const bool blocked =
        escape::freeBrakingDistance(*grid, current, heading, distance, reserve) < distance;
      const bool hard_brake = blocked && (reserve <= escape::normal_clearance_m ||
        escape::freeBrakingDistance(*grid, current, heading, distance) < distance);
      soft_approach = blocked && !hard_brake;
      // Preserve full braking for insufficient hard clearance or a fast
      // approach into the outer reserve. At crawl speed, let a separately
      // checked tangential command continue instead of forcing a full stop.
      if (hard_brake || (soft_approach && measured_speed > 2.0 * approach_speed)) {
        twist.linear.x = 0.0;
        twist.linear.y = 0.0;
        RCLCPP_INFO_THROTTLE(logger_, *clock_, 1000,
          "C072 braking measured approach %.2f m/s (%s reserve) at %.3f with %.3f s delay",
          measured_speed, hard_brake ? "hard" : "outer", previous_stamp_, reaction_seconds);
        return;
      }
    }

    const auto speed = std::hypot(twist.linear.x, twist.linear.y);
    if (speed <= 0.0) {
      return;
    }
    const auto angle = yaw + std::atan2(twist.linear.y, twist.linear.x);
    const auto braking = stoppingDistance(speed, reaction_seconds);
    const auto inner_distance = escape::freeBrakingDistance(*grid, current, angle, braking);
    auto permitted = inner_distance < braking ?
      speedForStoppingDistance(inner_distance, reaction_seconds) : speed;
    if (soft_approach) {
      const auto distance = stoppingDistance(std::min(permitted, approach_speed), reaction_seconds);
      permitted = std::min(permitted, speedForStoppingDistance(
        escape::freeBrakingDistance(*grid, current, angle, distance, outer_reserve), reaction_seconds));
    }
    if (permitted > approach_speed && outer_reserve > escape::normal_clearance_m) {
      const auto outer_distance =
        escape::freeBrakingDistance(*grid, current, angle, braking, outer_reserve);
      if (outer_distance < braking) {
        permitted = std::min(permitted, std::max(approach_speed,
          speedForStoppingDistance(outer_distance, reaction_seconds)));
      }
    }
    twist.linear.x *= permitted / speed;
    twist.linear.y *= permitted / speed;
  }

  void resetEscape()
  {
    escaping_ = false;
    still_since_.reset();
  }

  void updateSpeed(escape::Point point, double stamp)
  {
    // Keep a real displacement window for the stationary gate. Point-LIO's
    // consecutive-pose derivative has large zero-mean jitter at rest; using
    // it to decide "still" can suppress escape forever. A 1 s net
    // displacement remains small for jitter but grows for real translation.
    if (!std::isfinite(stamp) || !std::isfinite(point.x) || !std::isfinite(point.y) ||
      (!stationary_history_.empty() &&
       (stamp < stationary_history_.back().t || stamp - stationary_history_.back().t > .5)))
    {
      stationary_history_.clear();
    }
    if (stationary_history_.empty() || stamp > stationary_history_.back().t + 1e-6) {
      stationary_history_.push_back({stamp, point.x, point.y});
      while (stationary_history_.size() > 2 && stamp - stationary_history_.front().t > 1.0) {
        stationary_history_.pop_front();
      }
    }
    if (previous_pose_ && stamp > previous_stamp_) {
      const auto dt = stamp - previous_stamp_;
      estimated_velocity_ = {(point.x - previous_pose_->x) / dt, (point.y - previous_pose_->y) / dt};
      estimated_speed_ = std::hypot(estimated_velocity_.x, estimated_velocity_.y);
    } else if (!previous_pose_ || stamp < previous_stamp_) {
      estimated_speed_ = std::numeric_limits<double>::infinity();
      still_since_.reset();
    }
    if (!previous_pose_ || stamp != previous_stamp_) {
      previous_pose_ = point;
      previous_stamp_ = stamp;
    }
  }

  void observeActualCommand(const geometry_msgs::msg::Twist & command)
  {
    const auto now=std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(command_mutex_);
    const bool zero=std::hypot(command.linear.x,command.linear.y)<=1e-5 &&
      std::abs(command.angular.z)<=1e-5;
    if (!zero) {
      zero_commands_since_.reset();
    } else if (!zero_commands_since_ || !last_actual_command_ ||
      std::chrono::duration<double>(now-*last_actual_command_).count()>.15)
    {
      zero_commands_since_=now;
    }
    last_actual_command_=now;
  }

  double brakingSpeed()
  {
    if (!stationary_bound_enabled_ || !stationarilyStopped(previous_stamp_)) {
      return estimated_speed_;
    }
    const double age=clock_->now().seconds()-previous_stamp_;
    if (!std::isfinite(age) || age<-.1 || age>.25) {return estimated_speed_;}
    const auto now=std::chrono::steady_clock::now();
    bool observed_zero=false;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      observed_zero=zero_commands_since_ && last_actual_command_ &&
        std::chrono::duration<double>(now-*zero_commands_since_).count()>=.8 &&
        std::chrono::duration<double>(now-*last_actual_command_).count()<=.15;
    }
    const double bound=stationaryBrakingBound(
      stationary_history_,estimated_speed_,acceleration_bound_,observed_zero);
    if (bound<estimated_speed_) {
      RCLCPP_DEBUG_THROTTLE(logger_,*clock_,1000,
        "C072 stationary braking bound %.3f m/s (raw %.3f m/s)",bound,estimated_speed_);
    }
    return bound;
  }

  bool stationarilyStopped(double stamp) const
  {
    if (stationary_history_.size() < 2 || stamp - stationary_history_.back().t > .2) {
      return false;
    }
    const auto &now = stationary_history_.back();
    // Pick the newest sample at least 0.8 s old; this is a net displacement,
    // not a sum of absolute increments, so back-and-forth odom jitter cancels.
    for (auto it = stationary_history_.rbegin(); it != stationary_history_.rend(); ++it) {
      const double span = now.t - it->t;
      if (span >= .25 && span <= .8) {
        return std::hypot(now.x - it->x, now.y - it->y) <= .04;
      }
    }
    return false;
  }

  geometry_msgs::msg::TwistStamped escapeCommand(
    const geometry_msgs::msg::PoseStamped & pose, escape::Point current, double stamp)
  {
    geometry_msgs::msg::TwistStamped output;
    output.header.stamp = clock_->now();
    const auto age = clock_->now().seconds() - stamp;
    if (!costmap_->isCurrent() || plan_.poses.empty() || age < -.1 || age > .25)
    {
      resetEscape();
      return output;
    }
    const auto reaction_seconds = reactionDelay(age);
    if (!escaping_) {
      if (!stationarilyStopped(stamp)) {
        still_since_.reset();
        return output;
      }
      if (!still_since_) {
        still_since_ = stamp;
      }
      if (stamp - *still_since_ < .05) {
        return output;
      }
    }
    geometry_msgs::msg::PoseStamped target;
    try {
      auto goal = plan_.poses.back();
      goal.header.frame_id = plan_.header.frame_id;
      goal.header.stamp = rclcpp::Time(0);
      target = tf_->transform(goal, pose.header.frame_id);
    } catch (const tf2::TransformException &) {
      resetEscape();
      return output;
    }

    auto * grid = costmap_->getCostmap();
    const auto limit = std::min(escape::escape_speed_mps, speed_limit_.load());
    if (limit <= 0.0) {
      return output;
    }
    std::optional<escape::Point> endpoint;
    double angle = 0.0;
    double speed = 0.0;
    {
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
      endpoint = escape::find(*grid, current, {target.pose.position.x, target.pose.position.y}, radius_);
      if (endpoint) {
        angle = std::atan2(endpoint->y - current.y, endpoint->x - current.x);
        // The outward ray is monotonic to the exit. Check enough clear
        // distance beyond it to stop from the requested exit speed.
        const auto required = stoppingDistance(limit, reaction_seconds);
        // find() already verified a 0.04 m clear stop_margin beyond *endpoint.
        const auto available = std::max(
          0.04, escape::freeBrakingDistance(*grid, *endpoint, angle, required));
        speed = available < required ? speedForStoppingDistance(available, reaction_seconds) : limit;
      }
    }
    if (!endpoint) {
      resetEscape();
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
        "C072 inflated position has no outward segment clear of occupied and unknown cells");
      return output;
    }
    if (speed <= 0.0) {
      resetEscape();
      return output;
    }
    const auto yaw = tf2::getYaw(pose.pose.orientation);
    if (!std::isfinite(yaw)) {
      resetEscape();
      return output;
    }
    const auto length = std::hypot(endpoint->x - current.x, endpoint->y - current.y);
    const auto reaction_end = length / speed + reaction_seconds;
    dwb_msgs::msg::Trajectory2D preview;
    for (int index = 0; index <= 30; ++index) {
      const auto t = horizon_ * index / 30.0;
      const auto braking_time = std::clamp(t - reaction_end, 0.0, speed / braking_rate_);
      const auto travel = speed * (std::min(t, reaction_end) + braking_time) -
        0.5 * braking_rate_ * braking_time * braking_time;
      const auto point = escape::along(current, angle, travel);
      geometry_msgs::msg::Pose2D sample;
      sample.x = point.x;
      sample.y = point.y;
      sample.theta = yaw;
      preview.poses.push_back(sample);
      preview.time_offsets.push_back(rclcpp::Duration::from_seconds(t));
    }
    prediction_->prepare(preview.poses.front(), nav_2d_msgs::msg::Twist2D{},
      preview.poses.back(), nav_2d_msgs::msg::Path2D{});
    try {
      prediction_->scoreTrajectory(preview);
    } catch (const dwb_core::IllegalTrajectoryException &) {
      resetEscape();
      return output;
    }
    if (!escaping_) {
      RCLCPP_INFO(logger_, "C072 leaving inner inflation at %.2f m/s after stopped clearance check", speed);
    }
    // Keep the same velocity gate contract as an ordinary DWB command.
    // This is the just-checked path, in the controller frame at the pose stamp.
    nav_msgs::msg::Path path;
    path.header = pose.header;
    path.poses.reserve(preview.poses.size());
    for (const auto & sample : preview.poses) {
      geometry_msgs::msg::PoseStamped point = pose;
      point.pose.position.x = sample.x;
      point.pose.position.y = sample.y;
      path.poses.push_back(std::move(point));
    }
    escape_plan_->publish(path);
    published_escape_plan_ = true;
    escaping_ = true;
    output.twist.linear.x = speed * std::cos(angle - yaw);
    output.twist.linear.y = speed * std::sin(angle - yaw);
    return output;
  }

  pluginlib::ClassLoader<nav2_core::Controller> controllers_{"nav2_core", "nav2_core::Controller"};
  pluginlib::ClassLoader<dwb_core::TrajectoryCritic> critics_{"dwb_core", "dwb_core::TrajectoryCritic"};
  nav2_core::Controller::Ptr base_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr escape_plan_;
  dwb_core::TrajectoryCritic::Ptr prediction_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("InflationAwareController")};
  nav_msgs::msg::Path plan_;
  double radius_{0.0};
  double horizon_{0.0};
  double braking_rate_{0.0};
  double nominal_speed_{0.0};
  std::atomic<double> speed_limit_{0.0};
  bool escaping_{false};
  bool published_escape_plan_{false};
  std::optional<double> still_since_;
  std::deque<TimedPose> stationary_history_;
  bool stationary_bound_enabled_{false};
  double acceleration_bound_{0.};
  std::mutex command_mutex_;
  std::optional<std::chrono::steady_clock::time_point> zero_commands_since_, last_actual_command_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr actual_command_subscription_;
  std::optional<escape::Point> previous_pose_;
  double previous_stamp_{0.0};
  escape::Point estimated_velocity_{0.0, 0.0};
  double estimated_speed_{std::numeric_limits<double>::infinity()};
};
}  // namespace rmul_c072_planner

PLUGINLIB_EXPORT_CLASS(rmul_c072_planner::InflationAwareController, nav2_core::Controller)
