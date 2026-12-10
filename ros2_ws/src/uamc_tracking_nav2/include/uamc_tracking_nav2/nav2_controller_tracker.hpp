#ifndef UAMC_TRACKING_NAV2__NAV2_CONTROLLER_TRACKER_HPP_
#define UAMC_TRACKING_NAV2__NAV2_CONTROLLER_TRACKER_HPP_

#include <atomic>
#include <memory>
#include <string>
#include <thread>

#include "nav2_core/controller.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "uamc_tracking/tracker.hpp"

namespace uamc
{
// Turns a controller's forward speed and yaw rate into a clamped steering
// angle. This is the only place that converts a Twist into steering:
// curvature = omega / v, delta = atan(L * curvature), clamped to
// +-max_steering; `saturated` says the clamp acted. A speed that is not
// positive and finite, or a non-finite yaw rate, cannot be converted.
TrackResult steering_from_twist(
  double speed_mps, double yaw_rate_rps, double wheelbase_m, double max_steering_rad);

// Never reports the goal reached: mission owns completion, a controller
// reaching the end of its path must not end tracking.
class EndlessGoalChecker : public nav2_core::GoalChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr &, const std::string &,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override {}
  void reset() override {}
  bool isGoalReached(
    const geometry_msgs::msg::Pose &, const geometry_msgs::msg::Pose &,
    const geometry_msgs::msg::Twist &) override {return false;}
  bool getTolerances(geometry_msgs::msg::Pose & pose, geometry_msgs::msg::Twist & velocity) override;
};

// Hosts one nav2_core::Controller plugin, loaded by class name, behind the
// Tracker seam. It owns a lifecycle node (the plugin's `parent`) and an empty
// in-process Costmap2DROS, both spun on the host's own executor thread; the
// caller only calls track(), from one thread at a time. See the package README
// for the parameters.
class Nav2ControllerTracker : public Tracker
{
public:
  Nav2ControllerTracker() = default;
  ~Nav2ControllerTracker() override;
  void initialize(const TrackerConfig & config) override;
  ReferenceFrame reference_frame() const override {return ReferenceFrame::Odom;}
  TrackResult track(
    const ReferencePath & reference, double speed_setpoint_mps, const TrackerState & state) override;

  // The costmap is active and tracking can start; before that track() reports
  // the pose as unavailable. Mission start-up never waits for the transform.
  bool ready() const {return ready_;}
  // The host node, whose parameters are the effective ones. Null before initialize().
  rclcpp_lifecycle::LifecycleNode::SharedPtr node() const {return node_;}
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap() const {return costmap_;}

private:
  void stop();

  TrackerConfig config_{};
  double min_tracking_speed_mps_{};
  double odometry_timeout_s_{};
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  // The loader must outlive the controller it created, and the node can hold objects whose code
  // lives in the plugin's library. The order is not that of the declarations: `stop()` resets
  // the controller, joins the executor, resets the node and resets the loader last. Keep that
  // order when editing it.
  std::unique_ptr<pluginlib::ClassLoader<nav2_core::Controller>> loader_;
  pluginlib::UniquePtr<nav2_core::Controller> controller_;
  EndlessGoalChecker goal_checker_;
  std::thread executor_thread_;
  std::thread activation_thread_;
  std::atomic<bool> stopping_{false};
  std::atomic<bool> ready_{false};
};
}  // namespace uamc

#endif  // UAMC_TRACKING_NAV2__NAV2_CONTROLLER_TRACKER_HPP_
