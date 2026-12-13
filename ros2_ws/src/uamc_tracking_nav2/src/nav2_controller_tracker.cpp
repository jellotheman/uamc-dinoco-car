#include "uamc_tracking_nav2/nav2_controller_tracker.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace uamc
{
namespace
{
constexpr const char * HOST_NAMESPACE = "/tracker";

TrackResult cannot(TrackFailure failure, std::string reason)
{
  return {std::nullopt, CannotTrack{failure, std::move(reason)}};
}

rclcpp::NodeOptions options_for(const std::string & node_name, const std::string & file)
{
  // Explicit arguments only: the process's own command line (mission's
  // parameters, remaps) must not leak into the host's nodes.
  return rclcpp::NodeOptions().use_global_arguments(false).arguments(
    {"--ros-args", "-r", "__node:=" + node_name, "-r", std::string("__ns:=") + HOST_NAMESPACE,
      "--params-file", file});
}

template<typename T>
T setting(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name, T value)
{
  nav2_util::declare_parameter_if_not_declared(node, name, rclcpp::ParameterValue(value));
  return node->get_parameter(name).get_value<T>();
}

constexpr const char * MIRROR_LAYER = "local_costmap_mirror";

// Sets a costmap parameter, declaring it first if the node does not have it yet.
template<typename T>
void put(nav2_costmap_2d::Costmap2DROS & costmap, const std::string & name, const T & value)
{
  if (costmap.has_parameter(name)) {
    costmap.set_parameter(rclcpp::Parameter(name, value));
  } else {
    costmap.declare_parameter(name, rclcpp::ParameterValue(value));
  }
}
}  // namespace

TrackResult steering_from_twist(
  double speed_mps, double yaw_rate_rps, double wheelbase_m, double max_steering_rad)
{
  if (!std::isfinite(speed_mps) || !std::isfinite(yaw_rate_rps) || speed_mps <= 0.0) {
    return cannot(TrackFailure::ControllerError, "controller returned no usable forward command");
  }
  const double raw = std::atan(wheelbase_m * (yaw_rate_rps / speed_mps));
  const double steering = std::clamp(raw, -max_steering_rad, max_steering_rad);
  return {Steering{steering, std::tan(steering) / wheelbase_m, std::abs(raw) >= max_steering_rad},
    std::nullopt};
}

bool EndlessGoalChecker::getTolerances(
  geometry_msgs::msg::Pose & pose, geometry_msgs::msg::Twist & velocity)
{
  pose = geometry_msgs::msg::Pose();
  velocity = geometry_msgs::msg::Twist();
  return true;
}

Nav2ControllerTracker::~Nav2ControllerTracker() {stop();}

void Nav2ControllerTracker::initialize(const TrackerConfig & config)
{
  const double values[] = {config.wheelbase_m, config.max_steering_rad, config.max_reference_age_s};
  for (const double value : values) {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument("Nav2 host limits must be positive and finite");
    }
  }
  if (!std::isfinite(config.lookahead_m) || config.lookahead_m <= 0.0) {
    throw std::invalid_argument("Nav2 host lookahead must be positive and finite");
  }
  if (config.parameters_file.empty()) {
    throw std::invalid_argument("Nav2 host needs a parameters file (TrackerConfig::parameters_file)");
  }
  if (!rclcpp::ok()) {
    throw std::runtime_error("Nav2 host needs an initialized rclcpp context");
  }
  config_ = config;

  node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    config.name, HOST_NAMESPACE,
    options_for(config.name, config.parameters_file).automatically_declare_parameters_from_overrides(true));
  const auto class_name = setting<std::string>(node_, "controller_class", "");
  const auto controller_name = setting<std::string>(node_, "controller_name", "FollowPath");
  min_tracking_speed_mps_ = setting<double>(node_, "min_tracking_speed", 0.05);
  // The limit on the odometry's age is the session's sensor timeout, like the lookahead below.
  odometry_timeout_s_ = config.max_reference_age_s;
  setting<double>(node_, "controller_frequency", 33.3);  // RPP reads it from its parent node
  if (class_name.empty() || min_tracking_speed_mps_ <= 0.0) {
    throw std::invalid_argument(
      "Nav2 host parameters need controller_class and min_tracking_speed > 0");
  }
  // The lookahead comes from the session like pure pursuit's, so a second
  // instance (the bypass) differs by configuration only.
  const auto lookahead_name = controller_name + ".lookahead_dist";
  if (node_->has_parameter(lookahead_name)) {
    node_->set_parameter(rclcpp::Parameter(lookahead_name, config.lookahead_m));
  } else {
    node_->declare_parameter(lookahead_name, config.lookahead_m);
  }

  costmap_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>(
    options_for(config.name + "_costmap", config.parameters_file));
  // No layers, whatever the file says, unless the host is told to mirror a published costmap
  // (B7, route tasks): then one static layer that copies that grid cell by cell, so the
  // controller's collision check sees what the local costmap holds. Unknown cells copy as free
  // (the file's track_unknown_space: false) and only lethal cells as lethal (trinary mapping).
  // (A parameters file cannot carry an empty list.)
  const auto mirror = setting<std::string>(node_, "costmap_mirror_topic", "");
  if (mirror.empty()) {
    costmap_->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{}));
  } else {
    costmap_->set_parameter(
      rclcpp::Parameter("plugins", std::vector<std::string>{MIRROR_LAYER}));
    const std::string layer = MIRROR_LAYER;
    put(*costmap_, layer + ".plugin", std::string("nav2_costmap_2d::StaticLayer"));
    put(*costmap_, layer + ".map_topic", mirror);
    put(*costmap_, layer + ".map_subscribe_transient_local", true);
    put(*costmap_, layer + ".subscribe_to_updates", false);
  }
  if (costmap_->configure().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
    throw std::runtime_error("Tracker costmap failed to configure; see its log");
  }
  // The host node stays unconfigured: the plugin needs a LifecycleNode as its
  // parent for parameters and publishers, and nothing else of the lifecycle.

  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_->get_node_base_interface());
  executor_->add_node(costmap_->get_node_base_interface());
  executor_thread_ = std::thread([executor = executor_]() {executor->spin();});

  loader_ = std::make_unique<pluginlib::ClassLoader<nav2_core::Controller>>(
    "nav2_core", "nav2_core::Controller");
  try {
    controller_ = loader_->createUniqueInstance(class_name);
  } catch (const pluginlib::PluginlibException & error) {
    std::string known;
    for (const auto & name : loader_->getDeclaredClasses()) {
      known += (known.empty() ? "" : ", ") + name;
    }
    throw std::runtime_error(
      "Unknown controller class '" + class_name + "' (known: " + known + "): " + error.what());
  }
  controller_->configure(node_, controller_name, costmap_->getTfBuffer(), costmap_);
  controller_->activate();

  // The costmap activates once odom -> base_link exists. Waiting for it here
  // would hold up the caller (mission) for as long as the odometry is missing.
  activation_thread_ = std::thread([this]() {
      const auto buffer = costmap_->getTfBuffer();
      const auto global = costmap_->getGlobalFrameID();
      const auto base = costmap_->getBaseFrameID();
      while (!stopping_ && !buffer->canTransform(global, base, tf2::TimePointZero)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
      if (!stopping_ &&
      costmap_->activate().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
      {
        ready_ = true;
      }
    });
}

TrackResult Nav2ControllerTracker::track(
  const ReferencePath & reference, double speed_setpoint_mps, const TrackerState & state)
{
  if (reference.direction == Direction::Reverse) {
    return cannot(TrackFailure::Unsupported, "cannot track: reverse unsupported");
  }
  if (reference.poses.empty()) {
    return cannot(TrackFailure::NoReference, "cannot track: no reference");
  }
  // The plugin turns a NaN lookahead point into a curvature of zero, so a
  // non-finite reference would be driven straight.
  if (!std::all_of(reference.poses.begin(), reference.poses.end(), [](const ReferencePose & pose) {
      return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw);
    }))
  {
    return cannot(TrackFailure::NoReference, "cannot track: non-finite reference");
  }
  if (static_cast<double>(state.stamp_ns - reference.stamp_ns) > config_.max_reference_age_s * 1e9) {
    return cannot(TrackFailure::StaleReference, "cannot track: stale reference");
  }
  if (!state.odometry_trusted || !std::isfinite(state.x) || !std::isfinite(state.y) ||
    !std::isfinite(state.yaw) || !std::isfinite(state.speed_mps) ||
    !std::isfinite(state.yaw_rate_rps))
  {
    return cannot(TrackFailure::PoseUnavailable, "odometry not trusted");
  }
  if (!ready_) {
    return cannot(TrackFailure::PoseUnavailable, "tracker costmap not ready");
  }
  // The pose the plugin works from is odom -> base_link in the costmap's
  // buffer, so its age is the odometry's age.
  const auto global = costmap_->getGlobalFrameID();
  try {
    const auto latest = costmap_->getTfBuffer()->lookupTransform(
      global, costmap_->getBaseFrameID(), tf2::TimePointZero);
    const auto stamp_ns = rclcpp::Time(latest.header.stamp).nanoseconds();
    if (static_cast<double>(state.stamp_ns - stamp_ns) > odometry_timeout_s_ * 1e9) {
      return cannot(TrackFailure::PoseUnavailable, "odometry stale");
    }
  } catch (const tf2::TransformException &) {
    return cannot(TrackFailure::PoseUnavailable, "odom to base_link transform unavailable");
  }

  nav_msgs::msg::Path path;
  path.header.frame_id = global;
  path.header.stamp = rclcpp::Time(reference.stamp_ns);
  path.poses.reserve(reference.poses.size());
  for (const auto & pose : reference.poses) {
    geometry_msgs::msg::PoseStamped stamped;
    stamped.header = path.header;
    stamped.pose.position.x = pose.x;
    stamped.pose.position.y = pose.y;
    stamped.pose.orientation.z = std::sin(pose.yaw / 2.0);
    stamped.pose.orientation.w = std::cos(pose.yaw / 2.0);
    path.poses.push_back(stamped);
  }
  // A zero stamp makes the plugin transform the path with the latest odom
  // transform, so the call never waits for a transform at a future time.
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = global;
  pose.pose.position.x = state.x;
  pose.pose.position.y = state.y;
  pose.pose.orientation.z = std::sin(state.yaw / 2.0);
  pose.pose.orientation.w = std::cos(state.yaw / 2.0);
  geometry_msgs::msg::Twist twist;
  twist.linear.x = state.speed_mps;
  twist.angular.z = state.yaw_rate_rps;

  try {
    // A fresh plan every call; the plugin prunes its own copy.
    controller_->setPlan(path);
    // Floored so that the plugin's speed, which cancels out of the curvature,
    // is never zero while mission holds.
    const double desired = std::isfinite(speed_setpoint_mps) ?
      std::max(speed_setpoint_mps, min_tracking_speed_mps_) : min_tracking_speed_mps_;
    controller_->setSpeedLimit(desired, false);
    const auto command = controller_->computeVelocityCommands(pose, twist, &goal_checker_);
    return steering_from_twist(
      command.twist.linear.x, command.twist.angular.z, config_.wheelbase_m,
      config_.max_steering_rad);
  } catch (const nav2_core::ControllerTFError & error) {
    return cannot(TrackFailure::PoseUnavailable, error.what());
  } catch (const std::exception & error) {
    return cannot(TrackFailure::ControllerError, error.what());
  }
}

void Nav2ControllerTracker::stop()
{
  stopping_ = true;
  if (activation_thread_.joinable()) {
    activation_thread_.join();
  }
  if (controller_) {
    controller_->deactivate();
    controller_->cleanup();
    controller_.reset();
  }
  if (costmap_) {
    // A SIGINT has already deactivated and cleaned it up (nav2's rcl pre-shutdown hook).
    using State = lifecycle_msgs::msg::State;
    if (costmap_->get_current_state().id() == State::PRIMARY_STATE_ACTIVE) {
      costmap_->deactivate();
    }
    if (costmap_->get_current_state().id() == State::PRIMARY_STATE_INACTIVE) {
      costmap_->cleanup();
    }
  }
  if (executor_) {
    executor_->cancel();
  }
  if (executor_thread_.joinable()) {
    executor_thread_.join();
  }
  executor_.reset();
  costmap_.reset();
  node_.reset();
  // Last: the node can still hold objects whose code is in the plugin's library.
  loader_.reset();
  ready_ = false;
}
}  // namespace uamc

PLUGINLIB_EXPORT_CLASS(uamc::Nav2ControllerTracker, uamc::Tracker)
