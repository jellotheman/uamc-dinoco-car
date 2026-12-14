#include "course_matcher_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <vector>

#include "uamc_assessment/angle.hpp"
#include "uamc_course/course_route.hpp"
#include "uamc_task/task_definition.hpp"

namespace uamc_localization
{

using uamc_interfaces::msg::LandmarkEvent;
using uamc_interfaces::msg::RouteProgress;

namespace
{
std::uint8_t status_code(Status status)
{
  switch (status) {
    case Status::Uninitialised: return RouteProgress::UNINITIALISED;
    case Status::Acquiring: return RouteProgress::ACQUIRING;
    case Status::Localised: return RouteProgress::LOCALISED;
    case Status::DeadReckoning: return RouteProgress::DEAD_RECKONING;
    case Status::Lost: return RouteProgress::LOST;
  }
  return RouteProgress::UNINITIALISED;
}
}  // namespace

CourseMatcher::CourseMatcher(const rclcpp::NodeOptions & options)
: Node("course_matcher", options)
{
  const auto text = [this](const char * name, const std::string & fallback = "") {
      return declare_parameter<std::string>(name, fallback);
    };
  auto setup = uamc_course::declare_route_setup(*this);
  if (!setup) {
    throw std::runtime_error("course matcher: graph_file and overlay_file are required");
  }
  const std::string task = text("task");
  const std::string declared = text("start_id");
  route_id_ = text("route_id", "route");
  publish_tf_ = declare_parameter("publish_tf", true);
  start_on_arm_ = declare_parameter("start_on_arm", true);
  const std::string odometry_topic = text("odometry_topic", "/odometry/filtered");

  LocalizerConfig config;
  config.start_sigma_m = declare_parameter("start_sigma_m", config.start_sigma_m);
  config.odom_scale_sigma = declare_parameter("odom_scale_sigma", config.odom_scale_sigma);
  config.gate_sigmas = declare_parameter("gate_sigmas", config.gate_sigmas);
  config.min_gate_m = declare_parameter("min_gate_m", config.min_gate_m);
  config.max_gate_m = declare_parameter("max_gate_m", config.max_gate_m);
  config.default_ahead_sigma_m = declare_parameter("default_ahead_sigma_m", config.default_ahead_sigma_m);
  config.beside_lane_sigma_m = declare_parameter("beside_lane_sigma_m", config.beside_lane_sigma_m);
  config.max_sighting_turn_rad = declare_parameter("max_sighting_turn_rad", config.max_sighting_turn_rad);
  config.lateral_valid_travel_m = declare_parameter("lateral_valid_travel_m", config.lateral_valid_travel_m);
  config.dead_reckoning_after_m = declare_parameter("dead_reckoning_after_m", config.dead_reckoning_after_m);
  config.correction_blend_m = declare_parameter("correction_blend_m", config.correction_blend_m);
  config.lost_after_rejections = static_cast<int>(
    declare_parameter<int64_t>("lost_after_rejections", config.lost_after_rejections));

  // D12: the start is declared by the task. An explicit `start_id` (a simulation check placing the
  // car elsewhere, or a launch that knows better) wins over the task definition's.
  start_id_ = declared;
  if (start_id_.empty() && !task.empty()) {
    if (const auto * definition = uamc::task::find_task_named(task)) {
      start_id_ = definition->start_id;
    } else {
      throw std::runtime_error("course matcher: unknown task '" + task + "'");
    }
  }
  if (setup->start_id.empty()) {
    setup->start_id = start_id_;
  }
  if (setup->start_id.empty()) {
    throw std::runtime_error("course matcher: no route start (set the task's start or route_start_id)");
  }
  const std::string planned_from = setup->start_id;
  auto route = uamc_course::build_course_route(*setup);
  course_ = route.course;
  course_revision_ = course_->revision();
  const auto path = route.path;
  localizer_ = std::make_unique<RouteLocalizer>(course_, path, config);
  // S-23: a stretch with no landmark longer than the dead-reckoning limit would fault every run.
  const auto gap = longest_landmark_gap(localizer_->landmarks(), path->length());
  if (gap.length_m() > config.dead_reckoning_after_m) {
    char text[200];
    std::snprintf(text, sizeof(text),
      "course matcher: route s %.2f to %.2f m (%.2f m) has no landmark; dead_reckoning_after_m is %.1f m",
      gap.from_s_m, gap.to_s_m, gap.length_m(), config.dead_reckoning_after_m);
    throw std::runtime_error(text);
  }
  start_problem_ = start_on_arm_ ? "waiting for the run to be armed" : "waiting for odometry";

  progress_pub_ = create_publisher<RouteProgress>("/localization/route_progress", 10);
  if (publish_tf_) {
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  }
  odometry_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    odometry_topic, rclcpp::SensorDataQoS(),
    [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_odometry(*m);});
  landmark_sub_ = create_subscription<LandmarkEvent>(
    "/perception/landmarks", 20, [this](LandmarkEvent::ConstSharedPtr m) {on_landmark(*m);});
  if (start_on_arm_) {
    authority_sub_ = create_subscription<uamc_interfaces::msg::AuthorityStatusV2>(
      "/authority/status", 10,
      [this](uamc_interfaces::msg::AuthorityStatusV2::ConstSharedPtr m) {on_authority(*m);});
  }
  RCLCPP_INFO(
    get_logger(), "Course matcher: course %s r%s, route %.2f m from '%s', declared start '%s', %s",
    course_->course_id().c_str(), course_revision_.c_str(), path->length(), planned_from.c_str(),
    start_id_.c_str(), start_on_arm_ ? "run starts at Arm" : "run starts at the first odometry");
}

void CourseMatcher::begin_run()
{
  run_started_ = true;
  first_odom_stamp_ns_ = last_odom_stamp_ns_ = 0;
  camera_landmark_stamps_.clear();
  if (start_id_.empty()) {
    start_problem_ = "the task declares no start and none was given";
  } else if (const auto * start = course_->find_start(start_id_)) {
    start_problem_ = localizer_->start(*start);
  } else {
    start_problem_ = "unknown start '" + start_id_ + "'";
  }
  if (!start_problem_.empty()) {
    RCLCPP_ERROR(get_logger(), "No usable declared start: %s", start_problem_.c_str());
  } else {
    RCLCPP_INFO(get_logger(), "Run started from declared start '%s'", start_id_.c_str());
  }
}

void CourseMatcher::on_authority(const uamc_interfaces::msg::AuthorityStatusV2 & message)
{
  // A new arm identity is a new run. Status is repeated while armed, so the same one is ignored.
  if (!message.armed) {camera_arm_stamp_ns_ = 0;}
  if (!message.armed || message.identity.arm_id.empty() || message.identity.arm_id == arm_id_) {
    return;
  }
  arm_id_ = message.identity.arm_id;
  camera_arm_stamp_ns_ = message.header.stamp.sec >= 0 ?
    rclcpp::Time(message.header.stamp).nanoseconds() : 0;
  begin_run();
}

RouteProgress CourseMatcher::progress_message(const Progress & progress) const
{
  RouteProgress out;
  out.header.stamp = rclcpp::Time(progress.stamp_ns);
  out.header.frame_id = "map";
  out.course_revision = course_revision_;
  out.route_id = route_id_;
  out.edge_id = progress.edge == 0 ? "" : std::to_string(progress.edge);
  out.s_m = progress.edge_s_m;
  out.s_variance_m2 = progress.s_variance_m2;
  out.route_s_m = progress.route_s_m;
  out.d_valid = progress.d_valid;
  out.d_m = progress.d_m;
  out.psi_valid = progress.psi_valid;
  out.psi_rad = progress.psi_rad;
  out.status = status_code(progress.status);
  if (progress.correction_stamp_ns != 0) {
    out.correction_stamp = rclcpp::Time(progress.correction_stamp_ns);
  }
  out.correction_age_s = progress.correction_age_s;
  out.correction_size_m = progress.correction_size_m;
  out.correction_landmark_id = progress.correction_landmark_id;
  out.snaps_accepted = static_cast<std::uint32_t>(progress.snaps_accepted);
  out.snaps_rejected = static_cast<std::uint32_t>(progress.snaps_rejected);
  out.frozen = progress.frozen;
  out.reason = progress.status == Status::Uninitialised && !start_problem_.empty() ?
    start_problem_ : progress.reason;
  return out;
}

void CourseMatcher::on_odometry(const nav_msgs::msg::Odometry & message)
{
  const auto & q = message.pose.pose.orientation;
  OdomSample sample;
  sample.stamp_ns = rclcpp::Time(message.header.stamp).nanoseconds();
  sample.x = message.pose.pose.position.x;
  sample.y = message.pose.pose.position.y;
  sample.yaw = uamc_assessment::yaw_from_quaternion(q.x, q.y, q.z, q.w);
  if (!std::isfinite(sample.x) || !std::isfinite(sample.y) || !std::isfinite(sample.yaw)) {
    return;
  }
  if (!run_started_ && !start_on_arm_) {
    begin_run();
  }
  if (run_started_ && sample.stamp_ns > last_odom_stamp_ns_ &&
    sample.stamp_ns > camera_arm_stamp_ns_)
  {
    if (!first_odom_stamp_ns_) {first_odom_stamp_ns_ = sample.stamp_ns;}
    last_odom_stamp_ns_ = sample.stamp_ns;
  }
  localizer_->update_odometry(sample);
  Progress progress = localizer_->progress();
  progress.stamp_ns = sample.stamp_ns;
  progress_pub_->publish(progress_message(progress));
  if (const auto transform = localizer_->map_from_odom(); transform && tf_) {
    geometry_msgs::msg::TransformStamped out;
    out.header.stamp = message.header.stamp;
    out.header.frame_id = "map";
    out.child_frame_id = message.header.frame_id.empty() ? "odom" : message.header.frame_id;
    out.transform.translation.x = transform->x;
    out.transform.translation.y = transform->y;
    out.transform.rotation.z = std::sin(transform->yaw / 2.0);
    out.transform.rotation.w = std::cos(transform->yaw / 2.0);
    tf_->sendTransform(out);
  }
}

void CourseMatcher::on_landmark(const LandmarkEvent & message)
{
  if (message.header.stamp.sec < 0) {return;}
  LandmarkObservation observation;
  observation.stamp_ns = rclcpp::Time(message.header.stamp).nanoseconds();
  // Guard the new measured sign/bay path without changing the lane and truth contracts.
  if (message.meta.source == message.meta.SOURCE_CAMERA &&
    (message.kind == LandmarkEvent::KIND_SIGN || message.kind == LandmarkEvent::KIND_BAY))
  {
    const auto stamp = observation.stamp_ns;
    const auto age = now().nanoseconds() - stamp;
    const auto * landmark = course_->find_landmark(message.landmark_id);
    const auto kind = message.kind == LandmarkEvent::KIND_SIGN ? uamc_course::LandmarkKind::Sign :
      uamc_course::LandmarkKind::ParkingBay;
    if (!run_started_ || (start_on_arm_ && (!camera_arm_stamp_ns_ || stamp <= camera_arm_stamp_ns_)) ||
      !first_odom_stamp_ns_ || stamp < first_odom_stamp_ns_ || stamp > last_odom_stamp_ns_ ||
      age < 0 || age > 500'000'000 || !landmark || landmark->kind != kind ||
      message.header.frame_id != "base_link" || message.event != LandmarkEvent::EVENT_OBSERVED ||
      !message.meta.valid || !message.ahead_valid || !std::isfinite(message.ahead_m) ||
      message.ahead_m <= 0.0 || !std::isfinite(message.lateral_m) ||
      !std::isfinite(message.ahead_variance_m2) || message.ahead_variance_m2 <= 0.0)
    {
      return;
    }
    auto & previous = camera_landmark_stamps_[message.landmark_id];
    if (stamp <= previous) {return;}
    previous = stamp;
  }
  observation.landmark_id = message.landmark_id;
  observation.valid = message.meta.valid;
  observation.crossed = message.event == LandmarkEvent::EVENT_CROSSED;
  observation.ahead_valid = message.ahead_valid;
  observation.ahead_m = message.ahead_m;
  observation.lateral_m = message.lateral_m;
  observation.yaw_rad = message.yaw_rad;
  observation.ahead_variance_m2 = message.ahead_variance_m2;
  const SnapRecord record = localizer_->snap(observation);
  switch (record.outcome) {
    case SnapOutcome::Accepted:
      RCLCPP_INFO(get_logger(), "%s", record.detail.c_str());
      break;
    case SnapOutcome::Rejected:
      RCLCPP_WARN(get_logger(), "%s", record.detail.c_str());
      break;
    case SnapOutcome::Ignored:
      RCLCPP_DEBUG(get_logger(), "landmark '%s' ignored: %s", record.landmark_id.c_str(), record.detail.c_str());
      break;
  }
}

}  // namespace uamc_localization
