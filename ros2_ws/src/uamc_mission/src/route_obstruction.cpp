#include "route_obstruction.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "uamc_assessment/angle.hpp"

namespace uamc
{
namespace
{
using uamc_assessment::Coverage;

// The same tolerances as Basic's departure (`basic_course.cpp`): the checked path is rebuilt when the
// car moved or the route alignment shifted beyond them.
constexpr double DEPARTURE_DRIFT_M = 0.004;
constexpr double REALIGN_LATERAL_M = 0.008;
constexpr double REALIGN_HEADING_RAD = 0.04;
constexpr const char * KEEP_OUT_REFUSAL = "Bypass would enter the bus lane, a crosswalk or a junction";

GridView grid_view(const nav_msgs::msg::OccupancyGrid & grid)
{
  const auto & q = grid.info.origin.orientation;
  return {grid.header.frame_id, stamp_ns(grid.header.stamp), grid.info.resolution,
    grid.info.origin.position.x, grid.info.origin.position.y,
    uamc_assessment::yaw_from_quaternion(q.x, q.y, q.z, q.w), grid.info.width, grid.info.height,
    grid.data};
}
}  // namespace

RouteObstruction::RouteObstruction(
  rclcpp::Node & node, tf2_ros::Buffer & transforms, const uamc_course::ArcLengthPath & path,
  Config config, Steering steering)
: path_(path), config_(std::move(config)), steering_(std::move(steering)), transforms_(transforms),
  settle_(config_.aligned_lateral_m, config_.aligned_heading_rad,
    static_cast<std::int64_t>(config_.aligned_persistence_s * 1e9))
{
  scan_sub_ = node.create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::ConstSharedPtr message) {
      scan_.update(message, message->header.stamp);
    });
  grid_sub_ = node.create_subscription<nav_msgs::msg::OccupancyGrid>(
    config_.costmap_topic, rclcpp::QoS(1).reliable().transient_local(),
    [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr message) {
      grid_.update(message, message->header.stamp);
    });
  if (config_.refuse_cars) {
    objects_sub_ = node.create_subscription<uamc_interfaces::msg::ObjectObservation>(
      config_.objects_topic, 10,
      [this](uamc_interfaces::msg::ObjectObservation::ConstSharedPtr message) {
        objects_.update(message, message->header.stamp);
      });
  }
}

std::optional<std::vector<ObjectSighting>> RouteObstruction::sightings(std::int64_t now_ns) const
{
  if (!objects_.current(now_ns, config_.objects_timeout_s)) {
    return std::nullopt;
  }
  const auto & message = **objects_.value;
  std::vector<ObjectSighting> result;
  if (message.objects.empty()) {
    return result;
  }
  try {
    const auto transform = transforms_.lookupTransform(
      "base_link", message.header.frame_id, rclcpp::Time(message.header.stamp));
    tf2::Transform base_from_frame;
    tf2::fromMsg(transform.transform, base_from_frame);
    for (const auto & object : message.objects) {
      const auto & p = object.pose.pose.position;
      const auto at = base_from_frame * tf2::Vector3(p.x, p.y, p.z);
      const auto v = base_from_frame.getBasis() *
        tf2::Vector3(object.velocity.x, object.velocity.y, object.velocity.z);
      result.push_back({object.object_class == uamc_interfaces::msg::ObjectInstance::CLASS_CAR,
        at.x(), at.y(), object.velocity_valid, std::hypot(v.x(), v.y())});
    }
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
  return result;
}

void RouteObstruction::reset()
{
  still_since_ns_.reset();
  candidate_.reset();
  settle_.reset();
}

uamc_assessment::ScanTransform RouteObstruction::scan_transform(
  const sensor_msgs::msg::LaserScan & scan) const
{
  const auto transform = transforms_.lookupTransform(
    "base_link", scan.header.frame_id, rclcpp::Time(scan.header.stamp));
  tf2::Transform base_from_scan;
  tf2::fromMsg(transform.transform, base_from_scan);
  const auto & origin = base_from_scan.getOrigin();
  const auto & basis = base_from_scan.getBasis();
  return {origin.x(), origin.y(), {{
      {basis[0][0], basis[0][1], basis[0][2]},
      {basis[1][0], basis[1][1], basis[1][2]},
      {basis[2][0], basis[2][1], basis[2][2]}}}};
}

std::optional<double> RouteObstruction::lane_contact(
  std::int64_t now_ns, double curvature, double horizon_m)
{
  if (!std::isfinite(curvature) || !scan_.current(now_ns, config_.sensor_timeout_s) ||
    (*scan_.value)->header.frame_id.empty() || (*scan_.value)->ranges.empty())
  {
    return std::nullopt;
  }
  const auto & scan = **scan_.value;
  uamc_assessment::ScanTransform base_from_scan;
  try {
    base_from_scan = scan_transform(scan);
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
  const uamc_assessment::Scan ranges{scan.angle_min, scan.angle_increment, scan.range_min,
    scan.range_max, scan.ranges};
  const auto swept = uamc_assessment::assess(
    ranges, base_from_scan, config_.footprint, curvature, horizon_m);
  if (swept.coverage == Coverage::Occupied && std::isfinite(swept.contact_travel_m) &&
    swept.contact_travel_m > 0.0)
  {
    return swept.contact_travel_m;
  }
  return std::nullopt;
}

void RouteObstruction::observe(
  std::int64_t now_ns, double route_s_m, const std::optional<MeasuredMotion> & motion,
  const RouteBypassHandler & live, RouteEvidence & evidence)
{
  if (!motion || motion->speed_mps > config_.standstill_speed_mps) {
    still_since_ns_.reset();
  } else if (!still_since_ns_) {
    still_since_ns_ = motion->stamp_ns;
  }
  if (live.phase() == RouteBypassPhase::Watch) {
    candidate_.reset();
    settle_.reset();
  }
  if (!scan_.current(now_ns, config_.sensor_timeout_s) || (*scan_.value)->header.frame_id.empty() ||
    (*scan_.value)->ranges.empty())
  {
    return;
  }
  const auto & scan = **scan_.value;
  double x, y, yaw;
  CoursePose odom{0.0, 0.0, 0.0};
  uamc_assessment::ScanTransform base_from_scan;
  try {
    const auto from_odom = transforms_.lookupTransform("odom", "base_link", tf2::TimePointZero);
    odom = {from_odom.transform.translation.x, from_odom.transform.translation.y,
      uamc_assessment::yaw_from_quaternion(
        from_odom.transform.rotation.x, from_odom.transform.rotation.y,
        from_odom.transform.rotation.z, from_odom.transform.rotation.w)};
    const auto car = transforms_.lookupTransform("map", "base_link", tf2::TimePointZero);
    x = car.transform.translation.x;
    y = car.transform.translation.y;
    const auto & q = car.transform.rotation;
    yaw = uamc_assessment::yaw_from_quaternion(q.x, q.y, q.z, q.w);
    base_from_scan = scan_transform(scan);
  } catch (const tf2::TransformException &) {
    return;
  }
  const uamc_assessment::Scan ranges{scan.angle_min, scan.angle_increment, scan.range_min,
    scan.range_max, scan.ranges};
  // The lane is the straight stretch itself: the chord between its two ends. The reference's own
  // tangent wobbles by about 0.02 rad along a straight road (the smoothing of its polyline), which over
  // a 2.5 m bypass is a 5 cm sideways error.
  const auto begin = path_.at(live.stretch().begin_s_m);
  const auto end = path_.at(live.stretch().end_s_m);
  const double chord = std::atan2(end.y - begin.y, end.x - begin.x);
  const double chord_lateral = -(x - begin.x) * std::sin(chord) + (y - begin.y) * std::cos(chord);
  const double heading_error = uamc_assessment::wrap_angle(yaw - chord);
  evidence.scan_current = true;
  // Where the car stands against the lane: the route before the bypass; the departure's line in the
  // odometry once the bypass has begun (the route's own estimate cannot see an offset).
  double lateral = chord_lateral;
  double heading = heading_error;
  if (candidate_ && live.phase() != RouteBypassPhase::Watch && live.phase() != RouteBypassPhase::Wait) {
    const auto & line = candidate_->lane_in_odom;
    lateral = -(odom.x - line.x) * std::sin(line.yaw) + (odom.y - line.y) * std::cos(line.yaw);
    heading = uamc_assessment::wrap_angle(odom.yaw - line.yaw);
  }
  const auto alignment = route_alignment(lateral, heading);
  evidence.route_aligned = settle_.update(now_ns, lateral, heading);
  const auto straight = uamc_assessment::assess(
    ranges, base_from_scan, config_.footprint, 0.0, config_.horizon_m);
  if (straight.coverage == Coverage::Occupied && std::isfinite(straight.contact_travel_m) &&
    straight.contact_travel_m > 0.0)
  {
    evidence.obstacle_contact_m = straight.contact_travel_m;
  }
  const std::int64_t scan_ns = stamp_ns(scan.header.stamp);
  const bool at_standstill = still_since_ns_ && scan_ns >= *still_since_ns_;

  if (live.phase() == RouteBypassPhase::Bypass || live.phase() == RouteBypassPhase::Verify) {
    if (candidate_ && alignment) {
      const auto & line = candidate_->lane_in_odom;
      const double progress = std::max(
        0.0, (odom.x - line.x) * std::cos(line.yaw) + (odom.y - line.y) * std::sin(line.yaw));
      evidence.bypass_length_m = candidate_->reference.path().back().progress_m;
      evidence.bypass_steering_rad = steering_(
        candidate_->reference.tracking_points(progress, *alignment), now_ns, true);
    }
    return;
  }
  if (!evidence.obstacle_contact_m || *evidence.obstacle_contact_m > config_.departure_contact_m ||
    !at_standstill || !alignment)
  {
    return;
  }
  const auto drifted = [&](const LaneAlignment & checked) {
      return std::abs(alignment->center_y_m - checked.center_y_m) > REALIGN_LATERAL_M ||
             std::abs(alignment->yaw_rad - checked.yaw_rad) > REALIGN_HEADING_RAD;
    };
  if (candidate_ && (route_s_m - candidate_->origin_s_m > DEPARTURE_DRIFT_M || drifted(candidate_->checked))) {
    candidate_.reset();
  }
  if (!candidate_) {
    auto reference = BypassReference::make(*alignment, config_.max_curvature, config_.geometry);
    if (!reference) {
      return;
    }
    // The lane's line through (0, centre) of the car's frame, at the heading the alignment gives it.
    const double line_yaw = odom.yaw + alignment->yaw_rad;
    const CoursePose line{odom.x - alignment->center_y_m * std::sin(odom.yaw),
      odom.y + alignment->center_y_m * std::cos(odom.yaw), line_yaw};
    Candidate candidate{std::move(*reference), *alignment, route_s_m, {x, y, yaw}, line, std::nullopt};
    if (bypass_enters(candidate.reference.path(), config_.footprint, candidate.pose, config_.keep_out)) {
      candidate.refusal = KEEP_OUT_REFUSAL;
    }
    candidate.base_in_odom = odom;
    candidate_ = std::move(candidate);
  }
  evidence.bypass_refusal = candidate_->refusal.value_or(nullptr);
  if (!evidence.bypass_refusal && config_.refuse_cars) {
    evidence.bypass_refusal = bypass_car_refusal(sightings(now_ns), config_.car_reach);
  }
  if (evidence.bypass_refusal) {
    return;
  }
  // The bypass's clearance is the local costmap's (B7, GC): the whole way out and back, swept by the
  // footprint from the departure in odom. No current grid is Unknown, and the car waits.
  const auto grid = grid_.current(now_ns, config_.costmap_timeout_s) ? *grid_.value : nullptr;
  const auto clearance = grid ?
    path_clearance(grid_view(*grid), now_ns, config_.costmap_timeout_s, candidate_->base_in_odom,
    config_.footprint, candidate_->reference.path()) :
    Clearance{Coverage::Unknown, "No current local costmap"};
  evidence.bypass = clearance.coverage;
  evidence.bypass_stamp_ns = grid ? stamp_ns(grid->header.stamp) : 0;
  evidence.bypass_length_m = candidate_->reference.path().back().progress_m;
  evidence.bypass_steering_rad = steering_(
    candidate_->reference.tracking_points(0.0, candidate_->checked), now_ns, false);
}
}  // namespace uamc
