#include "uamc_mission/route_driver.hpp"

#include <algorithm>
#include <cmath>

#include "uamc_assessment/angle.hpp"

namespace uamc
{
OdomFromCourse odom_from_course_of(const PlanarPose & truth, const PlanarPose & odom)
{
  // T (course <- odom) = truth * odom^-1; the origin of the course in odom is its inverse.
  const double yaw = uamc_assessment::wrap_angle(truth.yaw - odom.yaw);
  const double tx = truth.x - (std::cos(yaw) * odom.x - std::sin(yaw) * odom.y);
  const double ty = truth.y - (std::sin(yaw) * odom.x + std::cos(yaw) * odom.y);
  // Inverse of (tx, ty, yaw).
  return {-(std::cos(yaw) * tx + std::sin(yaw) * ty), -(-std::sin(yaw) * tx + std::cos(yaw) * ty),
    uamc_assessment::wrap_angle(-yaw)};
}

RouteDriver::RouteDriver(
  std::shared_ptr<const uamc_course::ArcLengthPath> path, std::shared_ptr<Tracker> tracker,
  RouteDriverConfig config)
: path_(std::move(path)), tracker_(std::move(tracker)), config_(config),
  adapter_(
    tracker_->reference_frame(), config.max_reference_age_s,
    [this](std::int64_t) -> std::optional<OdomFromBody> {return OdomFromBody{odom_.x, odom_.y, odom_.yaw};})
{
}

RouteDriverCommand RouteDriver::step(
  const PlanarPose & truth, const PlanarPose & odom, double odom_speed_mps,
  double odom_yaw_rate_rps, std::int64_t now_ns)
{
  RouteDriverCommand command;
  odom_ = odom;
  const auto projection = started_ ?
    path_->project(truth.x, truth.y, s_ - 0.5, s_ + 1.0) : path_->project(truth.x, truth.y, 0.0, 3.0);
  started_ = true;
  s_ = projection.s;
  if (s_ >= path_->length() - config_.stop_before_end_m) {
    command.finished = true;
    command.note = "end of the route";
    return command;
  }
  const auto adapted = adapter_.adapt_course(
    *path_, s_, config_.window_m, odom_from_course_of(truth, odom), now_ns, now_ns);
  if (!adapted.path) {
    command.note = adapted.failure ? adapted.failure->reason : "no reference";
    return command;
  }
  TrackerState state;
  state.stamp_ns = now_ns;
  if (tracker_->reference_frame() == ReferenceFrame::Odom) {
    state.x = odom.x;
    state.y = odom.y;
    state.yaw = odom.yaw;
  }
  state.speed_mps = odom_speed_mps;
  state.yaw_rate_rps = odom_yaw_rate_rps;
  const auto result = tracker_->track(*adapted.path, config_.cruise_mps, state);
  if (!result.steering) {
    // A host still starting up (its costmap activates in the background): stand still until it
    // has steered once, then keep the last command's speed off rather than guess.
    command.note = result.failure ? result.failure->reason : "tracker gave no steering";
    return command;
  }
  tracked_once_ = true;
  command.speed_mps = config_.cruise_mps;
  command.steering_rad = result.steering->steering_rad;
  return command;
}
}  // namespace uamc
