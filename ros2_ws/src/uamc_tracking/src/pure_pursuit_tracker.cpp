#include "uamc_tracking/pure_pursuit_tracker.hpp"

#include <cmath>
#include <stdexcept>

#include "pluginlib/class_list_macros.hpp"

namespace uamc
{
namespace
{
TrackResult cannot(TrackFailure failure, const char * reason)
{
  return {std::nullopt, CannotTrack{failure, reason}};
}
}  // namespace

void PurePursuitTracker::initialize(const TrackerConfig & config)
{
  const double values[] = {
    config.wheelbase_m, config.lookahead_m, config.max_steering_rad, config.max_reference_age_s};
  for (const double value : values) {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument("Pure pursuit limits must be positive and finite");
    }
  }
  limits_ = {config.wheelbase_m, config.lookahead_m, config.max_steering_rad};
  max_reference_age_s_ = config.max_reference_age_s;
}

TrackResult PurePursuitTracker::track(
  const ReferencePath & reference, double, const TrackerState & state)
{
  if (reference.direction == Direction::Reverse) {
    return cannot(TrackFailure::Unsupported, "cannot track: reverse unsupported");
  }
  if (reference.poses.empty()) {
    return cannot(TrackFailure::NoReference, "cannot track: no reference");
  }
  if (static_cast<double>(state.stamp_ns - reference.stamp_ns) > max_reference_age_s_ * 1e9) {
    return cannot(TrackFailure::StaleReference, "cannot track: stale reference");
  }
  const auto steering = lane_steering(
    reference.poses, limits_, [](const ReferencePose & pose) -> const ReferencePose & {return pose;});
  if (!steering) {
    return cannot(TrackFailure::NoReference, "cannot track: no usable lookahead point");
  }
  return {Steering{*steering, std::tan(*steering) / limits_.wheelbase_m,
      std::abs(*steering) >= limits_.max_steering_rad}, std::nullopt};
}
}  // namespace uamc

PLUGINLIB_EXPORT_CLASS(uamc::PurePursuitTracker, uamc::Tracker)
