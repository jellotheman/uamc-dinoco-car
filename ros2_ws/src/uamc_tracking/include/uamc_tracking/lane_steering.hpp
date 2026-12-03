#ifndef UAMC_TRACKING__LANE_STEERING_HPP_
#define UAMC_TRACKING__LANE_STEERING_HPP_

#include <algorithm>
#include <cmath>
#include <iterator>
#include <optional>

namespace uamc
{
struct TrackingLimits
{
  double wheelbase_m;
  double lookahead_m;
  double max_steering_rad;
};

// Position reads x and y in metres in the current rear-axle frame. The
// reference supports random access and is ordered by forward x. The caller
// checks freshness and supplies limits from the validated profile.
template<typename Reference, typename Position>
std::optional<double> lane_steering(
  const Reference & reference, const TrackingLimits & limits, Position position)
{
  if (reference.empty()) {
    return std::nullopt;
  }
  auto target = std::lower_bound(reference.begin(), reference.end(), limits.lookahead_m,
    [&position](const auto & point, double range) {return position(point).x < range;});
  if (target == reference.end()) {
    --target;
  }
  const auto & point = position(*target);
  double x = point.x;
  double y = point.y;
  if (target != reference.begin() && x > limits.lookahead_m) {
    const auto & previous = position(*std::prev(target));
    const double fraction = (limits.lookahead_m - previous.x) / (x - previous.x);
    y = previous.y + (y - previous.y) * fraction;
    x = limits.lookahead_m;
  }
  if (!std::isfinite(x) || !std::isfinite(y) || x <= 0.0) {
    return std::nullopt;
  }
  return std::clamp(
    std::atan2(2.0 * limits.wheelbase_m * y, x * x + y * y),
    -limits.max_steering_rad, limits.max_steering_rad);
}
}  // namespace uamc

#endif  // UAMC_TRACKING__LANE_STEERING_HPP_
