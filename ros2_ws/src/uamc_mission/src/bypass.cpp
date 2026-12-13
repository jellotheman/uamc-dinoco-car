#include "uamc_mission/bypass.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <iterator>
#include <utility>

namespace uamc
{
namespace
{
constexpr double MAX_DEPARTURE_LATERAL_ERROR_M = 0.035;
constexpr double MAX_DEPARTURE_HEADING_ERROR_RAD = 0.10;
constexpr double SAMPLE_LONGITUDINAL_STEP_M = 0.008;
constexpr double MAX_ARC_STEP_M = 0.01;
constexpr double MAX_ASSESSED_LENGTH_M = 3.0;
constexpr double LOOKAHEAD_EXTENSION_M = 0.65;

struct Point
{
  double y;
  double slope;
};

struct Transition
{
  double length;
  double start_y;
  double delta_y;
  double start_slope;

  Point at(double x) const
  {
    const double t = x / length;
    const double t2 = t * t;
    const double t3 = t2 * t;
    const double remaining = 1.0 - t;
    const double blend = t3 * (10.0 - 15.0 * t + 6.0 * t2);
    const double blend_derivative = 30.0 * t2 * remaining * remaining;
    // Quintic Hermite term carrying the starting heading to zero slope and
    // zero curvature at the join. The nominal aligned path uses blend alone.
    const double tangent = t - t3 * (6.0 - 8.0 * t + 3.0 * t2);
    const double tangent_derivative = remaining * remaining * (1.0 + 2.0 * t - 15.0 * t2);
    return {start_y + delta_y * blend + start_slope * length * tangent,
      delta_y * blend_derivative / length + start_slope * tangent_derivative};
  }

  double curvature_bound() const
  {
    // Supremum of the blend second derivative and a conservative bound on the
    // tangent second derivative. Dividing by (1 + slope^2)^1.5 can only reduce it.
    return std::abs(delta_y) * (10.0 / std::sqrt(3.0)) / (length * length) +
           9.0 * std::abs(start_slope) / length;
  }
};

bool usable_lane(LaneAlignment lane)
{
  return std::isfinite(lane.center_y_m) && std::isfinite(lane.yaw_rad) &&
         std::abs(lane.yaw_rad) < 0.5;
}

BypassTrackingPoint to_base(double x, double y, LaneAlignment lane)
{
  const double c = std::cos(lane.yaw_rad);
  const double s = std::sin(lane.yaw_rad);
  // Lane-frame origin is the perpendicular projection of the axle. The
  // signed y-intercept converts to the normal distance by multiplication by c.
  const double lateral = y + lane.center_y_m * c;
  return {x * c - lateral * s, x * s + lateral * c};
}

// Whether two convex polygons share any area (separating axis test; touching is not overlap).
bool convex_overlap(const std::vector<std::array<double, 2>> & first,
  const std::vector<std::array<double, 2>> & second)
{
  for (const auto * polygon : {&first, &second}) {
    for (std::size_t i = 0; i < polygon->size(); ++i) {
      const auto & a = (*polygon)[i];
      const auto & b = (*polygon)[(i + 1) % polygon->size()];
      const double axis_x = a[1] - b[1];
      const double axis_y = b[0] - a[0];
      double low[2] = {INFINITY, INFINITY};
      double high[2] = {-INFINITY, -INFINITY};
      int which = 0;
      for (const auto * other : {&first, &second}) {
        for (const auto & p : *other) {
          const double value = p[0] * axis_x + p[1] * axis_y;
          low[which] = std::min(low[which], value);
          high[which] = std::max(high[which], value);
        }
        ++which;
      }
      if (high[0] <= low[1] || high[1] <= low[0]) {
        return false;
      }
    }
  }
  return true;
}
}  // namespace

std::optional<LaneAlignment> route_alignment(double lateral_m, double heading_error_rad)
{
  if (!std::isfinite(lateral_m) || !std::isfinite(heading_error_rad)) {
    return std::nullopt;
  }
  const double cosine = std::cos(heading_error_rad);
  if (!(cosine > 0.5)) {
    return std::nullopt;
  }
  // The route's line through the point `lateral_m` to the car's right, seen at the car's x = 0.
  const LaneAlignment lane{-lateral_m / cosine, -heading_error_rad};
  return usable_lane(lane) ? std::optional<LaneAlignment>(lane) : std::nullopt;
}

bool bypass_enters(
  const std::vector<uamc_assessment::PathSample> & path, const uamc_assessment::Footprint & footprint,
  const CoursePose & car, const std::vector<KeepOutPolygon> & keep_out)
{
  const double car_cos = std::cos(car.yaw);
  const double car_sin = std::sin(car.yaw);
  for (const auto & sample : path) {
    const double cosine = std::cos(sample.yaw_rad);
    const double sine = std::sin(sample.yaw_rad);
    std::vector<std::array<double, 2>> corners;
    for (const auto & [along, across] : {std::pair{footprint.front, footprint.half_width},
        std::pair{footprint.front, -footprint.half_width}, std::pair{-footprint.rear, -footprint.half_width},
        std::pair{-footprint.rear, footprint.half_width}})
    {
      const double x = sample.x_m + along * cosine - across * sine;
      const double y = sample.y_m + along * sine + across * cosine;
      corners.push_back({car.x + x * car_cos - y * car_sin, car.y + x * car_sin + y * car_cos});
    }
    for (const auto & zone : keep_out) {
      if (convex_overlap(corners, zone)) {
        return true;
      }
    }
  }
  return false;
}

std::optional<BypassReference> BypassReference::make(
  LaneAlignment lane, double max_curvature, BypassGeometry geometry)
{
  const auto [offset, length, out_end, return_start, side] = geometry;
  if (!usable_lane(lane) || std::abs(lane.center_y_m) > MAX_DEPARTURE_LATERAL_ERROR_M ||
    std::abs(lane.yaw_rad) > MAX_DEPARTURE_HEADING_ERROR_RAD ||
    !std::isfinite(max_curvature) || max_curvature <= 0.0 ||
    !std::isfinite(offset) || offset <= 0.0 ||
    !(0.0 < out_end && out_end < return_start && return_start < length &&
    length < MAX_ASSESSED_LENGTH_M))
  {
    return std::nullopt;
  }

  // Lateral position of the passing line in the lane frame (y is left): mirrored for a right pass.
  const double passing_y = side == BypassSide::Left ? offset : -offset;
  const double initial_y = -lane.center_y_m * std::cos(lane.yaw_rad);
  const Transition outbound{out_end, initial_y, passing_y - initial_y, -std::tan(lane.yaw_rad)};
  const Transition returning{length - return_start, passing_y, -passing_y, 0.0};
  if (std::max(outbound.curvature_bound(), returning.curvature_bound()) > max_curvature) {
    return std::nullopt;
  }
  const auto shape = [&](double x) {
      if (x <= out_end) {
        return outbound.at(x);
      }
      if (x >= return_start) {
        return returning.at(x - return_start);
      }
      return Point{passing_y, 0.0};
    };
  const auto speed = [&](double x) {
      return std::hypot(1.0, shape(x).slope);
    };

  BypassReference reference;
  reference.lane_path_.push_back({0.0, 0.0, initial_y, -lane.yaw_rad});
  reference.departure_path_.push_back({0.0, 0.0, 0.0, 0.0});
  // Include both joins exactly. Integrate true arc length by Simpson quadrature
  // on each small interval entirely within one polynomial segment.
  double progress = 0.0;
  double start = 0.0;
  for (const double end : {out_end, return_start, length}) {
    const auto count = static_cast<std::size_t>(std::ceil((end - start) / SAMPLE_LONGITUDINAL_STEP_M));
    double previous_x = start;
    for (std::size_t i = 1; i <= count; ++i) {
      const double x = i == count ? end : start + (end - start) * i / count;
      const double ds = (x - previous_x) *
        (speed(previous_x) + 4.0 * speed((previous_x + x) / 2.0) + speed(x)) / 6.0;
      if (!(ds > 0.0 && ds <= MAX_ARC_STEP_M)) {
        return std::nullopt;
      }
      progress += ds;
      const auto [y, slope] = shape(x);
      const auto pose = to_base(x, y, lane);
      const double yaw = std::atan(slope);
      reference.lane_path_.push_back({progress, x, y, yaw});
      reference.departure_path_.push_back({progress, pose.x, pose.y, yaw + lane.yaw_rad});
      previous_x = x;
    }
    start = end;
  }
  if (progress > MAX_ASSESSED_LENGTH_M) {
    return std::nullopt;
  }
  return reference;
}

const std::vector<uamc_assessment::PathSample> & BypassReference::path() const
{
  return departure_path_;
}

std::vector<BypassTrackingPoint> BypassReference::tracking_points(
  double progress_m, LaneAlignment lane) const
{
  if (!usable_lane(lane) || !std::isfinite(progress_m) || progress_m < 0.0) {
    return {};
  }
  const auto end = lane_path_.end();
  const auto & last = lane_path_.back();
  const double progress = std::min(progress_m, last.progress_m);
  const auto next = std::lower_bound(
    lane_path_.begin(), end, progress,
    [](const auto & sample, double distance) {return sample.progress_m < distance;});
  double x = next->x_m;
  if (next != lane_path_.begin() && next->progress_m > progress) {
    const auto & previous = *std::prev(next);
    const double fraction = (progress - previous.progress_m) /
      (next->progress_m - previous.progress_m);
    x = previous.x_m + fraction * (next->x_m - previous.x_m);
  }

  std::vector<BypassTrackingPoint> points;
  points.reserve(std::distance(next, end) + 1);
  for (auto sample = next; sample != end; ++sample) {
    points.push_back(to_base(sample->x_m - x, sample->y_m, lane));
  }
  points.push_back(to_base(last.x_m - x + LOOKAHEAD_EXTENSION_M, 0.0, lane));
  return points;
}

std::optional<LaneAlignment> BypassReference::expected_alignment(double progress_m) const
{
  if (!std::isfinite(progress_m) || progress_m < 0.0) {
    return std::nullopt;
  }
  const double progress = std::min(progress_m, lane_path_.back().progress_m);
  const auto next = std::lower_bound(
    lane_path_.begin(), lane_path_.end(), progress,
    [](const auto & sample, double distance) {return sample.progress_m < distance;});
  double y = next->y_m;
  double yaw = next->yaw_rad;
  if (next != lane_path_.begin() && next->progress_m > progress) {
    const auto & previous = *std::prev(next);
    const double fraction = (progress - previous.progress_m) /
      (next->progress_m - previous.progress_m);
    y = previous.y_m + fraction * (next->y_m - previous.y_m);
    yaw = previous.yaw_rad + fraction * (next->yaw_rad - previous.yaw_rad);
  }
  // The lane centerline is the x-axis of the lane frame: a vehicle tracking
  // this path at the given progress, at lane-frame pose (x, y, heading),
  // observes it at this intercept and heading.
  const double cos_yaw = std::cos(yaw);
  if (!std::isfinite(y) || !std::isfinite(yaw) || !(cos_yaw > 0.5)) {
    return std::nullopt;
  }
  return LaneAlignment{-y / cos_yaw, -yaw};
}
}  // namespace uamc
