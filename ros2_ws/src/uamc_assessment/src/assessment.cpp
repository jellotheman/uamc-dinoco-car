#include "uamc_assessment/assessment.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace uamc_assessment
{
namespace
{
constexpr double CONTACT_STEP = 0.01;
constexpr double FOOTPRINT_PADDING = 0.009;
constexpr double FULL_CIRCLE = 6.283185307179586;
constexpr double GEOMETRY_EPSILON = 1e-6;

struct Position
{
  double x;
  double y;
  double cos_yaw;
  double sin_yaw;
};

Position at_travel(double travel, double curvature)
{
  if (std::abs(curvature) < 1e-7) {
    return {travel, 0.0, 1.0, 0.0};
  }
  const double angle = curvature * travel;
  return {
    std::sin(angle) / curvature, (1.0 - std::cos(angle)) / curvature,
    std::cos(angle), std::sin(angle)
  };
}

double separation(double x, double y, const Footprint & footprint)
{
  return std::hypot(
    std::max({0.0, x - footprint.front, -footprint.rear - x}),
    std::max(0.0, std::abs(y) - footprint.half_width));
}

enum class BeamState {Invalid, Clear, Return};

struct Beam
{
  BeamState state{BeamState::Invalid};
  double dx{0.0};
  double dy{0.0};
  double initial_reach{0.0};
  double needed{0.0};
  bool in_path{false};
};

bool valid_scan(const Scan & scan)
{
  if (scan.ranges.size() < 3 || scan.ranges.size() > 10000) {
    return false;
  }
  const double span = scan.angle_increment * (scan.ranges.size() - 1);
  return
    std::isfinite(scan.angle_min) && std::isfinite(scan.angle_increment) &&
    scan.angle_increment > 0.0 && scan.angle_increment <= 0.01 &&
    span <= FULL_CIRCLE + GEOMETRY_EPSILON &&
    span + scan.angle_increment + GEOMETRY_EPSILON >= FULL_CIRCLE &&
    std::isfinite(scan.range_min) && std::isfinite(scan.range_max) &&
    scan.range_min >= 0.0 && scan.range_max > scan.range_min;
}

// Intersect one ray with a slab and narrow the interval along the ray.
bool clip_slab(double origin, double direction, double low, double high, double & near, double & far)
{
  if (std::abs(direction) <= GEOMETRY_EPSILON) {
    return origin >= low && origin <= high;
  }
  const double a = (low - origin) / direction;
  const double b = (high - origin) / direction;
  near = std::max(near, std::min(a, b));
  far = std::min(far, std::max(a, b));
  return near <= far;
}

double ray_reach(
  double origin_x, double origin_y, double direction_x, double direction_y,
  const Footprint & footprint)
{
  double near = 0.0;
  double far = std::numeric_limits<double>::infinity();
  const bool intersects = clip_slab(
    origin_x, direction_x, -footprint.rear, footprint.front, near, far) &&
    clip_slab(origin_y, direction_y, -footprint.half_width, footprint.half_width, near, far);
  return intersects ? far : 0.0;
}

}  // namespace

Result assess(
  const Scan & scan, const ScanTransform & base_from_scan, const Footprint & footprint,
  double curvature, double horizon)
{
  Result result;
  if (!valid_scan(scan)) {
    result.reason = "Practice requires a full azimuth scan with valid range and angular geometry";
    return result;
  }
  const auto & rotation = base_from_scan.rotation;
  if (std::hypot(rotation[0][2], rotation[1][2]) > 0.05 || rotation[2][2] < 0.99) {
    result.reason = "Scan plane is not horizontal";
    return result;
  }

  const double scanner_x = base_from_scan.origin_x;
  const double scanner_y = base_from_scan.origin_y;
  if (!(std::isfinite(scanner_x) && std::isfinite(scanner_y) &&
    separation(scanner_x, scanner_y, footprint) == 0.0))
  {
    result.reason = "Scan origin must lie inside the practice footprint";
    return result;
  }

  const double step_count = std::ceil(horizon / CONTACT_STEP);
  // The inclusive loop must be able to increment past the last step.
  if (!(step_count >= 1.0 && step_count < std::numeric_limits<unsigned>::max())) {
    result.reason = "Assessment horizon yields an invalid sample count";
    return result;
  }
  const auto steps = static_cast<unsigned>(step_count);

  // Bound motion of any corner between neighboring path samples. The padding
  // expands the coverage and detects contact conservatively along the curve.
  const double corner_radius = std::hypot(
    std::max(footprint.front, footprint.rear), footprint.half_width);
  const double padding = std::max(
    FOOTPRINT_PADDING, CONTACT_STEP / 2.0 * (1.0 + std::abs(curvature) * corner_radius));
  const Footprint padded{
    footprint.front + padding, footprint.rear + padding, footprint.half_width + padding};

  std::vector<Beam> beams(scan.ranges.size());
  for (std::size_t n = 0; n < beams.size(); ++n) {
    const double range = scan.ranges[n];
    auto & beam = beams[n];
    const double bearing = scan.angle_min + n * scan.angle_increment;
    const double cos_bearing = std::cos(bearing);
    const double sin_bearing = std::sin(bearing);
    // Match the tf2 row dot products for a ray with scan-frame z = 0.
    beam.dx = rotation[0][0] * cos_bearing + rotation[0][1] * sin_bearing + rotation[0][2] * 0.0;
    beam.dy = rotation[1][0] * cos_bearing + rotation[1][1] * sin_bearing + rotation[1][2] * 0.0;
    beam.initial_reach = ray_reach(scanner_x, scanner_y, beam.dx, beam.dy, padded);
    if (std::isinf(range) && range > 0.0) {
      beam.state = BeamState::Clear;
    } else if (std::isfinite(range) && range >= scan.range_min && range <= scan.range_max) {
      beam.state = BeamState::Return;
    }
  }

  double contact = std::numeric_limits<double>::infinity();
  double clearance = contact;

  for (unsigned step = 0; step <= steps; ++step) {
    const double travel = horizon * step / steps;
    const auto pose = at_travel(travel, curvature);
    const double relative_x = scanner_x - pose.x;
    const double relative_y = scanner_y - pose.y;
    const double origin_x = relative_x * pose.cos_yaw + relative_y * pose.sin_yaw;
    const double origin_y = -relative_x * pose.sin_yaw + relative_y * pose.cos_yaw;

    // For every sampled pose interrogate the entire rectangle, including the
    // side swept by the rear corner during steering. The initial envelope
    // is the baseline for newly traversed space, and is also checked for hits.
    for (std::size_t n = 0; n < beams.size(); ++n) {
      auto & beam = beams[n];
      const double dx = beam.dx * pose.cos_yaw + beam.dy * pose.sin_yaw;
      const double dy = -beam.dx * pose.sin_yaw + beam.dy * pose.cos_yaw;
      beam.needed = std::max(beam.needed, ray_reach(origin_x, origin_y, dx, dy, padded));

      const double range = scan.ranges[n];
      if (beam.state == BeamState::Return && !beam.in_path &&
        separation(origin_x + range * dx, origin_y + range * dy, padded) == 0.0)
      {
        beam.in_path = true;
        contact = std::min(contact, travel);
        const double x = scanner_x + range * beam.dx;
        const double y = scanner_y + range * beam.dy;
        clearance = std::min(clearance, separation(x, y, footprint));
      }
    }
  }

  for (std::size_t index = 0; index < beams.size(); ++index) {
    const auto & beam = beams[index];
    if (beam.needed <= beam.initial_reach + GEOMETRY_EPSILON) {
      continue;
    }
    if (beam.needed > scan.range_max || beam.initial_reach < scan.range_min) {
      result.reason = "Swept footprint extends outside scan ranges";
      return result;
    }
    if (beam.state == BeamState::Invalid) {
      result.reason = "Invalid beam inside swept footprint";
      return result;
    }
    if (beam.state == BeamState::Return && !beam.in_path &&
      scan.ranges[index] + GEOMETRY_EPSILON < beam.needed)
    {
      result.reason = "Occluded swept footprint";
      return result;
    }
  }

  result.coverage = std::isfinite(contact) ? Coverage::Occupied : Coverage::Clear;
  result.horizon_m = horizon;
  result.contact_travel_m = contact;
  result.nearest_separation_m = clearance;
  result.reason = result.coverage == Coverage::Occupied ?
    "LiDAR return in swept footprint" : "Clear to assessed horizon";
  return result;
}
}  // namespace uamc_assessment
