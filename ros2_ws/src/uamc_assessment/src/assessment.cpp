#include "uamc_assessment/assessment.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>

namespace uamc_assessment
{
namespace
{
constexpr double CONTACT_STEP = 0.01;
constexpr double FOOTPRINT_PADDING = 0.009;
constexpr double FULL_CIRCLE = 6.283185307179586;
constexpr double GEOMETRY_EPSILON = 1e-6;
constexpr double MAX_PATH_PROGRESS = 3.0;
constexpr double MAX_YAW_STEP = 0.10;
constexpr std::size_t MAX_PATH_SAMPLES = 1024;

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

BeamState beam_state(const Scan & scan, double range)
{
  if (std::isinf(range) && range > 0.0) {
    return BeamState::Clear;
  }
  if (std::isfinite(range) && range >= scan.range_min && range <= scan.range_max) {
    return BeamState::Return;
  }
  return BeamState::Invalid;
}

std::array<double, 2> beam_direction(const ScanTransform & transform, double bearing)
{
  const auto & rotation = transform.rotation;
  const double cos_bearing = std::cos(bearing);
  const double sin_bearing = std::sin(bearing);
  // Match the tf2 row dot products for a ray with scan-frame z = 0.
  return {
    rotation[0][0] * cos_bearing + rotation[0][1] * sin_bearing + rotation[0][2] * 0.0,
    rotation[1][0] * cos_bearing + rotation[1][1] * sin_bearing + rotation[1][2] * 0.0};
}

// Intersect one ray with a slab and narrow the interval along the ray.
bool clip_slab(
  double origin, double direction, double low, double high, double & near, double & far,
  double parallel_epsilon)
{
  if (std::abs(direction) <= parallel_epsilon) {
    return origin >= low && origin <= high;
  }
  const double a = (low - origin) / direction;
  const double b = (high - origin) / direction;
  near = std::max(near, std::min(a, b));
  far = std::min(far, std::max(a, b));
  return near <= far;
}

bool ray_interval(
  double origin_x, double origin_y, double direction_x, double direction_y,
  const Footprint & footprint, double & near, double & far, double parallel_epsilon = 0.0)
{
  near = 0.0;
  far = std::numeric_limits<double>::infinity();
  const bool intersects_x = clip_slab(
    origin_x, direction_x, -footprint.rear, footprint.front, near, far, parallel_epsilon);
  return intersects_x && clip_slab(
    origin_y, direction_y, -footprint.half_width, footprint.half_width, near, far,
    parallel_epsilon);
}

double ray_reach(
  double origin_x, double origin_y, double direction_x, double direction_y,
  const Footprint & footprint)
{
  double near;
  double far;
  return ray_interval(
    origin_x, origin_y, direction_x, direction_y, footprint, near, far, GEOMETRY_EPSILON) ?
         far : 0.0;
}

Footprint expanded(const Footprint & footprint, double padding)
{
  return {
    footprint.front + padding, footprint.rear + padding, footprint.half_width + padding};
}

bool valid_footprint(const Footprint & footprint)
{
  return std::isfinite(footprint.front) && footprint.front > 0.0 &&
         std::isfinite(footprint.rear) && footprint.rear > 0.0 &&
         std::isfinite(footprint.half_width) && footprint.half_width > 0.0;
}

bool valid_position(double x, double y, double yaw)
{
  return std::isfinite(x) && std::isfinite(y) && std::isfinite(yaw);
}

Position position(double x, double y, double yaw)
{
  const double wrapped_yaw = std::remainder(yaw, FULL_CIRCLE);
  return {x, y, std::cos(wrapped_yaw), std::sin(wrapped_yaw)};
}

std::array<double, 2> local_vector(double x, double y, const Position & pose)
{
  return {x * pose.cos_yaw + y * pose.sin_yaw, -x * pose.sin_yaw + y * pose.cos_yaw};
}

bool valid_transform(const ScanTransform & transform)
{
  const auto & rotation = transform.rotation;
  if (!(std::isfinite(transform.origin_x) && std::isfinite(transform.origin_y) &&
    std::hypot(rotation[0][2], rotation[1][2]) <= 0.05 && rotation[2][2] >= 0.99))
  {
    return false;
  }
  for (std::size_t i = 0; i < rotation.size(); ++i) {
    for (std::size_t j = i; j < rotation.size(); ++j) {
      double dot = 0.0;
      for (std::size_t k = 0; k < rotation.size(); ++k) {
        dot += rotation[k][i] * rotation[k][j];
      }
      if (!(std::abs(dot - (i == j ? 1.0 : 0.0)) <= GEOMETRY_EPSILON)) {
        return false;
      }
    }
  }
  const auto & x = rotation[0];
  const auto & y = rotation[1];
  const auto & z = rotation[2];
  const double handedness =
    (x[1] * y[2] - x[2] * y[1]) * z[0] +
    (x[2] * y[0] - x[0] * y[2]) * z[1] +
    (x[0] * y[1] - x[1] * y[0]) * z[2];
  return handedness > 0.0;
}

struct ScanRay
{
  BeamState state;
  double range;
  double dx;
  double dy;
  double initial_reach{0.0};
};

class RayCoverage
{
public:
  RayCoverage(const Scan & scan, const ScanTransform & transform)
  : transform_(transform), range_min_(scan.range_min), range_max_(scan.range_max)
  {
    rays_.reserve(scan.ranges.size());
    const double angle_min = std::remainder(scan.angle_min, FULL_CIRCLE);
    const double increment = scan.angle_increment;
    const double seam_gap = FULL_CIRCLE - increment * (scan.ranges.size() - 1);
    half_cell_angle_ = (std::max(increment, seam_gap) + GEOMETRY_EPSILON) / 2.0;
    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
      const double range = scan.ranges[i];
      const auto [dx, dy] = beam_direction(transform, angle_min + i * increment);
      rays_.push_back({beam_state(scan, range), range, dx, dy});
    }
  }

  // The vehicle already occupies this footprint. Erode it by an angular cell's
  // displacement before exempting any unobserved space around the scanner.
  bool set_initial_footprint(const Position & pose, const Footprint & footprint)
  {
    const auto [x, y] = scan_origin_at(pose);
    const auto interior = expanded(footprint, -angular_padding(x, y, footprint));
    if (!valid_footprint(interior) ||
      std::min({interior.front - x, x + interior.rear, interior.half_width - std::abs(y)}) <
      range_min_)
    {
      return false;
    }
    for (auto & ray : rays_) {
      const auto [dx, dy] = local_vector(ray.dx, ray.dy, pose);
      double near;
      double far;
      if (ray_interval(x, y, dx, dy, interior, near, far)) {
        ray.initial_reach = far;
      }
    }
    return true;
  }

  CoverageResult check(const Position & pose, const Footprint & footprint) const
  {
    const auto [x, y] = scan_origin_at(pose);
    const auto angular_envelope = expanded(footprint, angular_padding(x, y, footprint));
    if (!valid_footprint(angular_envelope)) {
      return {Coverage::Unknown, "Requested geometry is out of range"};
    }

    const char * uncertainty = nullptr;
    for (const auto & ray : rays_) {
      const auto [dx, dy] = local_vector(ray.dx, ray.dy, pose);
      double near;
      double far;
      if (!ray_interval(x, y, dx, dy, angular_envelope, near, far)) {
        continue;
      }
      if (ray.state == BeamState::Return &&
        separation(x + ray.range * dx, y + ray.range * dy, footprint) <= GEOMETRY_EPSILON)
      {
        return {Coverage::Occupied, "LiDAR return in requested geometry"};
      }
      if (far <= ray.initial_reach) {
        continue;
      }
      if (far > range_max_ || std::max(near, ray.initial_reach) < range_min_) {
        uncertainty = "Requested geometry extends outside scan ranges";
      } else if (ray.state == BeamState::Invalid) {
        uncertainty = "Invalid beam intersects requested geometry";
      } else if (ray.state == BeamState::Return && ray.range < far) {
        uncertainty = "Observed return occludes requested geometry";
      }
    }
    if (uncertainty) {
      return {Coverage::Unknown, uncertainty};
    }
    return {Coverage::Clear, "Requested geometry is observed clear"};
  }

private:
  std::array<double, 2> scan_origin_at(const Position & pose) const
  {
    return local_vector(transform_.origin_x - pose.x, transform_.origin_y - pose.y, pose);
  }

  double angular_padding(double x, double y, const Footprint & footprint) const
  {
    const double radius = std::hypot(
      std::max(std::abs(x - footprint.front), std::abs(x + footprint.rear)),
      std::abs(y) + footprint.half_width);
    // Every point in an angular cell has a same-range point on its center
    // ray within range * half_cell_angle_. The horizontal projection can
    // shorten the radius by at most the cosine of the scan plane tilt.
    const double projection = transform_.rotation[2][2] - 4.0 * GEOMETRY_EPSILON;
    return radius / projection * half_cell_angle_ + GEOMETRY_EPSILON;
  }

  const ScanTransform & transform_;
  const double range_min_;
  const double range_max_;
  double half_cell_angle_;
  std::vector<ScanRay> rays_;
};

const char * scan_issue(const Scan & scan, const ScanTransform & transform)
{
  if (!valid_scan(scan)) {
    return "Full azimuth scan with valid range and angular geometry required";
  }
  if (!valid_transform(transform)) {
    return "Invalid horizontal scan transform";
  }
  return nullptr;
}

std::vector<double> path_padding(const std::vector<PathSample> & path, const Footprint & footprint)
{
  if (!valid_footprint(footprint) || path.size() < 2 || path.size() > MAX_PATH_SAMPLES ||
    path.front().progress_m != 0.0 || !(path.back().progress_m <= MAX_PATH_PROGRESS))
  {
    return {};
  }
  const double corner_radius = std::hypot(
    std::max(footprint.front, footprint.rear), footprint.half_width);
  if (!std::isfinite(corner_radius) ||
    !valid_position(path.front().x_m, path.front().y_m, path.front().yaw_rad))
  {
    return {};
  }
  std::vector<double> padding(path.size(), FOOTPRINT_PADDING);
  for (std::size_t i = 1; i < path.size(); ++i) {
    const auto & previous = path[i - 1];
    const auto & current = path[i];
    const double progress = current.progress_m - previous.progress_m;
    const double displacement = std::hypot(current.x_m - previous.x_m, current.y_m - previous.y_m);
    if (!valid_position(current.x_m, current.y_m, current.yaw_rad) ||
      !(progress > 0.0 && progress <= CONTACT_STEP + GEOMETRY_EPSILON &&
      displacement <= progress + GEOMETRY_EPSILON))
    {
      return {};
    }
    const double yaw_change = std::abs(std::remainder(
      std::remainder(current.yaw_rad, FULL_CIRCLE) -
      std::remainder(previous.yaw_rad, FULL_CIRCLE), FULL_CIRCLE));
    if (yaw_change > MAX_YAW_STEP)
    {
      return {};
    }
    // Every point of the interpolated footprint is closest in interpolation
    // time to one endpoint. Translation plus corner arc length bounds the
    // displacement to that endpoint over at most half the segment.
    const double endpoint_padding =
      0.5 * (std::max(progress, displacement) + corner_radius * yaw_change);
    padding[i - 1] = std::max(padding[i - 1], endpoint_padding);
    padding[i] = std::max(padding[i], endpoint_padding);
  }
  return padding;
}

}  // namespace

Result assess(
  const Scan & scan, const ScanTransform & base_from_scan, const Footprint & footprint,
  double curvature, double horizon)
{
  return assess(scan, base_from_scan, footprint, curvature, horizon, SweepCoverage::RequireObserved);
}

Result assess(
  const Scan & scan, const ScanTransform & base_from_scan, const Footprint & footprint,
  double curvature, double horizon, SweepCoverage policy)
{
  Result result;
  if (!valid_scan(scan)) {
    result.reason = "Assessment requires a full azimuth scan with valid range and angular geometry";
    return result;
  }
  const auto & rotation = base_from_scan.rotation;
  if (std::hypot(rotation[0][2], rotation[1][2]) > 0.05 || rotation[2][2] < 0.99) {
    result.reason = "Scan plane is not horizontal";
    return result;
  }
  if (!valid_transform(base_from_scan)) {
    result.reason = "Invalid horizontal scan transform";
    return result;
  }
  if (!valid_footprint(footprint) || !std::isfinite(curvature) || !std::isfinite(horizon)) {
    result.reason = "Assessment requires a valid footprint and finite curvature and horizon";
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
    const auto [dx, dy] = beam_direction(base_from_scan, bearing);
    beam.dx = dx;
    beam.dy = dy;
    beam.initial_reach = ray_reach(scanner_x, scanner_y, beam.dx, beam.dy, padded);
    beam.state = beam_state(scan, range);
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

  const bool prioritize_obstacles = policy == SweepCoverage::PrioritizeDetectedObstacles;
  const char * incomplete = nullptr;
  bool observed_new_space = false;
  for (std::size_t index = 0; index < beams.size(); ++index) {
    const auto & beam = beams[index];
    if (beam.needed <= beam.initial_reach + GEOMETRY_EPSILON) {
      continue;
    }
    const double observed_end = beam.state == BeamState::Return ?
      scan.ranges[index] : scan.range_max;
    if (beam.state != BeamState::Invalid &&
      std::min(beam.needed, observed_end) >
      std::max(beam.initial_reach, double{scan.range_min}) + GEOMETRY_EPSILON)
    {
      observed_new_space = true;
    }
    const char * issue = nullptr;
    if (beam.needed > scan.range_max || beam.initial_reach < scan.range_min) {
      issue = "Swept footprint extends outside scan ranges";
    } else if (beam.state == BeamState::Invalid) {
      issue = "Invalid beam inside swept footprint";
    } else if (beam.state == BeamState::Return && !beam.in_path &&
      scan.ranges[index] + GEOMETRY_EPSILON < beam.needed)
    {
      issue = "Occluded swept footprint";
    }
    if (issue) {
      if (!prioritize_obstacles) {
        result.reason = issue;
        return result;
      }
      if (!incomplete) {
        incomplete = issue;
      }
    }
  }
  if (incomplete && !std::isfinite(contact)) {
    result.reason = incomplete;
    if (observed_new_space) {
      result.horizon_m = horizon;
    }
    return result;
  }

  result.coverage = std::isfinite(contact) ? Coverage::Occupied : Coverage::Clear;
  result.horizon_m = horizon;
  result.contact_travel_m = contact;
  result.nearest_separation_m = clearance;
  result.reason = result.coverage == Coverage::Occupied ?
    "LiDAR return in swept footprint" : "Clear to assessed horizon";
  if (incomplete) {
    result.reason += std::string{"; incomplete coverage: "} + incomplete;
  }
  return result;
}
CoverageResult assess_path(
  const Scan & scan, const ScanTransform & frame_from_scan, const Footprint & footprint,
  const std::vector<PathSample> & path)
{
  if (const char * issue = scan_issue(scan, frame_from_scan)) {
    return {Coverage::Unknown, issue};
  }
  const auto padding = path_padding(path, footprint);
  if (padding.empty()) {
    return {Coverage::Unknown, "Invalid sampled path geometry"};
  }

  RayCoverage coverage(scan, frame_from_scan);
  const auto & first = path.front();
  if (!coverage.set_initial_footprint(position(first.x_m, first.y_m, first.yaw_rad), footprint)) {
    return {Coverage::Unknown, "Scan blind range must lie inside the initial footprint"};
  }

  CoverageResult result{Coverage::Clear, "Sampled sweep is observed clear"};
  for (std::size_t i = 0; i < path.size(); ++i) {
    const auto & sample = path[i];
    auto measured = coverage.check(
      position(sample.x_m, sample.y_m, sample.yaw_rad), expanded(footprint, padding[i]));
    if (measured.coverage == Coverage::Occupied) {
      return measured;
    }
    if (measured.coverage == Coverage::Unknown) {
      result = std::move(measured);
    }
  }
  return result;
}

Result assess_reverse(
  const Scan & scan, const ScanTransform & base_from_scan, const Footprint & footprint,
  double curvature, double horizon)
{
  // Backing along an arc is going forward along its mirror image once the world is turned half
  // a turn about the rear axle: scan points go through (x, y) -> (-x, -y), the rear becomes the
  // front, and the curvature changes sign.
  ScanTransform turned = base_from_scan;
  turned.origin_x = -base_from_scan.origin_x;
  turned.origin_y = -base_from_scan.origin_y;
  for (std::size_t row = 0; row < 2; ++row) {
    for (auto & value : turned.rotation[row]) {
      value = -value;
    }
  }
  return assess(scan, turned, Footprint{footprint.rear, footprint.front, footprint.half_width},
    -curvature, horizon);
}

CoverageResult assess_conflict_region(
  const Scan & scan, const ScanTransform & frame_from_scan, const ConflictRegion & region)
{
  if (const char * issue = scan_issue(scan, frame_from_scan)) {
    return {Coverage::Unknown, issue};
  }
  const Footprint extent{region.half_length_m, region.half_length_m, region.half_width_m};
  if (!valid_footprint(extent) ||
    !valid_position(region.center_x_m, region.center_y_m, region.yaw_rad))
  {
    return {Coverage::Unknown, "Invalid conflict region geometry"};
  }
  return RayCoverage(scan, frame_from_scan).check(
    position(region.center_x_m, region.center_y_m, region.yaw_rad), extent);
}

}  // namespace uamc_assessment
