#ifndef UAMC_ASSESSMENT__ASSESSMENT_HPP_
#define UAMC_ASSESSMENT__ASSESSMENT_HPP_

#include <array>
#include <string>
#include <vector>

namespace uamc_assessment
{
struct Scan
{
  float angle_min{};
  float angle_increment{};
  float range_min{};
  float range_max{};
  std::vector<float> ranges;
};

// Scan origin in the assessment frame and a row-major scan-to-base rotation.
struct ScanTransform
{
  double origin_x{};
  double origin_y{};
  std::array<std::array<double, 3>, 3> rotation{{
    {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}};
};

struct Footprint
{
  double front;
  double rear;
  double half_width;
};

enum class Coverage {Unknown, Clear, Occupied};

// Clear reports infinite distances; Unknown reports zero distances and a reason.
// Occupied reports conservative contact travel and nearest separation in metres.
struct Result
{
  Coverage coverage{Coverage::Unknown};
  double horizon_m{};
  double contact_travel_m{};
  double nearest_separation_m{};
  std::string reason;
};

// The footprint extents and horizon are positive metres. Curvature is in inverse metres.
// Valid footprint extents and finite curvature and horizon are required;
// a finite, nearly horizontal, right-handed transform is required like the
// other queries. Invalid geometry yields unknown. An unrepresentable sweep
// step count yields unknown.
// The caller owns scan freshness and acquisition-time transform selection.
// See the package README for scan and transform constraints.
Result assess(
  const Scan & scan, const ScanTransform & base_from_scan, const Footprint & footprint,
  double curvature, double horizon);
enum class SweepCoverage {RequireObserved, PrioritizeDetectedObstacles};

// The commissioning policy reports occupied from measured returns even in an
// incomplete sweep. A nonzero horizon on unknown means the sweep completed
// with some observations in newly traversed space, not that the space is clear.
Result assess(
  const Scan & scan, const ScanTransform & base_from_scan, const Footprint & footprint,
  double curvature, double horizon, SweepCoverage policy);
// The same query for backing up with the wheels at the same steering (`curvature` is the forward
// curvature tan(steering)/wheelbase): the car's rear arc is swept, from the rear of the
// footprint. Used by the stopping assessment when a request asks for negative speed.
Result assess_reverse(
  const Scan & scan, const ScanTransform & base_from_scan, const Footprint & footprint,
  double curvature, double horizon);
struct CoverageResult
{
  Coverage coverage{Coverage::Unknown};
  std::string reason;
};

struct PathSample
{
  double progress_m;
  double x_m;
  double y_m;
  double yaw_rad;
};

// Supply 2 to 1,024 poses in the assessment frame. Progress starts at zero,
// increases by up to 1 cm per segment and bounds each segment's XY distance.
// The path is interpolated linearly in XY and by the shortest yaw change
// (up to 0.10 rad per segment). Total progress is at most 3 m. The first pose
// represents the current footprint and must contain the scanner blind range.
// Supply the original scan and frame transform at acquisition. The caller owns freshness.
// This reports coverage of the candidate, not stopping distance. See the package README
// for scan, transform and sampling constraints.
CoverageResult assess_path(
  const Scan & scan, const ScanTransform & frame_from_scan, const Footprint & footprint,
  const std::vector<PathSample> & path);

struct ConflictRegion
{
  double center_x_m;
  double center_y_m;
  double yaw_rad;
  double half_length_m;
  double half_width_m;
};

// The entire closed rectangle is queried in the assessment frame. Supply
// the original scan and frame transform at acquisition. The caller owns freshness.
// See the package README for scan and transform constraints.
CoverageResult assess_conflict_region(
  const Scan & scan, const ScanTransform & frame_from_scan, const ConflictRegion & region);
}  // namespace uamc_assessment

#endif  // UAMC_ASSESSMENT__ASSESSMENT_HPP_
