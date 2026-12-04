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

struct Result
{
  Coverage coverage{Coverage::Unknown};
  double horizon_m{};
  double contact_travel_m{};
  double nearest_separation_m{};
  std::string reason;
};

// The footprint extents and horizon are positive metres. Curvature is in inverse metres.
// Supply finite candidate geometry. An unrepresentable sweep step count yields unknown.
Result assess(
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
// Supply the original scan and frame transform at acquisition.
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
// the original scan and frame transform at acquisition.
CoverageResult assess_conflict_region(
  const Scan & scan, const ScanTransform & frame_from_scan, const ConflictRegion & region);
}  // namespace uamc_assessment

#endif  // UAMC_ASSESSMENT__ASSESSMENT_HPP_
