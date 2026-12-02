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
}  // namespace uamc_assessment

#endif  // UAMC_ASSESSMENT__ASSESSMENT_HPP_
