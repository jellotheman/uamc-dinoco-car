#ifndef UAMC_MISSION__BYPASS_HPP_
#define UAMC_MISSION__BYPASS_HPP_

#include <optional>
#include <vector>

#include "uamc_assessment/assessment.hpp"

namespace uamc
{
// Locally observed straight lane, y-intercept and heading in the rear-axle frame.
struct LaneAlignment
{
  double center_y_m;
  double yaw_rad;
};

struct BypassTrackingPoint
{
  double x;
  double y;
};

// Which side of the lane the bypass swerves to. The car passes on the side of oncoming traffic:
// left when traffic keeps right (today's courses), right when it keeps left. The side comes
// from the course snapshot's traffic side, see `course_context.hpp`.
enum class BypassSide {Left, Right};

struct BypassGeometry
{
  double offset_m{0.10};
  double length_m{2.55};
  double shift_out_end_m{0.83};
  double return_start_m{1.52};
  BypassSide side{BypassSide::Left};
};

class BypassReference
{
public:
  // This bypass candidate departs to `geometry.side` (left by default), passes the obstacle, and returns to
  // the same straight lane. Supply the vehicle curvature limit in inverse metres.
  static std::optional<BypassReference> make(
    LaneAlignment lane, double max_curvature, BypassGeometry geometry = {});

  // Full candidate in the frame at departure. Use the scan at that pose when
  // assessing the footprint. The reference length is path().back().progress_m.
  const std::vector<uamc_assessment::PathSample> & path() const;

  // Track the same candidate relative to a fresh lane observation. Use measured
  // arc progress since this reference was selected. The endpoint tangent supplies
  // lookahead as the vehicle nears return. Actual travel ends at the candidate end.
  std::vector<BypassTrackingPoint> tracking_points(double progress_m, LaneAlignment lane) const;

  // Lane alignment a vehicle tracking this reference at the given arc progress
  // observes, from the path pose in the lane frame. At zero progress this
  // reproduces the alignment the reference was built from.
  std::optional<LaneAlignment> expected_alignment(double progress_m) const;

private:
  std::vector<uamc_assessment::PathSample> lane_path_;
  std::vector<uamc_assessment::PathSample> departure_path_;
};
}  // namespace uamc

#endif  // UAMC_MISSION__BYPASS_HPP_
