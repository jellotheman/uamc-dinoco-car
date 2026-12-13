#ifndef UAMC_MISSION__BYPASS_HPP_
#define UAMC_MISSION__BYPASS_HPP_

#include <array>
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

// --- The bypass on a route (T12) -----------------------------------------------------------------
// A route task builds the same `BypassReference` from the course route in place of the camera's lane,
// so one owner makes the maneuver for both. These are the route-side inputs and the keep-out rule.

// The lane alignment of the route's centre line, in the rear-axle frame, for a car at signed lateral
// offset `lateral_m` from the route (left positive) with heading `heading_error_rad` (car minus route
// heading) on a straight stretch of it. None for a heading the bypass cannot build from.
std::optional<LaneAlignment> route_alignment(double lateral_m, double heading_error_rad);

// A convex polygon in the course frame, metres.
using KeepOutPolygon = std::vector<std::array<double, 2>>;

// The car's rear axle in the course frame.
struct CoursePose
{
  double x;
  double y;
  double yaw;
};

// Whether the car footprint, driving the bypass `path` (samples in the frame of the departure pose
// `car`), overlaps any keep-out polygon: the bus lane, a crosswalk, a junction. A bypass that would
// enter one is never driven; the handler holds instead.
bool bypass_enters(
  const std::vector<uamc_assessment::PathSample> & path, const uamc_assessment::Footprint & footprint,
  const CoursePose & car, const std::vector<KeepOutPolygon> & keep_out);
}  // namespace uamc

#endif  // UAMC_MISSION__BYPASS_HPP_
