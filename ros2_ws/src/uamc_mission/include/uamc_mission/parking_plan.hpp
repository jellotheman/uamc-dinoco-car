#ifndef UAMC_MISSION__PARKING_PLAN_HPP_
#define UAMC_MISSION__PARKING_PLAN_HPP_

#include <optional>
#include <vector>

#include "uamc_mission/reference_adapter.hpp"

namespace uamc
{
// Pure geometry of the parking maneuver (D7, T11); no ROS and no clock. All poses are of the
// rear axle (base_link) in one fixed frame (odom, or the course frame in tests).
struct AxlePose
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct ParkingFootprint
{
  double front_m;
  double rear_m;
  double half_width_m;
};

// A bay: its centre pose in the same frame (yaw is the direction the car faces when parked) and
// the inside of its paint.
struct BayFrame
{
  AxlePose centre;
  double length_m;
  double width_m;
};

// Where the rear axle of a car centred in the bay stands.
AxlePose parked_axle(const BayFrame & bay, const ParkingFootprint & footprint);

// A reverse maneuver: a straight lead-in, two arcs (left then right as seen from the car, equal
// when the car starts parallel to the bay) and a straight tail, in the bay's own frame (u along the parked heading, v to the left of it). The car moves
// backward the whole way; the poses carry the car's heading, spaced `spacing_m` along the path.
struct ReversePlan
{
  std::vector<AxlePose> poses;
  double length_m{0.0};
  // The arc's turn angle (rad), the straight lead-in before the arcs and the tail after them (m).
  double arc_angle_rad{0.0};
  double lead_m{0.0};
  double tail_m{0.0};
};

// Plan from `start` (a car standing roughly along the bay, on its road side) into the bay. The
// lateral shift fixes the arc angle, in closed form. The arcs end `min_tail_m` before the parked
// place (a straight run for the tracker to settle on) and the lead-in takes up what is left of
// the distance, so a car that stopped a little far on backs straight first and the arcs always
// run where they clear the neighbours. The plan is refused (empty) when the car stands too short
// for the arcs to fit (no lead-in could make it up), when the shift needs a bigger turn than two
// arcs of `radius_m` give, or when the start heading is more than `max_start_yaw_rad` from the
// bay's.
std::optional<ReversePlan> plan_reverse_two_arc(
  const AxlePose & start, const BayFrame & bay, const ParkingFootprint & footprint,
  double radius_m, double spacing_m, double min_tail_m, double max_start_yaw_rad);

// How far past the parked axle position (along the parked heading) a car must stand to begin
// the maneuver when it starts `lateral_m` to the right of the bay's centre line (positive: toward
// the road), plus `tail_m` of straight run. Used to place the stop before the maneuver. Empty when
// two arcs of the radius cannot make the shift.
std::optional<double> maneuver_start_offset(double lateral_m, double radius_m, double tail_m);

// A short move that brings a car already in the bay closer to the bay's centre line and heading
// (D7's closed-loop correction), in the bay's frame: a smooth path from where the car stands to
// the bay's pose, then `tail_m` straight on. It moves toward the end of the bay with the most
// room: `backward` is true when the car backs (the poses are then driven in reverse). No end of
// the footprint comes within `edge_margin_m` of the bay's end lines on the way, so the length
// is the room less the tail; a path a car of `radius_m` cannot follow is softened (the car ends
// part-way from the pose it started in to the bay's) rather than demanded. Empty when the room is
// too short, or the start is not finite.
struct CorrectionPlan
{
  std::vector<AxlePose> poses;
  bool backward{false};
  double length_m{0.0};
};
std::optional<CorrectionPlan> plan_correction(
  const AxlePose & start, const BayFrame & bay, const ParkingFootprint & footprint,
  double radius_m, double spacing_m, double tail_m, double edge_margin_m);

struct BayPoseCheck
{
  // The smallest distance from any footprint corner to the inside of the bay's paint; negative
  // when a corner is outside it.
  double clearance_m{0.0};
  // Absolute heading difference to the bay's, 0 to pi.
  double heading_error_rad{0.0};
};

BayPoseCheck check_bay_pose(
  const AxlePose & axle, const BayFrame & bay, const ParkingFootprint & footprint);

// The smallest distance between the car's footprint, swept along `poses`, and an axis-aligned in
// the bay's frame box centred `u_m` along the bay and `v_m` across it with the given half-extents
// (a parked car). Negative when they overlap.
double swept_clearance_to_box(
  const std::vector<AxlePose> & poses, const BayFrame & bay, const ParkingFootprint & footprint,
  double u_m, double v_m, double half_length_m, double half_width_m);

// The points of `poses` ahead of the car (those past the one nearest to it), as body-frame points
// of a car that drives them BACKWARD, mirrored in x so an ordinary forward tracker steers it: a
// pure pursuit with mirrored points commands the steering the car needs in reverse (the steering
// angle is the same circle either way). Empty when the car is at the end of the path.
// `nearest` returns the index used so a caller can keep it monotone. For a path the car drives
// FORWARD (`backward` false) the points are the ordinary body-frame ones. `pad_m` appends points
// straight beyond the plan's end along its final heading, for a tracker whose lookahead is longer
// than what is left; `remaining_m` is still the plan's own.
struct MirroredReference
{
  std::vector<BodyPoint> points;
  std::size_t nearest{0};
  double cross_track_m{0.0};
  double remaining_m{0.0};
};
MirroredReference mirror_reverse_reference(
  const std::vector<AxlePose> & poses, const AxlePose & car, std::size_t from_index,
  bool backward = true, double pad_m = 0.0);
}  // namespace uamc

#endif  // UAMC_MISSION__PARKING_PLAN_HPP_
