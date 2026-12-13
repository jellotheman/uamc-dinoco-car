#ifndef UAMC_MISSION__ROUTE_BINDING_HPP_
#define UAMC_MISSION__ROUTE_BINDING_HPP_

#include <optional>
#include <string>
#include <vector>

#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"
#include "uamc_mission/parking_plan.hpp"
#include "uamc_mission/stop_target.hpp"

// Route binding: given the course overlay and the route, name the features the route passes (a
// signal, the roundabout entry, each crosswalk and stop line, the parking bay) and the overlay
// zone each is observed in. The handlers keep only their rule.
namespace uamc
{
struct SignalRoute
{
  ExpectedStop line;
  std::string signal_id;
  std::string movement_id;
  std::string exit_zone_id;
  double exit_clear_s_m;
};

// Bind the first signal on the route to the movement's consecutive edges and
// the junction-exit zone naming its outbound edge. Ambiguous zones are refused.
std::optional<SignalRoute> signal_route(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path,
  const std::vector<uamc_course::EdgeId> & edges);

struct RoundaboutRoute
{
  ExpectedStop line;
  std::string roundabout_id;
  std::string ring_zone_id;
};

// Bind the roundabout whose entry edge the route drives and whose entry has a yield line, to that
// line and the ring zone. Empty when the route has no such entry or the ring has no zone.
std::optional<RoundaboutRoute> roundabout_route(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path,
  const std::vector<uamc_course::EdgeId> & edges);

// One pass of the route over a crosswalk (T12): the crosswalk's near edge on the route, and the
// overlay zone its crossing is observed in.
struct CrosswalkRoute
{
  ExpectedStop line;
  std::string crosswalk_id;
  std::string zone_id;
};

// Every crosswalk the route passes, each pass once, in route order, bound to the zone the overlay
// names on it. Throws std::invalid_argument for a crosswalk on the route that names no zone, or one
// with no polygon to observe: a route task cannot yield to a crossing it cannot observe.
std::vector<CrosswalkRoute> crosswalk_routes(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path);

// One pass of the route over a stop line of kind `stop` (T12 rules): the line on the route, and the
// overlay zone its junction or conflict area is observed in.
struct StopLineRoute
{
  ExpectedStop line;
  std::string line_id;
  std::string zone_id;
};

// Every `stop` line the route passes, each pass once, in route order, bound to the zone the line
// names, as the crosswalks are. Signal and yield lines are not stops: their own rules bind them.
// Throws std::invalid_argument for a stop line on the route that names no zone, or one with no
// polygon to observe: the car cannot check a junction it cannot observe.
std::vector<StopLineRoute> stop_line_routes(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path);

// The assigned bay on the route and the two places the handler acts at (D7, T11).
struct ParkingRoute
{
  std::string bay_id;
  // The bay in the course frame (the handler works in the frame of the evidence's `bay_centre`;
  // only the size is used from here).
  BayFrame bay{};
  // Rear-axle route position by which the bay must have been seen free, or the car holds.
  double inspect_s_m{0.0};
  // Rear-axle route position where the car stops to begin the reverse maneuver.
  double start_s_m{0.0};
};

struct ParkingTuning
{
  double radius_m{0.60};
  double tail_m{0.10};
  // How far past the arcs' ideal start the car is asked to stop: the lead-in makes up the
  // difference, while a car that stops short cannot be planned. The car stops about 0.05 m before
  // its stop target (the hold starts early), so the margin leaves 0.07 m of lead-in.
  double start_margin_m{0.12};
  // Distance from the front bumper to the bay's near edge at which the car must have seen the bay.
  double look_m{0.60};
};

// The assigned bay's place on `path` (its centre projected on the route, which must run along it)
// and the stopping places derived from it. Empty for an unknown bay, an entry the overlay marks
// forward-only (reverse is the default; forward entry is not built), a route that does not run
// along the bay, or a lateral shift two arcs cannot make.
std::optional<ParkingRoute> parking_route(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path,
  const std::string & bay_id, const ParkingFootprint & footprint, const ParkingTuning & tuning);
}  // namespace uamc

#endif  // UAMC_MISSION__ROUTE_BINDING_HPP_
