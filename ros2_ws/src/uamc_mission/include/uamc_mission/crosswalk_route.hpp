#ifndef UAMC_MISSION__CROSSWALK_ROUTE_HPP_
#define UAMC_MISSION__CROSSWALK_ROUTE_HPP_

#include <string>
#include <vector>

#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"
#include "uamc_mission/stop_target.hpp"
#include "uamc_mission/yield_handler.hpp"

namespace uamc
{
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

// Yield to the crossing (REQ-BASIC-02 on a route): the shared yield-to-zone rule (`YieldHandler`)
// on the crosswalk's near edge and its zone.
// How far before the hold point a fresh, whole, clear view of a crossing releases the car (T12, sim,
// provisional): `cw_east_road` is approached out of the junction turn and was last seen whole
// 1.15 m before the hold point. The roundabout has no window.
inline constexpr double kCrosswalkReleaseWindowM = 1.5;

inline constexpr YieldWording kCrosswalkYield{"crosswalk", "approach_crosswalk",
  {"waiting_crosswalk", "Waiting for the crosswalk to clear"},
  {"approach_crosswalk", "Crossing the crosswalk"}};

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

// Stop lines mean stop (REQ-BASIC-01 on a route): the shared yield-to-zone rule (`YieldHandler`)
// with a full stop first, on the line and its zone. A confirmed sign stays a cross-check only.
inline constexpr YieldWording kStopLineYield{"stop_line", "approach_stop_line",
  {"waiting_stop_line", "Stopped at the stop line; waiting for the junction to clear"},
  {"approach_stop_line", "Crossing the stop line"}};
}  // namespace uamc

#endif  // UAMC_MISSION__CROSSWALK_ROUTE_HPP_
