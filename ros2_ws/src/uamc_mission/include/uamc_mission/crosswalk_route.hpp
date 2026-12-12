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
inline constexpr YieldWording kCrosswalkYield{"crosswalk", "approach_crosswalk",
  {"waiting_crosswalk", "Waiting for the crosswalk to clear"},
  {"approach_crosswalk", "Crossing the crosswalk"}};
}  // namespace uamc

#endif  // UAMC_MISSION__CROSSWALK_ROUTE_HPP_
