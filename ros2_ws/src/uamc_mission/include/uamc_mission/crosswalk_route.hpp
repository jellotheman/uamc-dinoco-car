#ifndef UAMC_MISSION__CROSSWALK_ROUTE_HPP_
#define UAMC_MISSION__CROSSWALK_ROUTE_HPP_

#include <string>
#include <vector>

#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"
#include "uamc_mission/route_binding.hpp"
#include "uamc_mission/yield_handler.hpp"

namespace uamc
{
// Yield to the crossing (REQ-BASIC-02 on a route): the shared yield-to-zone rule (`YieldHandler`)
// on the crosswalk's near edge and its zone.
// How far before the hold point a fresh, whole, clear view of a crossing releases the car (T12, sim,
// provisional): `cw_east_road` is approached out of the junction turn and was last seen whole
// 1.15 m before the hold point. The roundabout has no window.
inline constexpr double kCrosswalkReleaseWindowM = 1.5;

inline constexpr YieldWording kCrosswalkYield{"crosswalk", "approach_crosswalk",
  {"waiting_crosswalk", "Waiting for the crosswalk to clear"},
  {"approach_crosswalk", "Crossing the crosswalk"}};

// Stop lines mean stop (REQ-BASIC-01 on a route): the shared yield-to-zone rule (`YieldHandler`)
// with a full stop first, on the line and its zone. A confirmed sign stays a cross-check only.
inline constexpr YieldWording kStopLineYield{"stop_line", "approach_stop_line",
  {"waiting_stop_line", "Stopped at the stop line; waiting for the junction to clear"},
  {"approach_stop_line", "Crossing the stop line"}};
}  // namespace uamc

#endif  // UAMC_MISSION__CROSSWALK_ROUTE_HPP_
