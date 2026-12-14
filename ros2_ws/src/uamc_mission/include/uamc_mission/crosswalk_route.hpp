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
// on the crosswalk's near edge and its zone. Route crosswalks stop first when the session's
// crosswalk_full_stop rule is on (Q-1, B9).
// The release window (how far before the hold point a fresh, whole, clear view releases the car) is the
// session parameter `crosswalk_release_window_m` (uamc_bringup/config/route_rules.yaml). The roundabout has none.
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
