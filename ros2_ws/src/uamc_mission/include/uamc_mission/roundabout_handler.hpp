#ifndef UAMC_MISSION__ROUNDABOUT_HANDLER_HPP_
#define UAMC_MISSION__ROUNDABOUT_HANDLER_HPP_

#include <optional>
#include <string>
#include <vector>

#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"
#include "uamc_mission/route_binding.hpp"
#include "uamc_mission/route_evidence.hpp"
#include "uamc_mission/stop_target.hpp"
#include "uamc_mission/yield_handler.hpp"

namespace uamc
{
// Yield to the ring (D9): the shared yield-to-zone rule (`YieldHandler`) on the entry's yield line
// and the ring zone. The ring arc and the exit are the route's own.
inline constexpr YieldWording kRoundaboutYield{"roundabout", "approach_roundabout",
  {"waiting_ring", "Yielding to the ring"}, {"approach_roundabout", "Entering the roundabout"}};
}  // namespace uamc

#endif  // UAMC_MISSION__ROUNDABOUT_HANDLER_HPP_
