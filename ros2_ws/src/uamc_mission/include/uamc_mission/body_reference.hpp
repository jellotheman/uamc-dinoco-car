#ifndef UAMC_MISSION__BODY_REFERENCE_HPP_
#define UAMC_MISSION__BODY_REFERENCE_HPP_

#include <cstdint>

#include "uamc_tracking/tracker.hpp"

namespace uamc
{
// State of a vehicle at the origin of its own body frame, for body-frame
// trackers. `now_ns` is the time reference age is judged at.
inline TrackerState body_state(std::int64_t now_ns)
{
  TrackerState state;
  state.stamp_ns = now_ns;
  return state;
}
}  // namespace uamc

#endif  // UAMC_MISSION__BODY_REFERENCE_HPP_
