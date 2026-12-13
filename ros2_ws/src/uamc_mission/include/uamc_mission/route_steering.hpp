#ifndef UAMC_MISSION__ROUTE_STEERING_HPP_
#define UAMC_MISSION__ROUTE_STEERING_HPP_

#include <optional>

#include "uamc_mission/arbiter.hpp"
#include "uamc_mission/task_policy.hpp"

namespace uamc
{
// The steering a route task publishes this tick: the one choice (D-6), made from the hold engine's
// decision and the arbiter's result.
//   * A hold, finish or fault in force: the steering the hold engine froze when it began.
//   * Travel with a maneuver that owns the path and gives a steering (the route bypass): that steering.
//   * Otherwise travel: `lane_steering_rad`, the route tracker's steering (the parking tracker's while
//     the parking maneuver reverses or corrects).
// Empty only in travel with nothing usable: the caller then holds ("Cannot track course").
std::optional<double> route_steering(
  const TaskDecision & decision, const ArbiterResult & arbiter,
  std::optional<double> lane_steering_rad);
}  // namespace uamc

#endif  // UAMC_MISSION__ROUTE_STEERING_HPP_
