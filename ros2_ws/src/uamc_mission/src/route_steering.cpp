#include "uamc_mission/route_steering.hpp"

namespace uamc
{
std::optional<double> route_steering(
  const TaskDecision & decision, const ArbiterResult & arbiter,
  std::optional<double> lane_steering_rad)
{
  if (decision.state != TaskState::Travel) {
    // The hold engine sets it for every state but travel (TaskPolicy::step).
    return decision.hold_steering_rad;
  }
  if (!arbiter.path_owner.empty()) {
    for (const auto & proposal : arbiter.proposals) {
      if (proposal.handler == arbiter.path_owner && proposal.owns_path && proposal.steering_rad) {
        return proposal.steering_rad;
      }
    }
  }
  return lane_steering_rad;
}
}  // namespace uamc
