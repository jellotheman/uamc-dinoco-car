#ifndef UAMC_MISSION__ARBITER_HPP_
#define UAMC_MISSION__ARBITER_HPP_

#include <optional>
#include <string>
#include <vector>

#include "uamc_mission/rule_handler.hpp"

namespace uamc
{
// Orders the hold requests from weakest to strongest:
//   ReleaseWhenStopped (no hold) < FinishWhenStopped < Wait < FaultWhenStopped
//   < ObstacleLost < RequiredEvidenceLost.
// A finish is the weakest hold on purpose: the run only finishes when no other handler is
// asking the car to wait, and any fault beats everything.
int hold_strength(HoldDirective hold);

struct ArbiterResult
{
  // The proposals the result was made from, in stack order (the decision record lists them).
  std::vector<Proposal> proposals;

  // The strongest hold requested; ReleaseWhenStopped when no handler asked for one.
  HoldDirective hold{HoldDirective::ReleaseWhenStopped};
  std::string hold_owner;
  // The lowest speed cap, or `default_speed_mps` (uncapped) when no handler proposed one.
  bool speed_capped{false};
  double speed_mps{0.0};
  std::string cap_owner;
  // The one maneuver that owns the path; empty means the lane does.
  std::string path_owner;
  // The path owner drives backward.
  bool reverse{false};
  // Steering handed to the hold engine: the hold owner's, else the path owner's, else the
  // narrator's, else the lane's.
  double steering_rad{0.0};
  // Whose narrative the tick carries: the hold owner, else the cap owner, else the path owner,
  // else the first proposal. `narrative` is that proposal's narrative (see `apply_settlements`).
  std::string narrator;
  Narrative narrative;
  bool restart_standstill{false};
  // Non-empty when the proposals were refused (two path owners, or a constraint handler
  // claiming the path). The result is then a fault hold with no path owner.
  std::string error;
};

// Applies the handlers' settlements, in stack order: a revised narrative replaces the handler's
// own in its proposal (and the tick's when the handler is the narrator), and a fault replaces
// the tick's narrative. Returns the first fault reason asked for, or null. The one narration
// path for every task.
const char * apply_settlements(const std::vector<Settlement> & settlements, ArbiterResult & result);

// Combines the proposals by a fixed rule:
//   * speed: the minimum cap;
//   * hold: the strongest by `hold_strength`;
//   * path: exactly the one maneuver that asks for it, else the lane. Two maneuvers asking, or a
//     constraint handler asking, is an error: the tick becomes a RequiredEvidenceLost fault.
// Ties go to the earlier proposal (the handler activated first). Pure and deterministic.
ArbiterResult arbitrate(
  std::vector<Proposal> proposals, double default_speed_mps, double lane_steering_rad);
}  // namespace uamc

#endif  // UAMC_MISSION__ARBITER_HPP_
