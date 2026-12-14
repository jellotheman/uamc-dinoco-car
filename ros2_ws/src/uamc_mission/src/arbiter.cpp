#include "uamc_mission/arbiter.hpp"

#include <cmath>
#include <utility>

namespace uamc
{
int hold_strength(HoldDirective hold)
{
  switch (hold) {
    case HoldDirective::ReleaseWhenStopped: return 0;
    case HoldDirective::FinishWhenStopped: return 1;
    case HoldDirective::Wait: return 2;
    case HoldDirective::FaultWhenStopped: return 3;
    case HoldDirective::ObstacleLost: return 4;
    case HoldDirective::RequiredEvidenceLost: return 5;
  }
  return 5;
}

const char * apply_settlements(const std::vector<Settlement> & settlements, ArbiterResult & result)
{
  const char * fault = nullptr;
  for (std::size_t i = 0; i < settlements.size() && i < result.proposals.size(); ++i) {
    auto & proposal = result.proposals[i];
    if (settlements[i].fault) {
      fault = fault ? fault : settlements[i].fault;
      proposal.narrative = {"faulting", settlements[i].fault};
      result.narrative = proposal.narrative;
    } else if (settlements[i].narrative) {
      proposal.narrative = *settlements[i].narrative;
      if (proposal.handler == result.narrator) {
        result.narrative = proposal.narrative;
      }
    }
  }
  return fault;
}

ArbiterResult arbitrate(
  std::vector<Proposal> proposals, double default_speed_mps, double lane_steering_rad)
{
  ArbiterResult result;
  result.speed_mps = default_speed_mps;
  result.steering_rad = lane_steering_rad;

  const Proposal * hold_winner = nullptr;
  const Proposal * cap_winner = nullptr;
  const Proposal * narrating_cap = nullptr;
  const Proposal * path_winner = nullptr;
  for (const auto & proposal : proposals) {
    result.restart_standstill = result.restart_standstill || proposal.restart_standstill;
    if (hold_strength(proposal.hold) > hold_strength(result.hold)) {
      result.hold = proposal.hold;
      hold_winner = &proposal;
    }
    if (proposal.speed_cap_mps && std::isfinite(*proposal.speed_cap_mps) &&
      (!cap_winner || *proposal.speed_cap_mps < *cap_winner->speed_cap_mps))
    {
      cap_winner = &proposal;
    }
    if (proposal.narrates && proposal.speed_cap_mps && std::isfinite(*proposal.speed_cap_mps) &&
      (!narrating_cap || *proposal.speed_cap_mps < *narrating_cap->speed_cap_mps))
    {
      narrating_cap = &proposal;
    }
    if (proposal.owns_path) {
      if (proposal.kind != HandlerKind::Maneuver) {
        result.error = "Constraint handler " + proposal.handler + " asked to own the path";
      } else if (path_winner) {
        result.error = "Conflicting path owners: " + path_winner->handler + " and " +
          proposal.handler;
      } else {
        path_winner = &proposal;
      }
    }
  }

  if (!result.error.empty()) {
    // A refused combination is a fault, not a guess at who should steer.
    result.proposals = std::move(proposals);
    result.hold = HoldDirective::RequiredEvidenceLost;
    result.hold_owner = "arbiter";
    result.narrator = "arbiter";
    result.narrative = {"faulting", "Conflicting rule handler path ownership"};
    return result;
  }

  if (cap_winner) {
    result.speed_capped = true;
    result.speed_mps = *cap_winner->speed_cap_mps;
    result.cap_owner = cap_winner->handler;
  }
  if (hold_winner) {
    result.hold_owner = hold_winner->handler;
  }
  if (path_winner) {
    result.path_owner = path_winner->handler;
    result.reverse = path_winner->reverse;
  }

  const Proposal * first_narrating = nullptr;
  for (const auto & proposal : proposals) {
    if (proposal.narrates) {first_narrating = &proposal; break;}
  }
  const Proposal * narrator = hold_winner ? hold_winner : narrating_cap ? narrating_cap :
    path_winner ? path_winner : first_narrating ? first_narrating :
    proposals.empty() ? nullptr : &proposals.front();
  const Proposal * steerer = hold_winner && hold_winner->steering_rad ? hold_winner :
    path_winner && path_winner->steering_rad ? path_winner :
    narrator && narrator->steering_rad ? narrator : nullptr;
  if (steerer) {
    result.steering_rad = *steerer->steering_rad;
  }
  if (narrator) {
    result.narrator = narrator->handler;
    result.narrative = narrator->narrative;
  }
  // `hold_winner` and friends point into `proposals`; move it only after they are used.
  result.proposals = std::move(proposals);
  return result;
}
}  // namespace uamc
