#include "uamc_mission/yield_handler.hpp"

#include <cmath>

namespace uamc
{
Proposal YieldHandler::propose(const HandlerInput & input, const RouteEvidence & evidence)
{
  const bool route_valid = input.route && input.route->localised() &&
    std::isfinite(input.along_track_m);
  if (route_valid && input.along_track_m + footprint_front_m_ >= line_.route_s_m) {
    entered_ = true;
  }
  const StopTargetLimits limits;
  const auto target = decide_stop_target(std::nullopt, line_, input, limits);
  const auto zone = evidence.zone(zone_id_);
  const bool fresh = zone.stamp_ns > 0 && zone.stamp_ns <= input.now_ns &&
    input.now_ns - zone.stamp_ns <= evidence_timeout_ns_;
  const bool at_hold_point = route_valid && target.distance_m && *target.distance_m <= stop_distance_m_;
  const bool may_release = route_valid && target.distance_m &&
    *target.distance_m <= stop_distance_m_ + release_window_m_;
  if (may_release && fresh && zone.coverage == uamc_assessment::Coverage::Clear) {
    released_ = true;
  } else if (fresh && zone.coverage == uamc_assessment::Coverage::Occupied) {
    released_ = false;
  }
  Proposal proposal;
  proposal.handler = id();
  proposal.kind = kind();
  proposal.phase = wording_.phase;
  if (!entered_ && (!route_valid || !target.distance_m || (at_hold_point && !released_))) {
    proposal.hold = HoldDirective::Wait;
    proposal.narrative = route_valid ? wording_.waiting :
      Narrative{"waiting_route", "Waiting for route position"};
  } else {
    proposal.speed_cap_mps = cruise_mps_;
    proposal.narrative = wording_.going;
  }
  return proposal;
}
}  // namespace uamc
