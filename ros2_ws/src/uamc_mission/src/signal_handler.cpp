#include "uamc_mission/signal_handler.hpp"

#include <algorithm>
#include <cmath>

namespace uamc
{
Proposal SignalHandler::propose(const HandlerInput & input, const RouteEvidence & evidence)
{
  const auto target = decide_stop_target(
    route_camera_line(evidence, input, limits_, evidence_timeout_ns_), line_, input, limits_);
  const auto current = [&](std::int64_t stamp) {
      return stamp > 0 && stamp <= input.now_ns && input.now_ns - stamp <= evidence_timeout_ns_;
    };
  const bool route_valid = input.route && input.route->localised() &&
    std::isfinite(input.along_track_m);
  const bool permitted = route_valid && evidence.signal == SignalAspect::Green &&
    current(evidence.signal_stamp_ns) && evidence.exit == uamc_assessment::Coverage::Clear &&
    current(evidence.exit_stamp_ns);
  // Entry is committed at the stop point (Q-2, review 7.2): when the car holds short of a crosswalk,
  // permission lost while it crosses the crosswalk must not stop it there. Without a crosswalk the
  // stop point is the line.
  if (permitted && input.route && input.route->localised() &&
    input.along_track_m + footprint_front_m_ >= line_.hold_s_m())
  {
    entered_ = true;
  }
  if (entered_ && route_valid && input.along_track_m - footprint_rear_m_ >= exit_clear_s_m_) {
    done_ = true;
  }
  Proposal proposal;
  proposal.handler = id();
  proposal.kind = kind();
  proposal.phase = "approach_signal";
  if (!entered_ && (!route_valid || !target.distance_m ||
    (!permitted && *target.distance_m <= stop_distance_m_)))
  {
    proposal.hold = HoldDirective::Wait;
    proposal.narrative = route_valid ?
      Narrative{"waiting_signal", "Waiting for signal and clear exit"} :
      Narrative{"waiting_route", "Waiting for route position"};
  } else {
    proposal.speed_cap_mps = cruise_mps_;
    proposal.narrative = {"approach_signal", "Approaching the signal"};
  }
  return proposal;
}
Proposal RouteFinishHandler::propose(const HandlerInput & input, const RouteEvidence &)
{
  Proposal proposal;
  proposal.handler = id();
  proposal.kind = kind();
  proposal.phase = "route_finish";
  if (!input.route || !input.route->localised() || !std::isfinite(input.along_track_m)) {
    proposal.hold = HoldDirective::Wait;
    proposal.narrative = {"waiting_route", "Waiting for route position"};
  } else if (input.along_track_m >= end_m_ - tolerance_m_) {
    proposal.hold = HoldDirective::FinishWhenStopped;
    proposal.narrative = {"finishing", "Stopping at the route end"};
  } else {
    proposal.speed_cap_mps = cruise_mps_;
    proposal.narrative = {"following_route", "Following the course route"};
  }
  return proposal;
}
}  // namespace uamc
