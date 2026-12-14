#include "uamc_mission/parking_handler.hpp"

#include <algorithm>
#include <cmath>

#include "uamc_assessment/angle.hpp"

namespace uamc
{
Proposal ParkingHandler::propose(const HandlerInput & input, const RouteEvidence & evidence)
{
  switch (phase_) {
    case ParkingPhase::Approach: return approach(input, evidence);
    case ParkingPhase::Positioning: return position(input, evidence);
    case ParkingPhase::Reversing:
    case ParkingPhase::Correcting:
    case ParkingPhase::Settling: return reverse(input, evidence);
  }
  return Proposal::faulted(id(), kind(), "Unknown parking phase");
}

Proposal ParkingHandler::approach(const HandlerInput & input, const RouteEvidence & evidence)
{
  Proposal proposal;
  proposal.handler = id();
  proposal.kind = kind();
  proposal.phase = "approach_bay";
  const bool route_valid = input.route && input.route->localised() &&
    std::isfinite(input.along_track_m);
  const bool fresh = evidence.bay_stamp_ns > 0 && evidence.bay_stamp_ns <= input.now_ns &&
    input.now_ns - evidence.bay_stamp_ns <= config_.evidence_timeout_ns;
  if (fresh && evidence.bay == uamc_assessment::Coverage::Clear) {
    verified_ = true;
  }
  // A bay seen occupied is refused whatever was seen before, until the maneuver has begun.
  const bool occupied = fresh && evidence.bay == uamc_assessment::Coverage::Occupied;
  if (!route_valid) {
    proposal.hold = HoldDirective::Wait;
    proposal.narrative = {"waiting_route", "Waiting for route position"};
    return proposal;
  }
  const double along = input.along_track_m;
  if (occupied) {
    // Seen occupied: never enter. The car stops where it is.
    proposal.hold = HoldDirective::Wait;
    proposal.narrative = {"refused_bay", "Bay occupied: not entering"};
    return proposal;
  }
  if (!verified_ && along + config_.stop_ahead_m >= route_.inspect_s_m) {
    proposal.hold = HoldDirective::Wait;
    proposal.narrative = {"refused_bay", "Bay not seen free: not entering"};
    return proposal;
  }
  if (verified_ && along + config_.stop_ahead_m >= route_.start_s_m) {
    phase_ = ParkingPhase::Positioning;
    positioning_started_ns_ = input.now_ns;
    return position(input, evidence);
  }
  proposal.speed_cap_mps = config_.cruise_mps;
  proposal.narrative = {"approach_bay", "Approaching the bay"};
  return proposal;
}

Proposal ParkingHandler::position(const HandlerInput & input, const RouteEvidence & evidence)
{
  Proposal proposal;
  proposal.handler = id();
  proposal.kind = kind();
  proposal.phase = "positioning";
  proposal.hold = HoldDirective::Wait;
  proposal.narrative = {"positioning", "Stopping to begin the parking maneuver"};
  const bool bay_current = evidence.bay_stamp_ns > 0 && evidence.bay_stamp_ns <= input.now_ns &&
    input.now_ns - evidence.bay_stamp_ns <= config_.evidence_timeout_ns;
  const bool occupied = bay_current && evidence.bay == uamc_assessment::Coverage::Occupied;
  const bool stopped = evidence.speed_mps && *evidence.speed_mps <= config_.standstill_speed_mps;
  bool held = input.hold_started_ns &&
    input.now_ns - *input.hold_started_ns >= config_.standstill_dwell_ns;
  if (config_.route_parking_recheck) {
    const auto stamp = evidence.speed_stamp_ns;
    const auto hold = std::max(input.hold_started_ns.value_or(0), positioning_started_ns_);
    if (!input.hold_started_ns || !stopped || stamp < hold || stamp < last_stopped_ns_ ||
      stamp > input.now_ns || input.now_ns - stamp > config_.evidence_timeout_ns)
    {
      stopped_since_ns_ = last_stopped_ns_ = 0;
    } else {
      if (stopped_since_ns_ < hold || stamp - last_stopped_ns_ > config_.evidence_timeout_ns) {
        stopped_since_ns_ = stamp;
      }
      last_stopped_ns_ = stamp;
    }
    const auto dwell_end = stopped_since_ns_ + config_.standstill_dwell_ns;
    held = stopped_since_ns_ > 0 && last_stopped_ns_ >= dwell_end;
    if (held && (!bay_current || evidence.bay != uamc_assessment::Coverage::Clear ||
      evidence.bay_stamp_ns <= hold || evidence.bay_stamp_ns < dwell_end))
    {
      proposal.narrative = {"refused_bay", "Waiting for current rear clearance of the assigned bay"};
      return proposal;
    }
  }
  if (occupied) {
    proposal.narrative = {"refused_bay", "Bay occupied: not entering"};
    return proposal;
  }
  if (!held || !stopped || !evidence.car || !evidence.bay_centre) {
    return proposal;
  }
  // Plan from where the car actually stands, in the bay's frame as of now: from here on the
  // maneuver is bay-relative and nothing re-reads the bay's place.
  bay_ = route_.bay;
  bay_.centre = *evidence.bay_centre;
  const auto plan = plan_reverse_two_arc(*evidence.car, bay_, config_.footprint,
    config_.tuning.radius_m, config_.spacing_m, config_.tuning.tail_m, config_.max_start_yaw_rad);
  if (!plan) {
    return Proposal::faulted(id(), kind(), "Cannot plan the bay maneuver from where the car stopped");
  }
  plan_ = plan->poses;
  index_ = 0;
  phase_ = ParkingPhase::Reversing;
  return reverse(input, evidence);
}

Proposal ParkingHandler::reverse(const HandlerInput & input, const RouteEvidence & evidence)
{
  Proposal proposal;
  proposal.handler = id();
  proposal.kind = kind();
  const bool correcting = phase_ == ParkingPhase::Correcting;
  proposal.phase = phase_ == ParkingPhase::Settling ? "parked" :
    correcting ? "correcting_in_bay" : "reversing_into_bay";
  if (!evidence.car) {
    proposal.hold = HoldDirective::Wait;
    proposal.narrative = {"waiting_pose", "Waiting for the car's pose"};
    return proposal;
  }
  if (phase_ == ParkingPhase::Settling) {return settle(input, evidence);}
  const auto reference = mirror_reverse_reference(plan_, *evidence.car, index_, backward_);
  index_ = reference.nearest;
  if (reference.cross_track_m > config_.max_cross_track_m) {
    return Proposal::faulted(id(), kind(), "Left the planned path into the bay");
  }
  if (reference.remaining_m <= config_.end_margin_m) {
    phase_ = ParkingPhase::Settling;
    proposal.phase = "parked";
    return settle(input, evidence);
  }
  proposal.owns_path = true;
  proposal.reverse = backward_;
  proposal.speed_cap_mps = config_.reverse_mps;
  proposal.narrative = correcting ?
    Narrative{"correcting_in_bay", "Correcting the pose in the bay"} :
    Narrative{"reversing_into_bay", "Reversing into the bay"};
  return proposal;
}

Proposal ParkingHandler::settle(const HandlerInput & input, const RouteEvidence & evidence)
{
  Proposal proposal;
  proposal.handler = id();
  proposal.kind = kind();
  proposal.phase = "parked";
  const auto check = check_bay_pose(*evidence.car, bay_, config_.footprint);
  const bool inside = check.clearance_m >= config_.finish_clearance_m &&
    check.heading_error_rad <= config_.finish_heading_rad;
  const bool aimed = check.clearance_m >= config_.finish_clearance_m + config_.aim_clearance_margin_m &&
    check.heading_error_rad <= config_.finish_heading_rad - config_.aim_heading_margin_rad;
  const auto finish = [&]() {
      proposal.hold = HoldDirective::FinishWhenStopped;
      proposal.narrative = {"parked", "Parked in the bay"};
      return proposal;
    };
  if (aimed || (inside && corrections_ >= config_.max_corrections)) {return finish();}
  // Short of the aim: stop, and from a measured standstill make a short correction in the bay's
  // frame, at most `max_corrections` times, then the pose is judged again.
  proposal.hold = HoldDirective::Wait;
  proposal.narrative = {"settling", "Outside the bay criteria: stopping to correct"};
  const bool held = input.hold_started_ns &&
    input.now_ns - *input.hold_started_ns >= config_.standstill_dwell_ns;
  const bool stopped = evidence.speed_mps && *evidence.speed_mps <= config_.standstill_speed_mps;
  if (!held || !stopped) {return proposal;}
  const auto correction = corrections_ >= config_.max_corrections ? std::nullopt :
    plan_correction(*evidence.car, bay_, config_.footprint, config_.correction_radius_m,
      config_.spacing_m, config_.correction_tail_m, config_.correction_edge_margin_m);
  if (!correction) {
    if (inside) {return finish();}
    return Proposal::faulted(id(), kind(), "Bay pose outside the parking criteria");
  }
  plan_ = correction->poses;
  backward_ = correction->backward;
  index_ = 0;
  ++corrections_;
  phase_ = ParkingPhase::Correcting;
  return reverse(input, evidence);
}

std::optional<MirroredReference> ParkingHandler::reverse_reference(
  const AxlePose & car, double pad_m) const
{
  if (phase_ != ParkingPhase::Reversing && phase_ != ParkingPhase::Correcting) {return std::nullopt;}
  return mirror_reverse_reference(plan_, car, index_, backward_, pad_m);
}
}  // namespace uamc
