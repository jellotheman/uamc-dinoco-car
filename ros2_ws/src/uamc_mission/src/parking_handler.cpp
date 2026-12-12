#include "uamc_mission/parking_handler.hpp"

#include <algorithm>
#include <cmath>

#include "uamc_assessment/angle.hpp"

namespace uamc
{
std::optional<ParkingRoute> parking_route(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path,
  const std::string & bay_id, const ParkingFootprint & footprint, const ParkingTuning & tuning)
{
  const auto & bays = course.overlay().parking_bays;
  const auto found = std::find_if(bays.begin(), bays.end(),
    [&](const auto & candidate) {return candidate.id == bay_id;});
  if (found == bays.end() || found->entry == "forward") {return std::nullopt;}
  const auto projection = path.project(found->x, found->y);
  // The route must run along the bay (the car drives past it and reverses in) and the bay must be
  // on its left (keep-left traffic; the maneuver's first arc turns the car toward it).
  if (std::abs(uamc_assessment::wrap_angle(projection.psi - found->yaw_rad)) > 0.2 ||
    !(projection.d > 0.05))
  {
    return std::nullopt;
  }
  const auto offset = maneuver_start_offset(projection.d, tuning.radius_m, tuning.tail_m);
  if (!offset) {return std::nullopt;}
  ParkingRoute route;
  route.bay_id = bay_id;
  route.bay = {{found->x, found->y, found->yaw_rad}, found->length_m, found->width_m};
  // The route's `s` runs along the bay's parked heading, and the projection is the bay centre's.
  const double parked_u = -(footprint.front_m - footprint.rear_m) / 2.0;
  route.start_s_m = projection.s + parked_u + *offset + tuning.start_margin_m;
  const double near_edge_s = projection.s - found->length_m / 2.0;
  route.inspect_s_m = std::max(0.0, near_edge_s - footprint.front_m - tuning.look_m);
  return route;
}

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
  if (evidence.bay_stamp_ns > 0 && evidence.bay_stamp_ns <= input.now_ns &&
    input.now_ns - evidence.bay_stamp_ns <= config_.evidence_timeout_ns &&
    evidence.bay == uamc_assessment::Coverage::Occupied)
  {
    proposal.narrative = {"refused_bay", "Bay occupied: not entering"};
    return proposal;
  }
  const bool held = input.hold_started_ns &&
    input.now_ns - *input.hold_started_ns >= config_.standstill_dwell_ns;
  const bool stopped = evidence.speed_mps && *evidence.speed_mps <= config_.standstill_speed_mps;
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
