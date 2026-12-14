#include "uamc_mission/yield_handler.hpp"

#include <cmath>

namespace uamc
{
Proposal YieldHandler::propose(const HandlerInput & input, const RouteEvidence & evidence)
{
  const bool route_valid = input.route && input.route->localised() &&
    std::isfinite(input.along_track_m);
  // Entered once the front passes the stop point (Q-2, review 7.2): a stop line held short of a
  // crosswalk does not stop the car on that crosswalk. Without one the stop point is the line.
  if (route_valid && input.along_track_m + footprint_front_m_ >= line_.hold_s_m()) {
    entered_ = true;
  }
  const auto target = decide_stop_target(
    route_camera_line(evidence, input, limits_, evidence_timeout_ns_), line_, input, limits_);
  const auto zone = evidence.zone(zone_id_);
  const bool fresh = zone.stamp_ns > 0 && zone.stamp_ns <= input.now_ns &&
    input.now_ns - zone.stamp_ns <= evidence_timeout_ns_;
  const bool at_hold_point = route_valid && target.distance_m && *target.distance_m <= stop_distance_m_;
  const bool may_release = route_valid && target.distance_m &&
    *target.distance_m <= stop_distance_m_ + release_window_m_;
  if (release_window_m_ == 0.0) {
    // The roundabout: no release is kept. Each tick the car goes only on a fresh clear ring.
    released_ = may_release && fresh && zone.coverage == uamc_assessment::Coverage::Clear;
  } else {
    // A release made in the window lasts the time the car needs to drive from the start of the
    // window to the line at cruise, plus the evidence timeout; then a fresh clear view is needed.
    const auto expiry_ns = evidence_timeout_ns_ +
      static_cast<std::int64_t>((release_window_m_ + stop_distance_m_) / cruise_mps_ * 1e9);
    if (released_ && input.now_ns - release_stamp_ns_ > expiry_ns) {
      released_ = false;
    }
    if (may_release && fresh && zone.coverage == uamc_assessment::Coverage::Clear) {
      released_ = true;
      release_stamp_ns_ = zone.stamp_ns;
    } else if (fresh && zone.coverage == uamc_assessment::Coverage::Occupied) {
      released_ = false;
    }
  }
  // A stop line: a full stop at the hold point before the yield rule may let the car go.
  bool stopping = false;
  if (full_stop_ && !stopped_ && !entered_ && at_hold_point) {
    if (input.hold_started_ns) {
      stop_hold_ns_ = *input.hold_started_ns;
    } else if (stop_hold_ns_) {
      stopped_ = true;  // the hold engine released the hold after its measured standstill
    }
    // Q-1 (B9): crosswalks use the window release; stop lines need a fresh clear view during the stop.
    const bool clear_for_stop = stop_hold_ns_ && (release_window_m_ > 0.0 ? released_ :
      fresh && zone.coverage == uamc_assessment::Coverage::Clear && zone.stamp_ns >= *stop_hold_ns_);
    stopping = !stopped_ && !clear_for_stop;
  }
  // After the engine releases an ordinary stop line, crossing the unmargined hold point
  // commits the approach even if the zone goes out of view. Hand-off still waits for the line.
  if (route_valid && stop_hold_ns_ && !input.hold_started_ns &&
    line_.rule == uamc_course::StopRule::Stop && line_.hold_short_m == 0.0 &&
    input.along_track_m > line_.hold_s_m() - stop_distance_m_)
  {
    committed_after_stop_ = true;
  }
  Proposal proposal;
  proposal.handler = id();
  proposal.kind = kind();
  proposal.phase = wording_.phase;
  if (!entered_ && !committed_after_stop_ &&
    (!route_valid || !target.distance_m || (at_hold_point && (!released_ || stopping))))
  {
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
