#include "uamc_mission/basic_handlers.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "uamc_task/task_definition.hpp"

namespace uamc
{
namespace
{
constexpr double BYPASS_SPEED_MPS = 0.10;
constexpr double RETURN_SPEED_MPS = 0.06;
constexpr double MAX_LANE_RETURN_TRAVEL_M = 0.18;
constexpr double BUMPER_MARGIN_M = 0.10;

bool finite_value(std::optional<double> value)
{
  return value && std::isfinite(*value);
}

bool clear_after_hold(
  CourseCondition condition, std::int64_t stamp, std::optional<std::int64_t> hold_started)
{
  return condition == CourseCondition::Clear && hold_started && stamp >= *hold_started;
}
}  // namespace

Proposal BasicHandler::drive(
  HandlerKind kind, double speed_mps, const char * phase, const char * activity,
  const char * reason) const
{
  Proposal proposal;
  proposal.handler = id();
  proposal.kind = kind;
  proposal.phase = phase;
  proposal.speed_cap_mps = speed_mps;
  proposal.narrative = {activity, reason};
  return proposal;
}

Proposal BasicHandler::wait(
  HandlerKind kind, const char * phase, const char * activity, const char * reason) const
{
  Proposal proposal = drive(kind, 0.0, phase, activity, reason);
  proposal.speed_cap_mps.reset();
  proposal.hold = HoldDirective::Wait;
  return proposal;
}

double BasicHandler::phase_travel(const HandlerInput & input) const
{
  return input.along_track_m - phase_start_m_;
}

bool BasicHandler::missing_feature(std::optional<double> distance, double travel, double limit)
{
  if (finite_value(distance)) {
    observed_feature_ = true;
    return false;
  }
  return observed_feature_ || travel >= limit;
}

void BasicHandler::leave_conflict(const HandlerInput & input, double distance, double length)
{
  const double progress = input.along_track_m;
  run_.prior_conflict_exit_m = progress + distance + length + run_.limits.footprint_rear_m;
  run_.prior_conflict_visibility_m = progress + std::max(0.0, distance - 0.48);
  run_.prior_conflict_denied_flag = false;
  done_ = true;
}

// --- Stop line ---------------------------------------------------------------------------

const char * StopLineHandler::id() const {return uamc::task::handler_kind::StopLine;}

Proposal StopLineHandler::propose(const HandlerInput & input, const BasicEvidence & evidence)
{
  awaiting_release_ = false;
  const auto kind = HandlerKind::Constraint;
  const auto & limits = run_.limits;
  const double travel = phase_travel(input);
  // Where the line is: the one decider (camera line, or the route's expectation of it).
  const auto line_m = target(input, evidence).distance_m;
  // A sign the camera confirmed is only a cross-check on the overlay's rule, with a course.
  if (expected_ && !evidence.confirmed_sign_type.empty() &&
    check_sign(evidence.confirmed_sign_type, expected_->rule) == SignCheck::Mismatch)
  {
    return wait(kind, basic_phase_name(phase_), "sign_mismatch",
      "A confirmed sign disagrees with the course's rule for this stop line");
  }
  switch (phase_) {
    case BasicPhase::ApproachStop:
      if (missing_feature(line_m, travel, limits.stop_search_limit_m)) {
        return fault(kind, "Expected stop line was not observed on its approach");
      }
      if (!line_m || *line_m > limits.stop_marker_target_m) {
        return drive(
          kind, run_.approach_speed(line_m.value_or(1.0), limits.stop_marker_target_m),
          basic_phase_name(phase_), "approach_stop",
          "Seeking the painted stop line and approaching at a bounded speed");
      }
      enter(BasicPhase::StopIntersection, input.along_track_m);
      [[fallthrough]];

    case BasicPhase::StopIntersection: {
        const char * phase = basic_phase_name(BasicPhase::StopIntersection);
        if (!evidence.regional_scan_current) {
          return fault(kind, "Required intersection clearance observation lost");
        }
        if (!finite_value(line_m) || *line_m < limits.footprint_front_m + BUMPER_MARGIN_M) {
          return fault(kind, "Stop line lost or outside the lawful stop position");
        }
        if (!limits.intersection_allowed) {
          return wait(kind, phase, "stop_intersection", "Waiting for intersection right of way");
        }
        if (!clear_after_hold(evidence.intersection, evidence.intersection_stamp_ns,
          input.hold_started_ns))
        {
          return wait(kind, phase, "stop_intersection", "Waiting for fresh intersection clearance");
        }
        awaiting_release_ = true;
        return drive(kind, limits.cruise_speed_mps, phase, "stop_intersection",
          "Holding for measured stop-line standstill");
      }
    default:
      break;
  }
  return fault(kind, "Invalid Basic course phase");
}

Settlement StopLineHandler::settle(
  const HandlerInput & input, const BasicEvidence & evidence, const TaskDecision & outcome)
{
  if (!std::exchange(awaiting_release_, false) || outcome.state != TaskState::Travel) {
    return {};
  }
  leave_conflict(input, *target(input, evidence).distance_m, run_.limits.intersection_length_m);
  return {Narrative{"enter_intersection", "Stop dwell, right of way and clearance confirmed"}, nullptr};
}

// --- Crosswalk ---------------------------------------------------------------------------

const char * CrosswalkHandler::id() const {return uamc::task::handler_kind::Crosswalk;}

Proposal CrosswalkHandler::propose(const HandlerInput & input, const BasicEvidence & evidence)
{
  awaiting_release_ = false;
  const auto kind = HandlerKind::Constraint;
  const auto & limits = run_.limits;
  const double travel = phase_travel(input);
  const double progress = input.along_track_m;
  switch (phase_) {
    case BasicPhase::ApproachCrosswalk:
      if (run_.prior_conflict_denied(evidence.stop_line_m, evidence.intersection, progress)) {
        return wait(kind, basic_phase_name(phase_), "enter_intersection",
          "Intersection clearance lost before entry");
      }
      if (missing_feature(evidence.crosswalk_m, travel, limits.crosswalk_search_limit_m)) {
        return fault(kind, "Expected crosswalk was not observed on its approach");
      }
      if (!evidence.crosswalk_m || *evidence.crosswalk_m > limits.stop_marker_target_m) {
        return drive(
          kind, run_.approach_speed(evidence.crosswalk_m.value_or(1.0), limits.stop_marker_target_m),
          basic_phase_name(phase_), "approach_crosswalk", "Approaching the painted crosswalk");
      }
      enter(BasicPhase::YieldCrosswalk, progress);
      [[fallthrough]];

    case BasicPhase::YieldCrosswalk: {
        const char * phase = basic_phase_name(BasicPhase::YieldCrosswalk);
        if (!evidence.regional_scan_current) {
          return fault(kind, "Required crossing occupancy observation lost");
        }
        if (!finite_value(evidence.crosswalk_m) ||
          *evidence.crosswalk_m < limits.footprint_front_m + BUMPER_MARGIN_M ||
          progress < run_.prior_conflict_exit_m)
        {
          return fault(kind, "Crosswalk lost or outside the lawful yield position");
        }
        if (!clear_after_hold(evidence.crosswalk, evidence.crosswalk_stamp_ns, input.hold_started_ns)) {
          return wait(kind, phase, "yield_crosswalk",
            evidence.crosswalk == CourseCondition::Blocked ? "Waiting outside occupied crosswalk" :
            "Waiting outside crosswalk for fresh clearance");
        }
        awaiting_release_ = true;
        return drive(kind, limits.cruise_speed_mps, phase, "yield_crosswalk",
          "Holding outside crosswalk for measured standstill");
      }
    default:
      break;
  }
  return fault(kind, "Invalid Basic course phase");
}

Settlement CrosswalkHandler::settle(
  const HandlerInput & input, const BasicEvidence & evidence, const TaskDecision & outcome)
{
  if (!std::exchange(awaiting_release_, false) || outcome.state != TaskState::Travel) {
    return {};
  }
  leave_conflict(input, *evidence.crosswalk_m, run_.limits.crosswalk_length_m);
  return {Narrative{"enter_crosswalk", "Crosswalk standstill and clearance confirmed"}, nullptr};
}

// --- Bypass ------------------------------------------------------------------------------

const char * BypassHandler::id() const {return uamc::task::handler_kind::Bypass;}

Proposal BypassHandler::propose(const HandlerInput & input, const BasicEvidence & evidence)
{
  awaiting_departure_ = false;
  const auto kind = HandlerKind::Maneuver;
  const auto & limits = run_.limits;
  const double travel = phase_travel(input);
  const double progress = input.along_track_m;
  const double cruise = limits.cruise_speed_mps;
  // The lane steers every phase of the maneuver except the bypass itself.
  const auto lane_drive = [&](double speed, const char * activity, const char * reason) {
      return drive(kind, speed, basic_phase_name(phase_), activity, reason);
    };
  switch (phase_) {
    case BasicPhase::ApproachObstruction:
      if (run_.prior_conflict_denied(evidence.crosswalk_m, evidence.crosswalk, progress)) {
        return wait(kind, basic_phase_name(phase_), "enter_crosswalk",
          "Crosswalk clearance lost before entry");
      }
      if (missing_feature(evidence.obstacle_contact_m, travel, limits.obstruction_search_limit_m)) {
        return fault(kind, "Expected in-path obstruction was not observed on its approach");
      }
      if (!evidence.obstacle_contact_m || *evidence.obstacle_contact_m > limits.bypass_hold_distance_m) {
        return lane_drive(
          run_.approach_speed(
            evidence.obstacle_contact_m.value_or(1.0), limits.bypass_hold_distance_m),
          "approach_obstruction", "Approaching the observed obstruction before bypass");
      }
      if (progress < run_.prior_conflict_exit_m) {
        return fault(kind, "Obstruction stop reached before the lane cleared the crosswalk");
      }
      enter(BasicPhase::WaitBypass, progress);
      [[fallthrough]];

    case BasicPhase::WaitBypass: {
        const char * phase = basic_phase_name(BasicPhase::WaitBypass);
        if (!limits.bypass_allowed) {
          return wait(kind, phase, "wait_bypass", "Task prohibits bypass");
        }
        if (!finite_value(evidence.obstacle_contact_m) || *evidence.obstacle_contact_m <= 0.0 ||
          *evidence.obstacle_contact_m > limits.bypass_hold_distance_m + BUMPER_MARGIN_M)
        {
          return wait(kind, phase, "wait_bypass",
            "Waiting for the in-path obstruction at the bypass departure");
        }
        if (!clear_after_hold(evidence.bypass, evidence.bypass_stamp_ns, input.hold_started_ns) ||
          !finite_value(evidence.bypass_length_m) || *evidence.bypass_length_m <= 0.0 ||
          *evidence.bypass_length_m > 3.0 || !finite_value(evidence.bypass_steering_rad))
        {
          return wait(kind, phase, "wait_bypass", evidence.bypass == CourseCondition::Blocked ?
            "Bypass departure or return is occupied" : "Waiting for observed-clear bypass and return");
        }
        awaiting_departure_ = true;
        auto proposal = drive(kind, std::min(cruise, BYPASS_SPEED_MPS), phase, "wait_bypass",
          "Holding for measured standstill before bypass");
        proposal.owns_path = true;
        proposal.steering_rad = *evidence.bypass_steering_rad;
        return proposal;
      }

    case BasicPhase::Bypass:
      if (travel + 1e-9 < bypass_length_m_) {
        if (!finite_value(evidence.bypass_steering_rad)) {
          return fault(kind, "Required bypass tracking evidence lost");
        }
        auto proposal = drive(kind, std::min(cruise, BYPASS_SPEED_MPS),
          basic_phase_name(phase_), "bypass",
          "Tracking the observed-clear departure and return reference");
        proposal.owns_path = true;
        proposal.steering_rad = *evidence.bypass_steering_rad;
        return proposal;
      }
      return_started_ns_ = input.now_ns;
      enter(BasicPhase::VerifyLaneReturn, progress);
      return lane_drive(std::min(cruise, RETURN_SPEED_MPS), "verify_lane_return",
        "Checking lane alignment with a fresh camera observation");

    case BasicPhase::VerifyLaneReturn:
      if (!evidence.lane_aligned || evidence.lane_stamp_ns <= return_started_ns_) {
        if (progress - phase_start_m_ >= MAX_LANE_RETURN_TRAVEL_M) {
          return fault(kind, "Lane return could not be verified");
        }
        return lane_drive(std::min(cruise, RETURN_SPEED_MPS), "verify_lane_return",
          "Checking lane alignment with a fresh camera observation");
      }
      // The finish marker handler takes over from here.
      hand_on();
      if (finite_value(evidence.finish_marker_m) &&
        *evidence.finish_marker_m <= limits.stop_marker_target_m)
      {
        return wait(kind, basic_phase_name(BasicPhase::ApproachFinish), "lane_returned",
          "Fresh camera evidence verified the return to lane");
      }
      return drive(kind, std::min(cruise, RETURN_SPEED_MPS),
        basic_phase_name(BasicPhase::ApproachFinish), "lane_returned",
        "Fresh camera evidence verified the return to lane");

    default:
      break;
  }
  return fault(kind, "Invalid Basic course phase");
}

Settlement BypassHandler::settle(
  const HandlerInput & input, const BasicEvidence & evidence, const TaskDecision & outcome)
{
  if (!std::exchange(awaiting_departure_, false)) {
    return {};
  }
  if (outcome.state != TaskState::Travel) {
    return {};
  }
  bypass_length_m_ = *evidence.bypass_length_m;
  enter(BasicPhase::Bypass, input.along_track_m);
  return {Narrative{"bypass", "Permitted bypass departure and return observed clear"}, nullptr};
}

// --- Finish marker -----------------------------------------------------------------------

const char * FinishMarkerHandler::id() const {return uamc::task::handler_kind::FinishMarker;}

Proposal FinishMarkerHandler::propose(const HandlerInput & input, const BasicEvidence & evidence)
{
  const auto kind = HandlerKind::Constraint;
  const auto & limits = run_.limits;
  const double travel = phase_travel(input);
  switch (phase_) {
    case BasicPhase::ApproachFinish:
      if (missing_feature(evidence.finish_marker_m, travel, limits.finish_search_limit_m)) {
        return fault(kind, "Declared finish marker was not observed on its approach");
      }
      if (!evidence.finish_marker_m || *evidence.finish_marker_m > limits.stop_marker_target_m) {
        return drive(
          kind, run_.approach_speed(evidence.finish_marker_m.value_or(1.0), limits.stop_marker_target_m),
          basic_phase_name(phase_), "approach_finish", "Approaching the declared finish marker");
      }
      enter(BasicPhase::StopAtFinish, input.along_track_m);
      [[fallthrough]];

    case BasicPhase::StopAtFinish: {
        if (!finite_value(evidence.finish_marker_m)) {
          return fault(kind, "Declared finish marker lost during finish standstill");
        }
        const bool in_window = *evidence.finish_marker_m >= limits.finish_marker_near_m &&
          *evidence.finish_marker_m <= limits.finish_marker_far_m;
        auto proposal = wait(kind, basic_phase_name(BasicPhase::StopAtFinish), "stop_finish",
          "Holding at the declared finish for measured standstill");
        proposal.hold = in_window ? HoldDirective::FinishWhenStopped : HoldDirective::FaultWhenStopped;
        return proposal;
      }
    default:
      break;
  }
  return fault(kind, "Invalid Basic course phase");
}

Settlement FinishMarkerHandler::settle(
  const HandlerInput &, const BasicEvidence &, const TaskDecision & outcome)
{
  if (phase_ != BasicPhase::StopAtFinish) {
    return {};
  }
  if (outcome.fault) {
    return {std::nullopt, "Measured standstill is outside the declared finish range"};
  }
  if (outcome.state == TaskState::Finish) {
    return {Narrative{"stop_finish", "Basic course finish marker confirmed at measured standstill"},
      nullptr};
  }
  return {};
}

// --- Factory and the state handlers share ------------------------------------------------------------

std::unique_ptr<BasicHandler> make_basic_handler(
  std::string_view kind, BasicRunState & run, double start_m)
{
  namespace kinds = uamc::task::handler_kind;
  if (kind == kinds::StopLine) {return std::make_unique<StopLineHandler>(run, start_m);}
  if (kind == kinds::Crosswalk) {return std::make_unique<CrosswalkHandler>(run, start_m);}
  if (kind == kinds::Bypass) {return std::make_unique<BypassHandler>(run, start_m);}
  if (kind == kinds::FinishMarker) {return std::make_unique<FinishMarkerHandler>(run, start_m);}
  return nullptr;
}

bool BasicRunState::prior_conflict_denied(
  std::optional<double> mark, CourseCondition condition, double progress_m)
{
  if (finite_value(mark) || progress_m < prior_conflict_visibility_m) {
    prior_conflict_denied_flag = condition != CourseCondition::Clear || !finite_value(mark);
  }
  return prior_conflict_denied_flag;
}

double BasicRunState::approach_speed(double distance, double target) const
{
  return std::min(limits.cruise_speed_mps, std::max(0.045, 1.3 * (distance - target)));
}
}  // namespace uamc
