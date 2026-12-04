#include "uamc_mission/basic_policy.hpp"

#include <algorithm>
#include <cmath>

namespace uamc
{
namespace
{
constexpr double MIN_APPROACH_SPEED_MPS = 0.045;
constexpr double BYPASS_SPEED_MPS = 0.10;
constexpr double RETURN_SPEED_MPS = 0.06;
constexpr double MAX_LANE_RETURN_TRAVEL_M = 0.18;
constexpr double VISIBLE_MARK_RANGE_M = 0.48;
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

BasicPolicy::BasicPolicy(BasicLimits limits)
: limits_(limits), task_(limits.standstill_speed_mps, limits.standstill_dwell_s)
{
}

void BasicPolicy::observe_motion(std::optional<MeasuredMotion> motion, bool continuous)
{
  task_.observe_motion(motion, continuous);
}

BasicDecision BasicPolicy::decision(TaskDecision task, const char * activity, const char * reason) const
{
  return {task, phase_, activity, reason, bypass_progress_m_};
}

BasicDecision BasicPolicy::fault(
  std::int64_t now_ns, const BasicEvidence & evidence, const char * reason)
{
  phase_ = BasicPhase::Fault;
  bypass_progress_m_.reset();
  fault_reason_ = reason;
  return decision(
    task_.step(now_ns, {
      HoldDirective::RequiredEvidenceLost, 0.0,
      finite_value(evidence.lane_steering_rad) ? *evidence.lane_steering_rad : 0.0
    }, evidence.motion),
    "faulting", fault_reason_);
}

void BasicPolicy::enter(BasicPhase phase, double progress_m)
{
  phase_ = phase;
  phase_start_m_ = progress_m;
  observed_feature_ = false;
}

bool BasicPolicy::missing_feature(std::optional<double> distance, double travel, double limit)
{
  if (finite_value(distance)) {
    observed_feature_ = true;
    return false;
  }
  return observed_feature_ || travel >= limit;
}

double BasicPolicy::approach_speed(double distance, double target) const
{
  return std::min(limits_.cruise_speed_mps, std::max(MIN_APPROACH_SPEED_MPS, 1.3 * (distance - target)));
}

BasicDecision BasicPolicy::step(std::int64_t now_ns, const BasicEvidence & evidence)
{
  if (fault_reason_) {
    return fault(now_ns, evidence, fault_reason_);
  }
  if (!evidence.motion || !std::isfinite(evidence.motion->speed_mps) ||
    evidence.motion->speed_mps < 0.0 || !std::isfinite(evidence.progress_m) ||
    evidence.progress_m < phase_start_m_)
  {
    return fault(now_ns, evidence, "Required motion feedback lost");
  }
  if (!evidence.features_current || !finite_value(evidence.lane_steering_rad)) {
    return fault(now_ns, evidence, "Required camera course or lane evidence lost");
  }
  if (!evidence.scan_current) {
    return fault(now_ns, evidence, "Required course scan evidence lost");
  }

  const double lane_steering = *evidence.lane_steering_rad;
  const double progress = evidence.progress_m;
  const double travel = progress - phase_start_m_;
  const auto drive = [&](double speed, double steering) {
      return task_.step(now_ns, {HoldDirective::ReleaseWhenStopped, speed, steering}, evidence.motion);
    };
  const auto wait = [&](const char * activity, const char * reason) {
      return decision(
        task_.step(now_ns, {HoldDirective::Wait, 0.0, lane_steering}, evidence.motion),
        activity, reason);
    };

  const auto release_conflict = [&](double distance, double length, BasicPhase next) {
      prior_conflict_exit_m_ = progress + distance + length + limits_.footprint_rear_m;
      prior_conflict_visibility_m_ = progress + std::max(0.0, distance - VISIBLE_MARK_RANGE_M);
      prior_conflict_denied_ = false;
      enter(next, progress);
    };
  const auto prior_conflict_denied = [&](std::optional<double> mark, CourseCondition condition) {
      if (finite_value(mark) || progress < prior_conflict_visibility_m_) {
        prior_conflict_denied_ = condition != CourseCondition::Clear || !finite_value(mark);
      }
      return prior_conflict_denied_;
    };

  switch (phase_) {
    case BasicPhase::ApproachStop:
      if (missing_feature(evidence.stop_line_m, travel, limits_.stop_search_limit_m)) {
        return fault(now_ns, evidence, "Expected stop line was not observed on its approach");
      }
      if (!evidence.stop_line_m || *evidence.stop_line_m > limits_.stop_marker_target_m) {
        return decision(
          drive(approach_speed(
            evidence.stop_line_m.value_or(1.0), limits_.stop_marker_target_m), lane_steering),
          "approach_stop", "Seeking the painted stop line and approaching at a bounded speed");
      }
      enter(BasicPhase::StopIntersection, progress);
      [[fallthrough]];

    case BasicPhase::StopIntersection: {
        if (!evidence.regional_scan_current) {
          return fault(now_ns, evidence, "Required intersection clearance observation lost");
        }
        if (!finite_value(evidence.stop_line_m) ||
          *evidence.stop_line_m < limits_.footprint_front_m + BUMPER_MARGIN_M)
        {
          return fault(now_ns, evidence, "Stop line lost or outside the lawful stop position");
        }
        if (!limits_.intersection_allowed) {
          return wait("stop_intersection", "Waiting for intersection right of way");
        }
        if (!clear_after_hold(evidence.intersection, evidence.intersection_stamp_ns,
          task_.hold_started_ns()))
        {
          return wait("stop_intersection", "Waiting for fresh intersection clearance");
        }
        const auto task = drive(limits_.cruise_speed_mps, lane_steering);
        if (task.state == TaskState::Travel) {
          release_conflict(
            *evidence.stop_line_m, limits_.intersection_length_m, BasicPhase::ApproachCrosswalk);
          return decision(task, "enter_intersection", "Stop dwell, right of way and clearance confirmed");
        }
        return decision(task, "stop_intersection", "Holding for measured stop-line standstill");
      }

    case BasicPhase::ApproachCrosswalk:
      if (prior_conflict_denied(evidence.stop_line_m, evidence.intersection)) {
        return wait("enter_intersection", "Intersection clearance lost before entry");
      }
      if (missing_feature(evidence.crosswalk_m, travel, limits_.crosswalk_search_limit_m)) {
        return fault(now_ns, evidence, "Expected crosswalk was not observed on its approach");
      }
      if (!evidence.crosswalk_m || *evidence.crosswalk_m > limits_.stop_marker_target_m) {
        return decision(
          drive(approach_speed(
            evidence.crosswalk_m.value_or(1.0), limits_.stop_marker_target_m), lane_steering),
          "approach_crosswalk", "Approaching the painted crosswalk");
      }
      enter(BasicPhase::YieldCrosswalk, progress);
      [[fallthrough]];

    case BasicPhase::YieldCrosswalk: {
        if (!evidence.regional_scan_current) {
          return fault(now_ns, evidence, "Required crossing occupancy observation lost");
        }
        if (!finite_value(evidence.crosswalk_m) ||
          *evidence.crosswalk_m < limits_.footprint_front_m + BUMPER_MARGIN_M ||
          progress < prior_conflict_exit_m_)
        {
          return fault(now_ns, evidence, "Crosswalk lost or outside the lawful yield position");
        }
        if (!clear_after_hold(evidence.crosswalk, evidence.crosswalk_stamp_ns, task_.hold_started_ns())) {
          return wait("yield_crosswalk",
            evidence.crosswalk == CourseCondition::Blocked ? "Waiting outside occupied crosswalk" :
            "Waiting outside crosswalk for fresh clearance");
        }
        const auto task = drive(limits_.cruise_speed_mps, lane_steering);
        if (task.state == TaskState::Travel) {
          release_conflict(
            *evidence.crosswalk_m, limits_.crosswalk_length_m, BasicPhase::ApproachObstruction);
          return decision(task, "enter_crosswalk", "Crosswalk standstill and clearance confirmed");
        }
        return decision(task, "yield_crosswalk", "Holding outside crosswalk for measured standstill");
      }

    case BasicPhase::ApproachObstruction:
      if (prior_conflict_denied(evidence.crosswalk_m, evidence.crosswalk)) {
        return wait("enter_crosswalk", "Crosswalk clearance lost before entry");
      }
      if (missing_feature(evidence.obstacle_contact_m, travel, limits_.obstruction_search_limit_m)) {
        return fault(now_ns, evidence, "Expected in-path obstruction was not observed on its approach");
      }
      if (!evidence.obstacle_contact_m || *evidence.obstacle_contact_m > limits_.bypass_hold_distance_m) {
        return decision(
          drive(approach_speed(
            evidence.obstacle_contact_m.value_or(1.0), limits_.bypass_hold_distance_m), lane_steering),
          "approach_obstruction", "Approaching the observed obstruction before bypass");
      }
      if (progress < prior_conflict_exit_m_) {
        return fault(now_ns, evidence, "Obstruction stop reached before the lane cleared the crosswalk");
      }
      enter(BasicPhase::WaitBypass, progress);
      [[fallthrough]];

    case BasicPhase::WaitBypass: {
        if (!limits_.bypass_allowed) {
          return wait("wait_bypass", "Task prohibits bypass");
        }
        if (!finite_value(evidence.obstacle_contact_m) || *evidence.obstacle_contact_m <= 0.0 ||
          *evidence.obstacle_contact_m > limits_.bypass_hold_distance_m + BUMPER_MARGIN_M)
        {
          return wait("wait_bypass", "Waiting for the in-path obstruction at the bypass departure");
        }
        if (!clear_after_hold(evidence.bypass, evidence.bypass_stamp_ns, task_.hold_started_ns()) ||
          !finite_value(evidence.bypass_length_m) || *evidence.bypass_length_m <= 0.0 ||
          *evidence.bypass_length_m > 3.0 || !finite_value(evidence.bypass_steering_rad))
        {
          return wait("wait_bypass", evidence.bypass == CourseCondition::Blocked ?
            "Bypass departure or return is occupied" : "Waiting for observed-clear bypass and return");
        }
        const auto task = drive(std::min(limits_.cruise_speed_mps, BYPASS_SPEED_MPS),
          *evidence.bypass_steering_rad);
        if (task.state == TaskState::Travel) {
          bypass_length_m_ = *evidence.bypass_length_m;
          bypass_progress_m_ = 0.0;
          enter(BasicPhase::Bypass, progress);
          return decision(task, "bypass", "Permitted bypass departure and return observed clear");
        }
        return decision(task, "wait_bypass", "Holding for measured standstill before bypass");
      }

    case BasicPhase::Bypass:
      if (travel + 1e-9 < bypass_length_m_) {
        if (!finite_value(evidence.bypass_steering_rad)) {
          return fault(now_ns, evidence, "Required bypass tracking evidence lost");
        }
        bypass_progress_m_ = travel;
        return decision(
          drive(std::min(limits_.cruise_speed_mps, BYPASS_SPEED_MPS), *evidence.bypass_steering_rad),
          "bypass", "Tracking the observed-clear departure and return reference");
      }
      bypass_progress_m_.reset();
      return_started_ns_ = now_ns;
      enter(BasicPhase::VerifyLaneReturn, progress);
      return decision(
        drive(std::min(limits_.cruise_speed_mps, RETURN_SPEED_MPS), lane_steering),
        "verify_lane_return", "Checking lane alignment with a fresh camera observation");

    case BasicPhase::VerifyLaneReturn:
      if (!evidence.lane_aligned || evidence.lane_stamp_ns <= return_started_ns_) {
        if (progress - phase_start_m_ >= MAX_LANE_RETURN_TRAVEL_M) {
          return fault(now_ns, evidence, "Lane return could not be verified");
        }
        return decision(
          drive(std::min(limits_.cruise_speed_mps, RETURN_SPEED_MPS), lane_steering),
          "verify_lane_return", "Checking lane alignment with a fresh camera observation");
      }
      enter(BasicPhase::ApproachFinish, progress);
      if (finite_value(evidence.finish_marker_m) &&
        *evidence.finish_marker_m <= limits_.stop_marker_target_m)
      {
        return wait("lane_returned", "Fresh camera evidence verified the return to lane");
      }
      return decision(
        drive(std::min(limits_.cruise_speed_mps, RETURN_SPEED_MPS), lane_steering),
        "lane_returned", "Fresh camera evidence verified the return to lane");

    case BasicPhase::ApproachFinish:
      if (missing_feature(evidence.finish_marker_m, travel, limits_.finish_search_limit_m)) {
        return fault(now_ns, evidence, "Declared finish marker was not observed on its approach");
      }
      if (!evidence.finish_marker_m || *evidence.finish_marker_m > limits_.stop_marker_target_m) {
        return decision(
          drive(approach_speed(
            evidence.finish_marker_m.value_or(1.0), limits_.stop_marker_target_m), lane_steering),
          "approach_finish", "Approaching the declared finish marker");
      }
      enter(BasicPhase::StopAtFinish, progress);
      [[fallthrough]];

    case BasicPhase::StopAtFinish: {
        if (!finite_value(evidence.finish_marker_m)) {
          return fault(now_ns, evidence, "Declared finish marker lost during finish standstill");
        }
        const bool in_window = *evidence.finish_marker_m >= limits_.finish_marker_near_m &&
          *evidence.finish_marker_m <= limits_.finish_marker_far_m;
        const auto task = task_.step(now_ns, {
          in_window ? HoldDirective::FinishWhenStopped : HoldDirective::FaultWhenStopped,
          0.0, lane_steering
        }, evidence.motion);
        if (task.fault) {
          return fault(now_ns, evidence, "Measured standstill is outside the declared finish range");
        }
        return decision(task, "stop_finish", task.state == TaskState::Finish ?
          "Basic course finish marker confirmed at measured standstill" :
          "Holding at the declared finish for measured standstill");
      }

    case BasicPhase::Fault:
      break;
  }
  return fault(now_ns, evidence, "Invalid Basic course phase");
}
}  // namespace uamc
