#include "uamc_practice/task_policy.hpp"

namespace uamc
{
TaskPolicy::TaskPolicy(double standstill_speed_mps, double standstill_dwell_s)
: standstill_speed_mps_(standstill_speed_mps), standstill_dwell_s_(standstill_dwell_s)
{
}

void TaskPolicy::observe_motion(std::optional<MeasuredMotion> motion, bool continuous)
{
  if (!motion || !hold_ || motion->stamp_ns < hold_->started_ns ||
    motion->speed_mps > standstill_speed_mps_)
  {
    standstill_start_ns_.reset();
  } else if (!standstill_start_ns_ || !continuous) {
    standstill_start_ns_ = motion->stamp_ns;
  }
}

std::optional<std::int64_t> TaskPolicy::hold_started_ns() const
{
  if (hold_) {
    return hold_->started_ns;
  }
  return std::nullopt;
}

TaskDecision TaskPolicy::step(
  std::int64_t now_ns, TaskDirective directive,
  const std::optional<MeasuredMotion> & fresh_motion)
{
  const bool dwell = standstill_start_ns_ && fresh_motion &&
    (fresh_motion->stamp_ns - *standstill_start_ns_) * 1e-9 >= standstill_dwell_s_;
  if (!fault_ && directive.hold == HoldDirective::ReleaseWhenStopped && (!hold_ || dwell)) {
    hold_.reset();
    standstill_start_ns_.reset();
    return {TaskState::Travel, directive.travel_speed_mps, std::nullopt, false, std::nullopt};
  }

  const bool began_hold = !hold_;
  if (began_hold) {
    hold_ = Hold{now_ns, directive.steering_rad};
  }

  if (!fault_) {
    if (directive.hold == HoldDirective::ObstacleLost) {
      fault_ = TaskFault::ObstacleLost;
    } else if (directive.hold == HoldDirective::RequiredEvidenceLost) {
      fault_ = TaskFault::RequiredEvidenceLost;
    } else if (directive.hold == HoldDirective::FaultWhenStopped && dwell) {
      fault_ = TaskFault::StopCriteriaUnmet;
    }
  }

  const auto state = fault_ ? TaskState::Fault :
    directive.hold == HoldDirective::FinishWhenStopped && dwell ? TaskState::Finish :
    TaskState::Hold;
  return {state, 0.0, hold_->steering_rad, began_hold, fault_};
}

TaskDecision TaskPolicy::step_continuing(
  std::int64_t now_ns, ContinuingEvidence evidence,
  const std::optional<MeasuredMotion> & fresh_motion, double travel_speed_mps, double steering_rad)
{
  auto hold = HoldDirective::Wait;
  if (!evidence.required_observations_current || !fresh_motion) {
    hold = HoldDirective::RequiredEvidenceLost;
  } else if (evidence.condition == CourseCondition::Clear && evidence.rule_permits_motion) {
    hold = HoldDirective::ReleaseWhenStopped;
  }
  return step(now_ns, {hold, travel_speed_mps, steering_rad}, fresh_motion);
}
}  // namespace uamc
