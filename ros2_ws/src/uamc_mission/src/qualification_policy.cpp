#include "uamc_mission/qualification_policy.hpp"

#include <algorithm>
#include <limits>

#include "uamc_task/task_definition.hpp"

namespace uamc
{
const char * ObstacleStopHandler::id() const {return uamc::task::handler_kind::ObstacleStop;}

Proposal ObstacleStopHandler::propose(
  const HandlerInput & input, const QualificationEvidence & evidence)
{
  const auto & assessment = evidence.assessment;
  const bool occupied = assessment && assessment->occupied_separation_m.has_value();
  const double separation = occupied ? *assessment->occupied_separation_m :
    std::numeric_limits<double>::infinity();
  const double steering = assessment ? assessment->steering_rad : 0.0;

  Proposal proposal;
  proposal.handler = id();
  proposal.kind = kind();
  proposal.steering_rad = steering;
  if (assessment && !occupied) {
    saw_moving_approach_ = false;
    proposal.restart_standstill = true;
  } else if (occupied && evidence.fresh_motion &&
    evidence.fresh_motion->speed_mps > limits_.standstill_speed_mps)
  {
    saw_moving_approach_ = true;
  }

  const auto hold_started = input.hold_started_ns;
  if (!hold_started && separation > limits_.stop_target_m) {
    proposal.phase = "driving";
    proposal.speed_cap_mps = std::min(
      limits_.cruise_speed_mps, std::max(0.055, 1.3 * (separation - limits_.stop_target_m)));
    proposal.narrative = {"driving", "Tracking camera lane"};
    return proposal;
  }

  proposal.phase = "stopping";
  proposal.hold = HoldDirective::Wait;
  proposal.narrative = {"stopping", "Holding for measured standstill in front of obstacle"};
  if (hold_started && assessment && assessment->request_stamp_ns > *hold_started && !occupied) {
    proposal.hold = HoldDirective::ObstacleLost;
  } else if (occupied) {
    const bool finish = saw_moving_approach_ &&
      separation >= limits_.stop_near_m && separation <= limits_.stop_far_m;
    proposal.hold = finish ? HoldDirective::FinishWhenStopped : HoldDirective::FaultWhenStopped;
  }
  return proposal;
}

QualificationPolicy::QualificationPolicy(DriveLimits limits)
: limits_(limits), task_(limits.standstill_speed_mps, limits.standstill_dwell_s)
{
  stack_.add(std::make_unique<ObstacleStopHandler>(limits));
}

void QualificationPolicy::observe_motion(std::optional<MeasuredMotion> motion, bool continuous)
{
  task_.observe_motion(motion, continuous);
}

TaskDecision QualificationPolicy::step(
  std::int64_t now_ns, const std::optional<StopAssessment> & assessment,
  const std::optional<MeasuredMotion> & fresh_motion)
{
  const QualificationEvidence evidence{assessment, fresh_motion};
  const HandlerInput input{now_ns, task_.hold_started_ns(), std::nullopt};
  arbiter_ = arbitrate(stack_.propose(input, evidence), limits_.cruise_speed_mps, 0.0);
  if (arbiter_.restart_standstill) {
    task_.observe_motion(std::nullopt, false);
  }
  const auto outcome = task_.step(
    now_ns, {arbiter_.hold, arbiter_.speed_mps, arbiter_.steering_rad}, fresh_motion);
  stack_.settle(input, evidence, outcome, arbiter_.proposals);
  return outcome;
}
}  // namespace uamc
