#include "uamc_practice/qualification_policy.hpp"

#include <algorithm>
#include <limits>

namespace uamc
{
QualificationPolicy::QualificationPolicy(QualificationLimits limits)
: limits_(limits), task_(limits.standstill_speed_mps, limits.standstill_dwell_s)
{
}

void QualificationPolicy::observe_motion(std::optional<MeasuredMotion> motion, bool continuous)
{
  task_.observe_motion(motion, continuous);
}

TaskDecision QualificationPolicy::step(
  std::int64_t now_ns, const std::optional<StopAssessment> & assessment,
  const std::optional<MeasuredMotion> & fresh_motion)
{
  const bool occupied = assessment && assessment->occupied_separation_m.has_value();
  const double separation = occupied ? *assessment->occupied_separation_m :
    std::numeric_limits<double>::infinity();
  const double steering = assessment ? assessment->steering_rad : 0.0;

  if (assessment && !occupied) {
    saw_moving_approach_ = false;
    task_.observe_motion(std::nullopt, false);
  } else if (occupied && fresh_motion && fresh_motion->speed_mps > limits_.standstill_speed_mps) {
    saw_moving_approach_ = true;
  }

  const auto hold_started = task_.hold_started_ns();
  if (!hold_started && separation > limits_.stop_target_m) {
    const double speed = std::min(
      limits_.cruise_speed_mps, std::max(0.055, 1.3 * (separation - limits_.stop_target_m)));
    return task_.step(now_ns, {HoldDirective::ReleaseWhenStopped, speed, steering}, fresh_motion);
  }

  auto hold = HoldDirective::Wait;
  if (hold_started && assessment && assessment->request_stamp_ns > *hold_started && !occupied) {
    hold = HoldDirective::ObstacleLost;
  } else if (occupied) {
    const bool finish = saw_moving_approach_ &&
      separation >= limits_.stop_near_m && separation <= limits_.stop_far_m;
    hold = finish ? HoldDirective::FinishWhenStopped : HoldDirective::FaultWhenStopped;
  }
  return task_.step(now_ns, {hold, 0.0, steering}, fresh_motion);
}
}  // namespace uamc
