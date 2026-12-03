#include "uamc_practice/qualification_policy.hpp"

#include <algorithm>
#include <limits>

namespace uamc
{
QualificationPolicy::QualificationPolicy(QualificationLimits limits)
: limits_(limits)
{
}

void QualificationPolicy::observe_motion(std::optional<MeasuredMotion> motion, bool continuous)
{
  if (!motion || !hold_ || motion->speed_mps > limits_.standstill_speed_mps) {
    standstill_start_ns_ = 0;
  } else if (!standstill_start_ns_ || !continuous) {
    standstill_start_ns_ = motion->stamp_ns;
  }
}

QualificationDecision QualificationPolicy::step(
  std::int64_t now_ns, const std::optional<StopAssessment> & assessment,
  const std::optional<MeasuredMotion> & fresh_motion)
{
  using Outcome = QualificationDecision::Outcome;
  const bool occupied = assessment && assessment->occupied_separation_m.has_value();
  const double separation = occupied ? *assessment->occupied_separation_m :
    std::numeric_limits<double>::infinity();

  if (assessment && !occupied) {
    saw_moving_approach_ = false;
    standstill_start_ns_ = 0;
  } else if (occupied && fresh_motion && fresh_motion->speed_mps > limits_.standstill_speed_mps) {
    saw_moving_approach_ = true;
  }

  const bool began_hold = !hold_ && occupied && separation <= limits_.stop_target_m;
  if (began_hold) {
    hold_ = Hold{now_ns, assessment->steering_rad};
  }
  if (!hold_) {
    const double speed = std::min(
      limits_.cruise_speed_mps, std::max(0.055, 1.3 * (separation - limits_.stop_target_m)));
    return {speed, std::nullopt, false, Outcome::Continue};
  }

  auto outcome = Outcome::Continue;
  if (assessment && assessment->request_stamp_ns > hold_->started_ns && !occupied) {
    outcome = Outcome::ObstacleLost;
  } else {
    const bool dwell = standstill_start_ns_ && fresh_motion &&
      (fresh_motion->stamp_ns - standstill_start_ns_) * 1e-9 >= limits_.standstill_dwell_s;
    if (occupied && dwell) {
      const bool finish = saw_moving_approach_ &&
        separation >= limits_.stop_near_m && separation <= limits_.stop_far_m;
      outcome = finish ? Outcome::Complete : Outcome::StopCriteriaUnmet;
    }
  }
  return {0.0, hold_->steering_rad, began_hold, outcome};
}
}  // namespace uamc
