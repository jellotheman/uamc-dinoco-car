#ifndef UAMC_PRACTICE__QUALIFICATION_POLICY_HPP_
#define UAMC_PRACTICE__QUALIFICATION_POLICY_HPP_

#include "uamc_practice/task_policy.hpp"

namespace uamc
{
struct QualificationLimits
{
  double cruise_speed_mps;
  double stop_near_m;
  double stop_target_m;
  double stop_far_m;
  double standstill_speed_mps;
  double standstill_dwell_s;
};

struct StopAssessment
{
  std::int64_t request_stamp_ns;
  std::optional<double> occupied_separation_m;
  double steering_rad;
};

// One policy instance per admitted run. The caller validates the limits and
// checks sample freshness and source identity.
class QualificationPolicy
{
public:
  explicit QualificationPolicy(QualificationLimits limits);

  void observe_motion(std::optional<MeasuredMotion> motion, bool continuous);

  // Missing inputs cannot qualify a finish. Independent authority handles
  // source expiry. A fresh nonoccupied sample can invalidate the target.
  TaskDecision step(
    std::int64_t now_ns, const std::optional<StopAssessment> & assessment,
    const std::optional<MeasuredMotion> & fresh_motion);

private:
  QualificationLimits limits_;
  TaskPolicy task_;
  bool saw_moving_approach_{false};
};
}  // namespace uamc

#endif  // UAMC_PRACTICE__QUALIFICATION_POLICY_HPP_
