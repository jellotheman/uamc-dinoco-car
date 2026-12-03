#ifndef UAMC_PRACTICE__QUALIFICATION_POLICY_HPP_
#define UAMC_PRACTICE__QUALIFICATION_POLICY_HPP_

#include <cstdint>
#include <optional>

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

struct MeasuredMotion
{
  std::int64_t stamp_ns;
  double speed_mps;
};

struct QualificationDecision
{
  enum class Outcome {Continue, Complete, ObstacleLost, StopCriteriaUnmet};

  double speed_mps;
  std::optional<double> hold_steering_rad;
  bool began_hold;
  Outcome outcome;
};

// One policy instance per admitted run. The caller validates the limits and
// checks sample freshness and source identity.
class QualificationPolicy
{
public:
  explicit QualificationPolicy(QualificationLimits limits);

  // Only accepted motion samples advance dwell. An invalid sample breaks it,
  // and an accepted sample after a gap can start a new dwell.
  void observe_motion(std::optional<MeasuredMotion> motion, bool continuous);

  // Missing inputs are unavailable. A fresh assessment with no finite occupied
  // separation is still evidence and can invalidate the held obstacle.
  QualificationDecision step(
    std::int64_t now_ns, const std::optional<StopAssessment> & assessment,
    const std::optional<MeasuredMotion> & fresh_motion);

private:
  struct Hold
  {
    std::int64_t started_ns;
    double steering_rad;
  };

  QualificationLimits limits_;
  std::optional<Hold> hold_;
  std::int64_t standstill_start_ns_{0};
  bool saw_moving_approach_{false};
};
}  // namespace uamc

#endif  // UAMC_PRACTICE__QUALIFICATION_POLICY_HPP_
