#ifndef UAMC_MISSION__TASK_POLICY_HPP_
#define UAMC_MISSION__TASK_POLICY_HPP_

#include <cstdint>
#include <optional>

namespace uamc
{
struct MeasuredMotion
{
  std::int64_t stamp_ns;
  double speed_mps;
};

// Speed and stop-hold limits shared by the task policies.
struct DriveLimits
{
  double cruise_speed_mps;
  double stop_near_m;
  double stop_target_m;
  double stop_far_m;
  double standstill_speed_mps;
  double standstill_dwell_s;
};

enum class TaskState {Travel, Hold, Finish, Fault};
enum class TaskFault {ObstacleLost, StopCriteriaUnmet, RequiredEvidenceLost};

struct TaskDecision
{
  TaskState state;
  double speed_mps;
  std::optional<double> hold_steering_rad;
  bool began_hold;
  std::optional<TaskFault> fault;
};

enum class HoldDirective
{
  ReleaseWhenStopped,
  Wait,
  FinishWhenStopped,
  FaultWhenStopped,
  ObstacleLost,
  RequiredEvidenceLost
};

struct TaskDirective
{
  HoldDirective hold;
  double travel_speed_mps;
  double steering_rad;
};

enum class CourseCondition {Clear, Blocked, Uncertain};

struct ContinuingEvidence
{
  CourseCondition condition;
  bool rule_permits_motion;
  bool required_observations_current;
};

class TaskPolicy
{
public:
  TaskPolicy(double standstill_speed_mps, double standstill_dwell_s);

  // Pass each accepted measurement, and break continuity on invalid inputs
  // or a gap. The sample used for a decision must still be current.
  void observe_motion(std::optional<MeasuredMotion> motion, bool continuous);
  std::optional<std::int64_t> hold_started_ns() const;

  // The task supplies its current rule decision. A pending finish is
  // re-evaluated until independent authority confirms revocation.
  TaskDecision step(
    std::int64_t now_ns, TaskDirective directive,
    const std::optional<MeasuredMotion> & fresh_motion);

  // Live uncertainty about right of way keeps a healthy hold. Expired or
  // invalid observations and motion feedback end a continuing task.
  TaskDecision step_continuing(
    std::int64_t now_ns, ContinuingEvidence evidence,
    const std::optional<MeasuredMotion> & fresh_motion,
    double travel_speed_mps, double steering_rad);

private:
  struct Hold
  {
    std::int64_t started_ns;
    double steering_rad;
  };

  double standstill_speed_mps_;
  double standstill_dwell_s_;
  std::optional<Hold> hold_;
  std::optional<std::int64_t> standstill_start_ns_;
  std::optional<TaskFault> fault_;
};
}  // namespace uamc

#endif  // UAMC_MISSION__TASK_POLICY_HPP_
