#ifndef UAMC_MISSION__BASIC_POLICY_HPP_
#define UAMC_MISSION__BASIC_POLICY_HPP_

#include "uamc_mission/task_policy.hpp"

namespace uamc
{
enum class BasicPhase
{
  ApproachStop,
  StopIntersection,
  ApproachCrosswalk,
  YieldCrosswalk,
  ApproachObstruction,
  WaitBypass,
  Bypass,
  VerifyLaneReturn,
  ApproachFinish,
  StopAtFinish,
  Fault
};

struct BasicLimits
{
  double cruise_speed_mps{0.16};
  double standstill_speed_mps{0.015};
  double standstill_dwell_s{0.45};
  double stop_marker_target_m{0.54};
  double finish_marker_near_m{0.44};
  double finish_marker_far_m{0.62};
  double bypass_hold_distance_m{0.50};
  double stop_search_limit_m{0.70};
  double crosswalk_search_limit_m{1.24};
  double obstruction_search_limit_m{1.18};
  double finish_search_limit_m{0.25};
  double intersection_length_m{0.40};
  double crosswalk_length_m{0.27};
  double footprint_rear_m{0.10};
  double footprint_front_m{0.30};
  bool intersection_allowed{true};
  bool bypass_allowed{true};
};

struct BasicEvidence
{
  std::optional<MeasuredMotion> motion;
  double progress_m{};
  std::optional<double> lane_steering_rad;
  bool features_current{};
  bool scan_current{};
  bool regional_scan_current{true};
  std::optional<double> stop_line_m;
  std::optional<double> crosswalk_m;
  std::optional<double> finish_marker_m;
  CourseCondition intersection{CourseCondition::Uncertain};
  CourseCondition crosswalk{CourseCondition::Uncertain};
  std::int64_t intersection_stamp_ns{};
  std::int64_t crosswalk_stamp_ns{};
  std::optional<double> obstacle_contact_m;
  CourseCondition bypass{CourseCondition::Uncertain};
  std::int64_t bypass_stamp_ns{};
  std::optional<double> bypass_length_m;
  std::optional<double> bypass_steering_rad;
  bool lane_aligned{};
  std::int64_t lane_stamp_ns{};
};

struct BasicDecision
{
  TaskDecision task;
  BasicPhase phase;
  const char * activity;
  const char * reason;
  std::optional<double> bypass_progress_m;
};

// Construct once per admitted Basic run with the validated practice limits.
// The adapter supplies original-time, identity-checked evidence and integrated
// rear-axle motion progress. A live scan can leave a region uncertain. An empty
// feature distance means that current camera evidence has no associated mark.
// Supply a bypass length and steering only for the candidate supplying coverage.
class BasicPolicy
{
public:
  explicit BasicPolicy(BasicLimits limits);
  void observe_motion(std::optional<MeasuredMotion> motion, bool continuous);
  BasicDecision step(std::int64_t now_ns, const BasicEvidence & evidence);

private:
  BasicDecision decision(TaskDecision task, const char * activity, const char * reason) const;
  BasicDecision fault(std::int64_t now_ns, const BasicEvidence & evidence, const char * reason);
  void enter(BasicPhase phase, double progress_m);
  bool missing_feature(std::optional<double> distance, double travel, double limit);
  double approach_speed(double distance, double target) const;

  BasicLimits limits_;
  TaskPolicy task_;
  BasicPhase phase_{BasicPhase::ApproachStop};
  double phase_start_m_{};
  double prior_conflict_exit_m_{};
  double prior_conflict_visibility_m_{};
  bool prior_conflict_denied_{};
  bool observed_feature_{};
  std::optional<double> bypass_progress_m_;
  double bypass_length_m_{};
  std::int64_t return_started_ns_{};
  const char * fault_reason_{};
};
}  // namespace uamc

#endif  // UAMC_MISSION__BASIC_POLICY_HPP_
