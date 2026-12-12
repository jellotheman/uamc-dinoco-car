#ifndef UAMC_MISSION__BASIC_POLICY_HPP_
#define UAMC_MISSION__BASIC_POLICY_HPP_

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "uamc_mission/arbiter.hpp"
#include "uamc_mission/route_cursor.hpp"
#include "uamc_mission/rule_handler.hpp"
#include "uamc_mission/task_policy.hpp"

namespace uamc
{
class BasicHandler;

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

const char * basic_phase_name(BasicPhase phase);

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
  // The rear axle's travel by odometry. Handlers do not read it: the policy turns it, with the
  // route cursor, into `HandlerInput::along_track_m`.
  double progress_m{};
  // The route cursor when the run has one (none in Basic and Qualification today).
  std::optional<RouteCursor> route;
  // The type of a sign the camera confirmed at this approach ("stop", "yield", ...); empty when
  // none. A cross-check on the course's stop rule, never a position (no producer yet: T9).
  std::string confirmed_sign_type;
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
  // The live handler's kind ID ("run" in the fault phase): stable within a phase, so a TaskState
  // epoch never changes handler.
  const char * handler;
  // Every live handler's proposal and the arbiter's choice for this tick.
  ArbiterResult arbiter;
};

// Whether the finish rule is met, as `TaskState.finish_status` reports it: `InBand` while the
// stop-at-finish phase holds with the marker inside the declared window (awaiting the dwell),
// `Proven` once the policy finishes, otherwise `NotReached`.
enum class FinishStatus {NotReached, InBand, Proven};

FinishStatus finish_status(
  const BasicDecision & decision, const BasicEvidence & evidence, const BasicLimits & limits);

// The state the Basic handlers share: the validated limits, and the conflict area (intersection
// or crosswalk) the previous handler just left, which the next one checks before it enters its
// own. Everything else, the phase included, belongs to one handler.
struct BasicRunState
{
  explicit BasicRunState(BasicLimits basic_limits)
  : limits(basic_limits) {}

  // Whether the conflict area just left is still not clear while its mark is in view.
  bool prior_conflict_denied(std::optional<double> mark, CourseCondition condition, double progress_m);
  double approach_speed(double distance, double target) const;

  BasicLimits limits;
  double prior_conflict_exit_m{};
  double prior_conflict_visibility_m{};
  bool prior_conflict_denied_flag{};
};

// Construct once per admitted Basic run with the validated practice limits and the handler kind
// IDs of the task definition, in activation order (stop line, crosswalk, bypass, finish marker).
// Each handler is a small state machine over its own phases; the policy activates the next one
// when the live one is done (the one place the course's sequence lives), the arbiter combines the
// live handlers' proposals and the hold engine applies the result.
// The adapter supplies original-time, identity-checked evidence and integrated
// rear-axle motion progress. A live scan can leave a region uncertain. An empty
// feature distance means that current camera evidence has no associated mark.
// Supply a bypass length and steering only for the candidate supplying coverage.
class BasicPolicy
{
public:
  BasicPolicy(BasicLimits limits, std::vector<std::string> handler_kinds);
  BasicPolicy(const BasicPolicy &) = delete;
  BasicPolicy & operator=(const BasicPolicy &) = delete;
  void observe_motion(std::optional<MeasuredMotion> motion, bool continuous);
  BasicDecision step(std::int64_t now_ns, const BasicEvidence & evidence);

private:
  // One arbitrated tick: the proposals, the hold engine, then each handler's settlement.
  BasicDecision run_tick(
    std::int64_t now_ns, const BasicEvidence & evidence, std::vector<Proposal> proposals,
    bool handlers_live);
  BasicDecision fault(std::int64_t now_ns, const BasicEvidence & evidence, const char * reason);
  void mark_fault(const char * reason);
  // The sequence: the next kind of the task definition's list, started at `start_m`. False when
  // the list is exhausted.
  bool activate_next(double start_m);
  const BasicHandler & live() const;

  BasicRunState run_;
  TaskPolicy task_;
  std::vector<std::string> script_;
  std::size_t next_handler_{0};
  HandlerStack<BasicEvidence> stack_;
  const char * fault_reason_{};
};
}  // namespace uamc

#endif  // UAMC_MISSION__BASIC_POLICY_HPP_
