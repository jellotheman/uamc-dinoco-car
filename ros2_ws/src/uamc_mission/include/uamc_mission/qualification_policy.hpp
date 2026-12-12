#ifndef UAMC_MISSION__QUALIFICATION_POLICY_HPP_
#define UAMC_MISSION__QUALIFICATION_POLICY_HPP_

#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "uamc_mission/arbiter.hpp"
#include "uamc_mission/rule_handler.hpp"
#include "uamc_mission/task_policy.hpp"
#include "uamc_mission/task_runner.hpp"

namespace uamc
{
struct StopAssessment
{
  std::int64_t request_stamp_ns;
  std::optional<double> occupied_separation_m;
  double steering_rad;
};

// What the Qualification handler reads each tick.
struct QualificationEvidence
{
  std::optional<StopAssessment> assessment;
  std::optional<MeasuredMotion> fresh_motion;
};

// Qualification's one rule: slow for an occupied corridor, hold in front of the obstacle, and
// finish at a measured standstill inside the stop band. Handler kind `obstacle_stop`.
class ObstacleStopHandler : public RuleHandler<QualificationEvidence>
{
public:
  explicit ObstacleStopHandler(DriveLimits limits) : limits_(limits) {}
  const char * id() const override;
  HandlerKind kind() const override {return HandlerKind::Constraint;}
  Proposal propose(const HandlerInput & input, const QualificationEvidence & evidence) override;
  bool done() const override {return false;}

private:
  DriveLimits limits_;
  bool saw_moving_approach_{false};
};

// The factory: a handler kind ID from the task definition to the class. Null for an unknown
// kind. The only place that maps IDs to Qualification handlers.
std::unique_ptr<RuleHandler<QualificationEvidence>> make_qualification_handler(
  std::string_view kind, DriveLimits limits);

// One policy instance per admitted run. The caller validates the limits and
// checks sample freshness and source identity. Its handlers come from the task definition's
// handler list (one: the obstacle stop) and run on the shared `TaskRunner`; this class only
// shapes Qualification's evidence.
class QualificationPolicy
{
public:
  QualificationPolicy(DriveLimits limits, const std::vector<std::string> & handler_kinds);

  void observe_motion(std::optional<MeasuredMotion> motion, bool continuous);

  // Missing inputs cannot qualify a finish. Independent authority handles
  // source expiry. A fresh nonoccupied sample can invalidate the target.
  TaskDecision step(
    std::int64_t now_ns, const std::optional<StopAssessment> & assessment,
    const std::optional<MeasuredMotion> & fresh_motion);

  // The proposals and the arbiter's choice for the last `step`.
  const ArbiterResult & arbiter() const {return arbiter_;}

private:
  TaskRunner<QualificationEvidence> runner_;
  ArbiterResult arbiter_;
};
}  // namespace uamc

#endif  // UAMC_MISSION__QUALIFICATION_POLICY_HPP_
