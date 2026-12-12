#ifndef UAMC_MISSION__BASIC_HANDLERS_HPP_
#define UAMC_MISSION__BASIC_HANDLERS_HPP_

#include <cstdint>
#include <memory>
#include <optional>
#include <string_view>

#include "uamc_mission/basic_policy.hpp"
#include "uamc_mission/rule_handler.hpp"
#include "uamc_mission/stop_target.hpp"

namespace uamc
{
// The Basic course's rule handlers. Each one owns its own phases, starts in its first phase and
// reports `done()` when its rule is over; it never writes another handler's state. What a
// handler leaves for the next (the conflict area it just left) goes through `BasicRunState`, and
// the order they run in is the task definition's handler list, applied by the `TaskRunner`.
class BasicHandler : public RuleHandler<BasicEvidence>
{
public:
  BasicHandler(BasicRunState & run, BasicPhase first_phase, double start_m)
  : run_(run), phase_(first_phase), phase_start_m_(start_m) {}
  // The phase this handler is in, and the along-track position at which it entered it.
  BasicPhase phase() const {return phase_;}
  double phase_start_m() const {return phase_start_m_;}
  bool done() const override {return done_;}

protected:
  Proposal drive(
    HandlerKind kind, double speed_mps, const char * phase, const char * activity,
    const char * reason) const;
  Proposal wait(HandlerKind kind, const char * phase, const char * activity, const char * reason) const;
  Proposal fault(HandlerKind kind, const char * reason) const
  {
    return Proposal::faulted(id(), kind, reason);
  }
  void enter(BasicPhase next, double progress_m)
  {
    phase_ = next;
    phase_start_m_ = progress_m;
    observed_feature_ = false;
  }
  // The travel along the track in the current phase (`HandlerInput::along_track_m`).
  double phase_travel(const HandlerInput & input) const;
  // True once the mark has been seen and lost, or the search distance is exhausted.
  bool missing_feature(std::optional<double> distance, double travel, double limit);
  // The conflict area (intersection or crosswalk) is behind the lane: record where, for the next
  // handler, and finish.
  void leave_conflict(const HandlerInput & input, double distance, double length);
  // The rule is over; the next handler of the task takes the lane from the next tick on.
  void hand_on() {done_ = true;}

  BasicRunState & run_;
  BasicPhase phase_;
  double phase_start_m_;

private:
  bool observed_feature_{false};
  bool done_{false};
};

// The stop at a stop line and the intersection right of way (APPROACH_STOP, STOP_INTERSECTION).
// The overlay decides the rule; the line's position comes from `decide_stop_target` (the camera's
// line, or the route's expectation of it when a course is given). A confirmed sign
// (`BasicEvidence::confirmed_sign_type`) is only a cross-check: with a course, one that
// disagrees with the rule holds the car and says so; it never moves the stop.
class StopLineHandler : public BasicHandler
{
public:
  // `expected` is the overlay line's place on the route (`expected_stop_ahead`); none for Basic,
  // which has no course and takes the position from the camera alone.
  StopLineHandler(
    BasicRunState & run, double start_m, std::optional<ExpectedStop> expected = std::nullopt,
    StopTargetLimits target_limits = {})
  : BasicHandler(run, BasicPhase::ApproachStop, start_m), expected_(expected),
    target_limits_(target_limits) {}
  const char * id() const override;
  HandlerKind kind() const override {return HandlerKind::Constraint;}
  Proposal propose(const HandlerInput & input, const BasicEvidence & evidence) override;
  Settlement settle(
    const HandlerInput & input, const BasicEvidence & evidence, const TaskDecision & outcome) override;

private:
  StopTarget target(const HandlerInput & input, const BasicEvidence & evidence) const
  {
    return decide_stop_target(evidence.stop_line_m, expected_, input, target_limits_);
  }

  std::optional<ExpectedStop> expected_;
  StopTargetLimits target_limits_;
  bool awaiting_release_{false};
};

// The crosswalk yield (APPROACH_CROSSWALK, YIELD_CROSSWALK).
class CrosswalkHandler : public BasicHandler
{
public:
  CrosswalkHandler(BasicRunState & run, double start_m)
  : BasicHandler(run, BasicPhase::ApproachCrosswalk, start_m) {}
  const char * id() const override;
  HandlerKind kind() const override {return HandlerKind::Constraint;}
  Proposal propose(const HandlerInput & input, const BasicEvidence & evidence) override;
  Settlement settle(
    const HandlerInput & input, const BasicEvidence & evidence, const TaskDecision & outcome) override;

private:
  bool awaiting_release_{false};
};

// The obstruction bypass maneuver (APPROACH_OBSTRUCTION, WAIT_BYPASS, BYPASS,
// VERIFY_LANE_RETURN): the only Basic handler that owns the path.
class BypassHandler : public BasicHandler
{
public:
  BypassHandler(BasicRunState & run, double start_m)
  : BasicHandler(run, BasicPhase::ApproachObstruction, start_m) {}
  const char * id() const override;
  HandlerKind kind() const override {return HandlerKind::Maneuver;}
  Proposal propose(const HandlerInput & input, const BasicEvidence & evidence) override;
  Settlement settle(
    const HandlerInput & input, const BasicEvidence & evidence, const TaskDecision & outcome) override;

private:
  bool awaiting_departure_{false};
  // The bypass length the departure was cleared for, and when the return began.
  double bypass_length_m_{0.0};
  std::int64_t return_started_ns_{0};
};

// The stop at the declared finish marker (APPROACH_FINISH, STOP_AT_FINISH).
class FinishMarkerHandler : public BasicHandler
{
public:
  FinishMarkerHandler(BasicRunState & run, double start_m)
  : BasicHandler(run, BasicPhase::ApproachFinish, start_m) {}
  const char * id() const override;
  HandlerKind kind() const override {return HandlerKind::Constraint;}
  Proposal propose(const HandlerInput & input, const BasicEvidence & evidence) override;
  Settlement settle(
    const HandlerInput & input, const BasicEvidence & evidence, const TaskDecision & outcome) override;
};

// The factory: a handler kind ID from the task definition to the class, starting at rear-axle
// progress `start_m`. Null for an unknown kind. This is the only place that maps IDs to Basic
// handlers.
std::unique_ptr<BasicHandler> make_basic_handler(
  std::string_view kind, BasicRunState & run, double start_m);
}  // namespace uamc

#endif  // UAMC_MISSION__BASIC_HANDLERS_HPP_
