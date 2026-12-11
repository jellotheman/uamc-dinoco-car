#ifndef UAMC_MISSION__BASIC_HANDLERS_HPP_
#define UAMC_MISSION__BASIC_HANDLERS_HPP_

#include <cstdint>
#include <memory>
#include <optional>
#include <string_view>

#include "uamc_mission/basic_policy.hpp"
#include "uamc_mission/rule_handler.hpp"

namespace uamc
{
// The Basic course's rule handlers. Each one owns its own phases, starts in its first phase and
// reports `done()` when its rule is over; it never writes another handler's state. What a
// handler leaves for the next (the conflict area it just left) goes through `BasicRunState`, and
// the order they run in is the task definition's handler list, applied by `BasicPolicy`.
class BasicHandler : public RuleHandler<BasicEvidence>
{
public:
  BasicHandler(BasicRunState & run, BasicPhase first_phase, double start_m)
  : run_(run), phase_(first_phase), phase_start_m_(start_m) {}
  // The phase this handler is in, and the rear-axle progress at which it entered it.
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
  // The rear axle's travel in the current phase.
  double phase_travel(const BasicEvidence & evidence) const;
  // True once the mark has been seen and lost, or the search distance is exhausted.
  bool missing_feature(std::optional<double> distance, double travel, double limit);
  // The conflict area (intersection or crosswalk) is behind the lane: record where, for the next
  // handler, and finish.
  void leave_conflict(const BasicEvidence & evidence, double distance, double length);
  // The rule is over; the next handler of the task takes the lane from the next tick on.
  void hand_on() {done_ = true;}

  BasicRunState & run_;
  BasicPhase phase_;
  double phase_start_m_;

private:
  bool observed_feature_{false};
  bool done_{false};
};

// Stop line and the intersection right of way (APPROACH_STOP, STOP_INTERSECTION).
class StopSignHandler : public BasicHandler
{
public:
  StopSignHandler(BasicRunState & run, double start_m)
  : BasicHandler(run, BasicPhase::ApproachStop, start_m) {}
  const char * id() const override;
  HandlerKind kind() const override {return HandlerKind::Constraint;}
  Proposal propose(const HandlerInput & input, const BasicEvidence & evidence) override;
  Settlement settle(
    const HandlerInput & input, const BasicEvidence & evidence, const TaskDecision & outcome) override;

private:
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
