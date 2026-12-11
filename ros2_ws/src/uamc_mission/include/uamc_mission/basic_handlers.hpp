#ifndef UAMC_MISSION__BASIC_HANDLERS_HPP_
#define UAMC_MISSION__BASIC_HANDLERS_HPP_

#include <memory>
#include <string_view>

#include "uamc_mission/basic_policy.hpp"
#include "uamc_mission/rule_handler.hpp"

namespace uamc
{
// The Basic course's rule handlers. Each owns some of the Basic phases and is live while the
// run is in one of them; a handler hands on by entering a phase another handler owns.
class BasicHandler : public RuleHandler<BasicEvidence>
{
public:
  explicit BasicHandler(BasicRunState & run) : run_(run) {}
  // Whether the Basic phase belongs to this handler.
  virtual bool owns(BasicPhase phase) const = 0;
  bool done() const override {return !owns(run_.phase);}

protected:
  Proposal drive(
    HandlerKind kind, double speed_mps, const char * phase, const char * activity,
    const char * reason) const;
  Proposal wait(HandlerKind kind, const char * phase, const char * activity, const char * reason) const;
  Proposal fault(HandlerKind kind, const char * reason) const
  {
    return Proposal::faulted(id(), kind, reason);
  }

  BasicRunState & run_;
};

// Stop line and the intersection right of way (APPROACH_STOP, STOP_INTERSECTION).
class StopSignHandler : public BasicHandler
{
public:
  using BasicHandler::BasicHandler;
  const char * id() const override;
  HandlerKind kind() const override {return HandlerKind::Constraint;}
  bool owns(BasicPhase phase) const override;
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
  using BasicHandler::BasicHandler;
  const char * id() const override;
  HandlerKind kind() const override {return HandlerKind::Constraint;}
  bool owns(BasicPhase phase) const override;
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
  using BasicHandler::BasicHandler;
  const char * id() const override;
  HandlerKind kind() const override {return HandlerKind::Maneuver;}
  bool owns(BasicPhase phase) const override;
  Proposal propose(const HandlerInput & input, const BasicEvidence & evidence) override;
  Settlement settle(
    const HandlerInput & input, const BasicEvidence & evidence, const TaskDecision & outcome) override;

private:
  bool awaiting_departure_{false};
};

// The stop at the declared finish marker (APPROACH_FINISH, STOP_AT_FINISH).
class FinishMarkerHandler : public BasicHandler
{
public:
  using BasicHandler::BasicHandler;
  const char * id() const override;
  HandlerKind kind() const override {return HandlerKind::Constraint;}
  bool owns(BasicPhase phase) const override;
  Proposal propose(const HandlerInput & input, const BasicEvidence & evidence) override;
  Settlement settle(
    const HandlerInput & input, const BasicEvidence & evidence, const TaskDecision & outcome) override;
};

// The factory: a handler kind ID from the task definition to the class. Null for an unknown
// kind. This is the only place that maps IDs to Basic handlers.
std::unique_ptr<BasicHandler> make_basic_handler(std::string_view kind, BasicRunState & run);
}  // namespace uamc

#endif  // UAMC_MISSION__BASIC_HANDLERS_HPP_
