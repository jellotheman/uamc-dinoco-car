#ifndef UAMC_MISSION__RULE_HANDLER_HPP_
#define UAMC_MISSION__RULE_HANDLER_HPP_

#include <algorithm>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "uamc_mission/route_cursor.hpp"
#include "uamc_mission/task_policy.hpp"

namespace uamc
{
// A rule handler is one small state machine for one traffic rule or maneuver (stop sign,
// crosswalk, bypass, later signal, roundabout, parking, speed zone). It owns its own phase and
// state, reports `done()` when its rule is over, and never writes another handler's state. Each
// tick it is stepped with the current time and its task's evidence and answers with a Proposal.
// The order handlers run in is the task definition's handler list, and the `TaskRunner`
// (task_runner.hpp) activates the next one when a handler is done. Handlers never command
// anything: the arbiter combines the proposals, and the hold engine and motion authority still
// decide what the car does. A handler bug can make the car stop sooner but
// cannot grant motion.
//
//   Constraint  can only slow or hold.
//   Maneuver    can also own the path (steering reference); at most one owns it at a time.
enum class HandlerKind {Constraint, Maneuver};

// What the status line and the decision record say this tick. Literals, not owned.
struct Narrative
{
  const char * activity{""};
  const char * reason{""};
};

// What a handler is asked each tick, besides its task's evidence.
struct HandlerInput
{
  // Injected time, so a handler is tested without ROS or a clock.
  std::int64_t now_ns{0};
  // When the current hold began, if one is in force (the hold engine's, not the handler's).
  std::optional<std::int64_t> hold_started_ns;
  // The route cursor when the run has a route (fed by the route tracker, T5).
  std::optional<RouteCursor> route;
  // Where the run is along its track, metres: the one position handlers read. It is the route
  // position `route_s_m` when there is a route cursor, otherwise the rear-axle odometry progress
  // (`along_track`). Handlers never choose between the two, and read nothing else for "how far".
  // Tasks whose handlers track no progress (Qualification) leave it at 0.
  double along_track_m{0.0};
};

// The one place the along-track position is chosen: the route's when the run has a route.
inline double along_track(const std::optional<RouteCursor> & route, double odometry_progress_m)
{
  return route ? route->route_s_m : odometry_progress_m;
}

// How fast to approach a place the car must stop short of (`target_m` before it, `distance_m` away
// now): slow in proportion to the distance still to go, never below creep. The one approach profile
// of the Basic handlers and the route bypass.
inline double approach_speed(double cruise_mps, double distance_m, double target_m)
{
  return std::min(cruise_mps, std::max(0.045, 1.3 * (distance_m - target_m)));
}

struct Proposal
{
  std::string handler;
  HandlerKind kind{HandlerKind::Constraint};
  // The handler's own phase, for the record.
  std::string phase;
  // A non-narrating constraint still caps, without changing the mission phase or task epoch.
  bool narrates{true};
  // The hold the handler asks for. ReleaseWhenStopped means "no hold wanted": travel, at the
  // cap below, as soon as any hold in force has dwelt. The other values are ordered by the
  // arbiter (see `hold_strength`).
  HoldDirective hold{HoldDirective::ReleaseWhenStopped};
  std::optional<double> speed_cap_mps;
  // A maneuver asks to own the path; `steering_rad` is then its steering. Any handler may also
  // set `steering_rad` as the steering to freeze if its hold begins.
  bool owns_path{false};
  // The path owner drives it backward (negative speed): only the parking maneuver. The arbiter
  // passes the path owner's flag on and ignores everyone else's.
  bool reverse{false};
  std::optional<double> steering_rad;
  Narrative narrative;
  // The measured standstill the dwell counted no longer applies (for example, the obstacle the
  // car was waiting in front of is gone): the hold engine restarts its dwell.
  bool restart_standstill{false};
  // Non-null: the handler found the run's evidence lost or its rule violated; a fault. The
  // reason is also the narrative.
  const char * fault{nullptr};
  // The handler is finished and can be removed (filled in from the handler after settling).
  bool done{false};

  static Proposal faulted(std::string handler, HandlerKind kind, const char * reason)
  {
    Proposal proposal;
    proposal.handler = std::move(handler);
    proposal.kind = kind;
    proposal.hold = HoldDirective::RequiredEvidenceLost;
    proposal.narrative = {"faulting", reason};
    proposal.fault = reason;
    return proposal;
  }
};

// What a handler does with the hold engine's outcome for the tick it proposed in: it may move
// on (a release means the stop dwell is over), and may revise what it said or fault. The
// narrative is revised in place in the handler's proposal (`apply_settlements`), so what a tick
// narrates always comes from one place.
struct Settlement
{
  std::optional<Narrative> narrative;
  const char * fault{nullptr};
};

template<typename Evidence>
class RuleHandler
{
public:
  virtual ~RuleHandler() = default;
  // The handler kind ID in the task definition (`uamc::task::handler_kind`).
  virtual const char * id() const = 0;
  virtual HandlerKind kind() const = 0;
  virtual Proposal propose(const HandlerInput & input, const Evidence & evidence) = 0;
  // Called after the hold engine has run on the arbitrated directive.
  virtual Settlement settle(
    const HandlerInput & /*input*/, const Evidence & /*evidence*/, const TaskDecision & /*outcome*/)
  {
    return {};
  }
  // Finished: remove it from the stack. The `TaskRunner` then activates the next handler of the task.
  virtual bool done() const = 0;
};

// The live handlers of a run, in activation order (the arbiter breaks ties by this order). A
// handler is added when its feature comes into range and removed once it is done.
template<typename Evidence>
class HandlerStack
{
public:
  using Handler = RuleHandler<Evidence>;

  void add(std::unique_ptr<Handler> handler) {handlers_.push_back(std::move(handler));}
  void clear() {handlers_.clear();}
  bool empty() const {return handlers_.empty();}
  std::size_t size() const {return handlers_.size();}
  Handler & at(std::size_t index) {return *handlers_.at(index);}
  const Handler & at(std::size_t index) const {return *handlers_.at(index);}

  // The first live handler of type `T`, or null: a handler of one concrete kind may be any of the
  // live ones (a route task's signal and crosswalk are live together).
  template<typename T>
  const T * find() const
  {
    for (const auto & handler : handlers_) {
      if (const auto * found = dynamic_cast<const T *>(handler.get())) {return found;}
    }
    return nullptr;
  }

  std::vector<Proposal> propose(const HandlerInput & input, const Evidence & evidence)
  {
    std::vector<Proposal> proposals;
    proposals.reserve(handlers_.size());
    for (auto & handler : handlers_) {
      proposals.push_back(handler->propose(input, evidence));
    }
    return proposals;
  }

  // One settlement per handler, in stack order; also stamps each proposal's `done`.
  std::vector<Settlement> settle(
    const HandlerInput & input, const Evidence & evidence, const TaskDecision & outcome,
    std::vector<Proposal> & proposals)
  {
    std::vector<Settlement> settlements;
    settlements.reserve(handlers_.size());
    for (std::size_t i = 0; i < handlers_.size(); ++i) {
      settlements.push_back(handlers_[i]->settle(input, evidence, outcome));
      if (i < proposals.size()) {
        proposals[i].done = handlers_[i]->done();
      }
    }
    return settlements;
  }

  // Drops finished handlers; returns how many.
  std::size_t prune()
  {
    const auto before = handlers_.size();
    handlers_.erase(
      std::remove_if(handlers_.begin(), handlers_.end(),
      [](const std::unique_ptr<Handler> & handler) {return handler->done();}),
      handlers_.end());
    return before - handlers_.size();
  }

private:
  std::vector<std::unique_ptr<Handler>> handlers_;
};
}  // namespace uamc

#endif  // UAMC_MISSION__RULE_HANDLER_HPP_
