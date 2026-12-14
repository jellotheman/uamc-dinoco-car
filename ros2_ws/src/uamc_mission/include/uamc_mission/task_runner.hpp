#ifndef UAMC_MISSION__TASK_RUNNER_HPP_
#define UAMC_MISSION__TASK_RUNNER_HPP_

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "uamc_mission/arbiter.hpp"
#include "uamc_mission/route_cursor.hpp"
#include "uamc_mission/rule_handler.hpp"
#include "uamc_mission/task_policy.hpp"

namespace uamc
{
// The one tick loop every task runs (Qualification, Basic and the route tasks to come). It owns
// the task's handler sequence, the live handler stack, the arbiter and the hold engine
// (`TaskPolicy`). Each tick:
//   1. the live handlers propose (or, once the run has faulted, one "run" fault proposal does);
//   2. the arbiter combines the proposals;
//   3. a requested standstill restart resets the hold engine's dwell;
//   4. the hold engine decides travel, hold, finish or fault;
//   5. the handlers settle on that outcome, and their settlements are applied;
//   6. finished handlers are dropped and the next kind of the task's list is activated where the
//      last one stopped.
// A fault is final for the run: the first one (a handler's proposal or settlement, refused path
// ownership, an exhausted handler list, or evidence the task adapter found lost) latches, and
// every later tick is a "run" fault with that reason.
//
// The task adapter (the ROS side) only collects its task's evidence; it never arbitrates,
// settles or sequences.
template<typename Evidence>
class TaskRunner
{
public:
  using Handler = RuleHandler<Evidence>;
  // Makes the handler of one kind ID for entry `step` of the task's list, starting at along-track
  // position `start_m`. Null for a kind this task's handlers do not include. `step` lets a list
  // that names a kind more than once (a route task's crosswalks) bind each entry to its own feature.
  using Factory = std::function<std::unique_ptr<Handler>(
        std::string_view kind, double start_m, std::size_t step)>;

  struct Tick
  {
    TaskDecision outcome;
    // Every proposal of the tick and the arbiter's choice, settlements applied.
    ArbiterResult arbiter;
    // Non-null once the run has faulted (this tick or before): the latched reason.
    const char * fault_reason;
  };

  // `title` names the task in refusals and in the exhausted-list fault ("Basic"). `script` is the
  // task definition's handler list, in activation order. `cruise_speed_mps` is the speed when no
  // handler caps it. `with_previous`, when given, has one flag per entry: an entry flagged is
  // activated together with the one before it, so both are live (a route task's signal that holds
  // short of the crosswalk before its line, `route_sequence`). The first entry cannot be flagged.
  TaskRunner(
    std::string title, std::vector<std::string> script, Factory factory, double cruise_speed_mps,
    double standstill_speed_mps, double standstill_dwell_s, std::vector<bool> with_previous = {})
  : title_(std::move(title)), script_(std::move(script)), factory_(std::move(factory)),
    cruise_speed_mps_(cruise_speed_mps), task_(standstill_speed_mps, standstill_dwell_s),
    exhausted_reason_("The " + title_ + " handler list ended before the finish"),
    with_previous_(std::move(with_previous))
  {
    if (script_.empty()) {
      throw std::invalid_argument("The " + title_ + " task has no rule handlers");
    }
    if (!with_previous_.empty() &&
      (with_previous_.size() != script_.size() || with_previous_.front()))
    {
      throw std::invalid_argument("The " + title_ + " task's joined handlers do not match its list");
    }
    for (std::size_t step = 0; step < script_.size(); ++step) {
      if (!factory_(script_[step], 0.0, step)) {
        throw std::invalid_argument("Unknown " + title_ + " rule handler kind: " + script_[step]);
      }
    }
    activate_next(0.0);
  }
  TaskRunner(const TaskRunner &) = delete;
  TaskRunner & operator=(const TaskRunner &) = delete;

  // A constraint proposing across the sequence, never pruned, counted as sequence or settled.
  void add_standing(std::unique_ptr<RuleHandler<Evidence>> handler)
  {
    standing_.push_back(std::move(handler));
  }

  // Pass each accepted motion measurement (see `TaskPolicy::observe_motion`).
  void observe_motion(std::optional<MeasuredMotion> motion, bool continuous)
  {
    task_.observe_motion(motion, continuous);
  }

  const char * fault_reason() const {return fault_reason_;}

  // The first live handler: the one the sequence is at. Only valid while the run has not faulted.
  const Handler & live() const {return stack_.at(0);}

  // The live handler of concrete type `T`, searching every live handler; null when there is none
  // or the run has faulted (the handlers are then stale).
  template<typename T>
  const T * live_as() const
  {
    return fault_reason_ ? nullptr : stack_.template find<T>();
  }

  // One tick. `route` and `along_track_m` say where the run is (`HandlerInput`); a task whose
  // handlers track no progress passes neither. `lane_steering_rad` is the steering when no
  // handler owns or freezes the path. `evidence_fault`, when non-null, is the task adapter's
  // finding that required evidence is lost: the handlers are not asked, and the run faults with
  // that reason. `standing`, when given, is a constraint the task adapter proposes beside the live
  // handlers (S-16's lane obstacle). It joins the arbiter after them, so ties go to the handlers.
  Tick tick(
    std::int64_t now_ns, const std::optional<RouteCursor> & route, double along_track_m,
    const Evidence & evidence, const std::optional<MeasuredMotion> & motion,
    double lane_steering_rad, const char * evidence_fault = nullptr,
    const std::optional<Proposal> & standing = std::nullopt)
  {
    if (!fault_reason_ && evidence_fault) {
      fault_reason_ = evidence_fault;
    }
    const HandlerInput input{now_ns, task_.hold_started_ns(), route, along_track_m};
    const bool handlers_live = fault_reason_ == nullptr;
    auto proposals = handlers_live ? stack_.propose(input, evidence) :
      std::vector<Proposal>{Proposal::faulted("run", HandlerKind::Constraint, fault_reason_)};
    if (handlers_live) {
      for (auto & handler : standing_) {proposals.push_back(handler->propose(input, evidence));}
    }
    if (handlers_live && standing) {
      proposals.push_back(*standing);
    }
    for (const auto & proposal : proposals) {
      if (proposal.fault) {
        latch(proposal.fault);
        break;
      }
    }
    auto arbiter = arbitrate(std::move(proposals), cruise_speed_mps_, lane_steering_rad);
    if (!arbiter.error.empty()) {
      latch("Conflicting rule handler path ownership");
    }
    if (arbiter.restart_standstill) {
      task_.observe_motion(std::nullopt, false);
    }
    const auto outcome = task_.step(
      now_ns, {arbiter.hold, arbiter.speed_mps, arbiter.steering_rad}, motion);

    if (handlers_live) {
      const auto settlements = stack_.settle(input, evidence, outcome, arbiter.proposals);
      if (const auto * reason = apply_settlements(settlements, arbiter)) {
        latch(reason);
      }
      // The sequence: a handler that has handed on is replaced by the next of the task's list,
      // starting where the last one stopped.
      stack_.prune();
      if (!fault_reason_ && stack_.empty() && !activate_next(along_track_m)) {
        latch(exhausted_reason_.c_str());
      }
    }
    return {outcome, std::move(arbiter), fault_reason_};
  }

private:
  void latch(const char * reason)
  {
    fault_reason_ = fault_reason_ ? fault_reason_ : reason;
  }

  // The next kind of the task's list, and those joined to it, started at `start_m`. False when the
  // list is exhausted.
  bool activate_next(double start_m)
  {
    if (next_handler_ >= script_.size()) {
      return false;
    }
    do {
      stack_.add(factory_(script_[next_handler_], start_m, next_handler_));
      ++next_handler_;
    } while (next_handler_ < with_previous_.size() && with_previous_[next_handler_]);
    return true;
  }

  std::string title_;
  std::vector<std::string> script_;
  Factory factory_;
  double cruise_speed_mps_;
  TaskPolicy task_;
  // Owned here so the fault reason (a `const char *`, as every narrative is) outlives the tick.
  std::string exhausted_reason_;
  std::vector<bool> with_previous_;
  std::size_t next_handler_{0};
  HandlerStack<Evidence> stack_;
  std::vector<std::unique_ptr<RuleHandler<Evidence>>> standing_;
  const char * fault_reason_{nullptr};
};
}  // namespace uamc

#endif  // UAMC_MISSION__TASK_RUNNER_HPP_
