#include "uamc_mission/basic_policy.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

#include "uamc_mission/basic_handlers.hpp"

namespace uamc
{
namespace
{
bool finite_value(std::optional<double> value)
{
  return value && std::isfinite(*value);
}
}  // namespace

const char * basic_phase_name(BasicPhase phase)
{
  switch (phase) {
    case BasicPhase::ApproachStop: return "APPROACH_STOP";
    case BasicPhase::StopIntersection: return "STOP_INTERSECTION";
    case BasicPhase::ApproachCrosswalk: return "APPROACH_CROSSWALK";
    case BasicPhase::YieldCrosswalk: return "YIELD_CROSSWALK";
    case BasicPhase::ApproachObstruction: return "APPROACH_OBSTRUCTION";
    case BasicPhase::WaitBypass: return "WAIT_BYPASS";
    case BasicPhase::Bypass: return "BYPASS";
    case BasicPhase::VerifyLaneReturn: return "VERIFY_LANE_RETURN";
    case BasicPhase::ApproachFinish: return "APPROACH_FINISH";
    case BasicPhase::StopAtFinish: return "STOP_AT_FINISH";
    case BasicPhase::Fault: return "FAULT";
  }
  return "";
}

FinishStatus finish_status(
  const BasicDecision & decision, const BasicEvidence & evidence, const BasicLimits & limits)
{
  const bool holding = decision.task.state != TaskState::Travel;
  if (decision.phase != BasicPhase::StopAtFinish || !holding) {
    return FinishStatus::NotReached;
  }
  if (decision.task.state == TaskState::Finish) {
    return FinishStatus::Proven;
  }
  const bool in_band = finite_value(evidence.finish_marker_m) &&
    *evidence.finish_marker_m >= limits.finish_marker_near_m &&
    *evidence.finish_marker_m <= limits.finish_marker_far_m;
  return in_band ? FinishStatus::InBand : FinishStatus::NotReached;
}

BasicPolicy::BasicPolicy(BasicLimits limits, std::vector<std::string> handler_kinds)
: run_(limits), task_(limits.standstill_speed_mps, limits.standstill_dwell_s),
  script_(std::move(handler_kinds))
{
  if (script_.empty()) {
    throw std::invalid_argument("The Basic course has no rule handlers");
  }
  for (const auto & kind : script_) {
    if (!make_basic_handler(kind, run_, 0.0)) {
      throw std::invalid_argument("Unknown Basic rule handler kind: " + kind);
    }
  }
  activate_next(0.0);
}

bool BasicPolicy::activate_next(double start_m)
{
  if (next_handler_ >= script_.size()) {
    return false;
  }
  stack_.add(make_basic_handler(script_[next_handler_++], run_, start_m));
  return true;
}

const BasicHandler & BasicPolicy::live() const
{
  return static_cast<const BasicHandler &>(stack_.at(0));
}

void BasicPolicy::observe_motion(std::optional<MeasuredMotion> motion, bool continuous)
{
  task_.observe_motion(motion, continuous);
}

void BasicPolicy::mark_fault(const char * reason)
{
  fault_reason_ = fault_reason_ ? fault_reason_ : reason;
}

BasicDecision BasicPolicy::fault(
  std::int64_t now_ns, const BasicEvidence & evidence, const char * reason)
{
  return run_tick(now_ns, evidence, {Proposal::faulted("run", HandlerKind::Constraint, reason)}, false);
}

BasicDecision BasicPolicy::run_tick(
  std::int64_t now_ns, const BasicEvidence & evidence, std::vector<Proposal> proposals,
  bool handlers_live)
{
  const auto hold_before = task_.hold_started_ns();
  // A fault is final for the run: the first one latches the phase and the reason.
  for (const auto & proposal : proposals) {
    if (proposal.fault) {
      mark_fault(proposal.fault);
      break;
    }
  }
  const double lane_steering =
    finite_value(evidence.lane_steering_rad) ? *evidence.lane_steering_rad : 0.0;
  auto arbiter = arbitrate(std::move(proposals), run_.limits.cruise_speed_mps, lane_steering);
  if (!arbiter.error.empty() && !fault_reason_) {
    mark_fault("Conflicting rule handler path ownership");
  }
  if (arbiter.restart_standstill) {
    task_.observe_motion(std::nullopt, false);
  }

  const auto outcome = task_.step(
    now_ns, {arbiter.hold, arbiter.speed_mps, arbiter.steering_rad}, evidence.motion);

  if (handlers_live) {
    const HandlerInput input{now_ns, hold_before, evidence.route,
      along_track(evidence.route, evidence.progress_m)};
    const auto settlements = stack_.settle(input, evidence, outcome, arbiter.proposals);
    if (const auto * reason = apply_settlements(settlements, arbiter)) {
      mark_fault(reason);
    }
    // The sequence: a handler that has handed on is replaced by the next of the task's list,
    // starting where the last one stopped.
    stack_.prune();
    if (!fault_reason_ && stack_.empty() && !activate_next(input.along_track_m)) {
      mark_fault("The Basic handler list ended before the finish");
    }
  }
  const bool faulted = fault_reason_ != nullptr;
  return {
    outcome, faulted ? BasicPhase::Fault : live().phase(), arbiter.narrative.activity,
    arbiter.narrative.reason, faulted ? "run" : live().id(), std::move(arbiter)};
}

BasicDecision BasicPolicy::step(std::int64_t now_ns, const BasicEvidence & evidence)
{
  if (fault_reason_) {
    return fault(now_ns, evidence, fault_reason_);
  }
  const double position = along_track(evidence.route, evidence.progress_m);
  if (!evidence.motion || !std::isfinite(evidence.motion->speed_mps) ||
    evidence.motion->speed_mps < 0.0 || !std::isfinite(position) ||
    position < live().phase_start_m())
  {
    return fault(now_ns, evidence, "Required motion feedback lost");
  }
  if (!evidence.features_current || !finite_value(evidence.lane_steering_rad)) {
    return fault(now_ns, evidence, "Required camera course or lane evidence lost");
  }
  if (!evidence.scan_current) {
    return fault(now_ns, evidence, "Required course scan evidence lost");
  }

  const HandlerInput input{now_ns, task_.hold_started_ns(), evidence.route, position};
  return run_tick(now_ns, evidence, stack_.propose(input, evidence), true);
}
}  // namespace uamc
