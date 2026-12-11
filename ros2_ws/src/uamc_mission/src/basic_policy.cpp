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

BasicPolicy::BasicPolicy(BasicLimits limits, std::vector<std::string> handler_kinds)
: run_(limits), task_(limits.standstill_speed_mps, limits.standstill_dwell_s),
  script_(std::move(handler_kinds))
{
  BasicRunState probe(limits);
  if (script_.empty()) {
    throw std::invalid_argument("The Basic course has no rule handlers");
  }
  phase_owner_.assign(static_cast<std::size_t>(BasicPhase::Fault) + 1, "run");
  for (const auto & kind : script_) {
    const auto handler = make_basic_handler(kind, probe);
    if (!handler) {
      throw std::invalid_argument("Unknown Basic rule handler kind: " + kind);
    }
    for (std::size_t phase = 0; phase < phase_owner_.size(); ++phase) {
      if (handler->owns(static_cast<BasicPhase>(phase))) {
        phase_owner_[phase] = handler->id();
      }
    }
  }
}

void BasicPolicy::observe_motion(std::optional<MeasuredMotion> motion, bool continuous)
{
  task_.observe_motion(motion, continuous);
}

void BasicPolicy::mark_fault(const char * reason)
{
  run_.phase = BasicPhase::Fault;
  run_.bypass_progress_m.reset();
  fault_reason_ = reason;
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

  Narrative narrative = arbiter.narrative;
  if (handlers_live) {
    const HandlerInput input{now_ns, hold_before, std::nullopt};
    const auto settlements = stack_.settle(input, evidence, outcome, arbiter.proposals);
    for (std::size_t i = 0; i < settlements.size(); ++i) {
      const auto & settlement = settlements[i];
      if (settlement.fault) {
        mark_fault(settlement.fault);
        narrative = {"faulting", settlement.fault};
      } else if (settlement.narrative && arbiter.proposals[i].handler == arbiter.narrator) {
        narrative = *settlement.narrative;
      }
    }
    stack_.prune();
  }
  arbiter.narrative = narrative;
  return {
    outcome, run_.phase, narrative.activity, narrative.reason, run_.bypass_progress_m,
    phase_owner_[static_cast<std::size_t>(run_.phase)], std::move(arbiter)};
}

BasicDecision BasicPolicy::step(std::int64_t now_ns, const BasicEvidence & evidence)
{
  if (fault_reason_) {
    return fault(now_ns, evidence, fault_reason_);
  }
  if (!evidence.motion || !std::isfinite(evidence.motion->speed_mps) ||
    evidence.motion->speed_mps < 0.0 || !std::isfinite(evidence.progress_m) ||
    evidence.progress_m < run_.phase_start_m)
  {
    return fault(now_ns, evidence, "Required motion feedback lost");
  }
  if (!evidence.features_current || !finite_value(evidence.lane_steering_rad)) {
    return fault(now_ns, evidence, "Required camera course or lane evidence lost");
  }
  if (!evidence.scan_current) {
    return fault(now_ns, evidence, "Required course scan evidence lost");
  }

  // Activate the next handler of the course when the last one has handed on.
  if (stack_.empty()) {
    std::unique_ptr<BasicHandler> next;
    if (next_handler_ < script_.size()) {
      next = make_basic_handler(script_[next_handler_], run_);
    }
    if (!next || !next->owns(run_.phase)) {
      return fault(now_ns, evidence, "Invalid Basic course phase");
    }
    ++next_handler_;
    stack_.add(std::move(next));
  }

  const HandlerInput input{now_ns, task_.hold_started_ns(), std::nullopt};
  return run_tick(now_ns, evidence, stack_.propose(input, evidence), true);
}
}  // namespace uamc
