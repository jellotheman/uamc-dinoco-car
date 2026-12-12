#include "uamc_mission/basic_policy.hpp"

#include <cmath>
#include <stdexcept>
#include <string_view>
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
: run_(limits),
  runner_("Basic", std::move(handler_kinds),
    [this](std::string_view kind, double start_m, std::size_t)
    -> std::unique_ptr<RuleHandler<BasicEvidence>> {
      return make_basic_handler(kind, run_, start_m);
    },
    limits.cruise_speed_mps, limits.standstill_speed_mps, limits.standstill_dwell_s)
{
}

const BasicHandler & BasicPolicy::live() const
{
  return static_cast<const BasicHandler &>(runner_.live());
}

void BasicPolicy::observe_motion(std::optional<MeasuredMotion> motion, bool continuous)
{
  runner_.observe_motion(motion, continuous);
}

const char * BasicPolicy::lost_evidence(const BasicEvidence & evidence, double position) const
{
  if (!evidence.motion || !std::isfinite(evidence.motion->speed_mps) ||
    evidence.motion->speed_mps < 0.0 || !std::isfinite(position) ||
    position < live().phase_start_m())
  {
    return "Required motion feedback lost";
  }
  if (!evidence.features_current || !finite_value(evidence.lane_steering_rad)) {
    return "Required camera course or lane evidence lost";
  }
  if (!evidence.scan_current) {
    return "Required course scan evidence lost";
  }
  return nullptr;
}

BasicDecision BasicPolicy::step(std::int64_t now_ns, const BasicEvidence & evidence)
{
  const double position = along_track(evidence.route, evidence.progress_m);
  const char * lost = runner_.fault_reason() ? nullptr : lost_evidence(evidence, position);
  const double lane_steering =
    finite_value(evidence.lane_steering_rad) ? *evidence.lane_steering_rad : 0.0;
  auto tick = runner_.tick(
    now_ns, evidence.route, position, evidence, evidence.motion, lane_steering, lost);
  const bool faulted = tick.fault_reason != nullptr;
  return {
    tick.outcome, faulted ? BasicPhase::Fault : live().phase(), tick.arbiter.narrative.activity,
    tick.arbiter.narrative.reason, faulted ? "run" : live().id(), std::move(tick.arbiter)};
}
}  // namespace uamc
