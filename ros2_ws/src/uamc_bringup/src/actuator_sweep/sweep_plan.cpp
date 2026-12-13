#include "sweep_plan.hpp"

#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace uamc::actuator_sweep
{
namespace
{

[[noreturn]] void fail(const std::string & what)
{
  throw std::invalid_argument(what);
}

void require_finite(double value, const char * name)
{
  if (!std::isfinite(value)) {
    fail(std::string(name) + " must be a finite number");
  }
}

std::string format(const char * text, double value)
{
  char buffer[160];
  std::snprintf(buffer, sizeof(buffer), text, value);
  return buffer;
}

// A throttle or steering value as a step label, e.g. "throttle 0.275".
std::string value_label(const char * name, double value)
{
  return format((std::string(name) + " %.3f").c_str(), value);
}

double effective_hold(const SweepConfig & config)
{
  return config.hold_s > 0.0 ? config.hold_s : default_hold_s(config.mode);
}

PlanItem step_item(int index, double steer, double throttle, double hold_s, const char * what)
{
  PlanItem item;
  item.phase = Phase::Step;
  item.step = index;
  item.steer = steer;
  item.throttle = throttle;
  item.duration_s = hold_s;
  item.label = std::string(what);
  return item;
}

struct StepValue
{
  double steer;
  double throttle;
  std::string what;
};

std::vector<StepValue> step_values(const SweepConfig & config)
{
  std::vector<StepValue> values;
  switch (config.mode) {
    case Mode::Throttle: {
        const double span = config.throttle_stop - config.throttle_start;
        const int count = static_cast<int>(std::floor(span / config.throttle_step + 1e-9)) + 1;
        for (int i = 0; i < count; ++i) {
          const double throttle = config.throttle_start + config.throttle_step * i;
          values.push_back(
            {config.straight_steer, throttle, value_label("throttle", throttle)});
        }
        break;
      }
    case Mode::Steer: {
        const int half = (config.steer_points - 1) / 2;
        for (int i = -half; i <= half; ++i) {
          const double steer = config.steer_limit * i / half;
          values.push_back({steer, config.steer_throttle, value_label("steer", steer)});
        }
        break;
      }
    case Mode::Reverse: {
        // Brake attempt, reverse attempt (the same -0.15 again after a neutral), then deeper
        // reverse steps, then forward for the sign reference. A neutral item follows every step.
        std::vector<double> levels;
        for (int i = 0; 0.15 + 0.10 * i <= config.reverse_max + 1e-9; ++i) {
          levels.push_back(std::round((0.15 + 0.10 * i) * 1000.0) / 1000.0);
        }
        if (levels.empty() || config.reverse_max > levels.back() + 1e-9) {
          levels.push_back(config.reverse_max);
        }
        levels.insert(levels.begin(), levels.front());
        for (const double level : levels) {
          values.push_back({0.0, -level, value_label("throttle", -level) + " (watch the rear wheels)"});
          values.push_back({0.0, 0.0, "neutral"});
        }
        values.push_back({0.0, kReverseForwardStep, value_label("throttle", kReverseForwardStep) + " (forward, for the wheel sign)"});
        values.push_back({0.0, 0.0, "neutral"});
        break;
      }
    case Mode::Bench: {
        for (const double steer : {-config.bench_steer, 0.0, config.bench_steer}) {
          values.push_back({steer, 0.0, value_label("steer", steer) + ", throttle 0 (watch the front wheels)"});
        }
        // Throttle steps 0.10, 0.15, ... up to the cap; a cap under 0.10 gives just the cap.
        std::vector<double> levels;
        for (int i = 0; 0.10 + 0.05 * i <= config.bench_throttle_max + 1e-9; ++i) {
          // Rounded: 0.10 + 0.05 * 7 is 0.45000000000000007, which the 0.45 ceiling refuses.
          levels.push_back(std::round((0.10 + 0.05 * i) * 1000.0) / 1000.0);
        }
        if (levels.empty()) {
          levels.push_back(config.bench_throttle_max);
        }
        for (const double throttle : levels) {
          values.push_back(
            {0.0, throttle, value_label("throttle", throttle) + " (watch the rear wheels)"});
        }
        break;
      }
  }
  return values;
}

std::vector<PlanItem> make_plan(const SweepConfig & config)
{
  const double hold = effective_hold(config);
  std::vector<PlanItem> plan;
  PlanItem arming;
  arming.phase = Phase::Arming;
  arming.step = -1;
  arming.duration_s = config.arming_neutral_s;
  arming.label = "arming neutral";
  plan.push_back(arming);

  const std::vector<StepValue> values = step_values(config);
  for (size_t i = 0; i < values.size(); ++i) {
    const int index = static_cast<int>(i);
    // The neutral before a step already points the wheels where the step will, so the servo has
    // settled when the throttle starts.
    PlanItem gap;
    gap.phase = Phase::Neutral;
    gap.step = index;
    gap.steer = values[i].steer;
    gap.duration_s = config.gap_s;
    gap.label = "neutral before step " + std::to_string(index + 1);
    plan.push_back(gap);
    plan.push_back(step_item(index, values[i].steer, values[i].throttle, hold, values[i].what.c_str()));
  }
  PlanItem last;
  last.phase = Phase::Neutral;
  last.step = static_cast<int>(values.size());
  last.steer = values.empty() ? 0.0 : values.back().steer;
  last.duration_s = config.gap_s;
  last.label = "final neutral";
  plan.push_back(last);
  return plan;
}

}  // namespace

const char * mode_name(Mode mode)
{
  switch (mode) {
    case Mode::Bench: return "bench";
    case Mode::Throttle: return "throttle";
    case Mode::Steer: return "steer";
    case Mode::Reverse: return "reverse";
  }
  return "?";
}

const char * phase_name(Phase phase)
{
  switch (phase) {
    case Phase::Arming: return "arming";
    case Phase::Neutral: return "neutral";
    case Phase::Step: return "step";
    case Phase::Pause: return "pause";
  }
  return "?";
}

double default_hold_s(Mode mode)
{
  switch (mode) {
    case Mode::Bench: return 3.0;
    case Mode::Reverse: return 3.0;
    case Mode::Throttle: return 2.5;
    case Mode::Steer: return 4.0;
  }
  return 2.5;
}

void validate_config(const SweepConfig & config)
{
  for (const auto & [name, value] : {
      std::pair<const char *, double>{"throttle_start", config.throttle_start},
      {"throttle_stop", config.throttle_stop}, {"throttle_step", config.throttle_step},
      {"straight_steer", config.straight_steer}, {"steer_throttle", config.steer_throttle},
      {"steer_limit", config.steer_limit}, {"bench_steer", config.bench_steer},
      {"bench_throttle_max", config.bench_throttle_max}, {"reverse_max", config.reverse_max},
      {"hold_s", config.hold_s},
      {"gap_s", config.gap_s}, {"arming_neutral_s", config.arming_neutral_s},
      {"ready_timeout_s", config.ready_timeout_s}, {"stall_ms", config.stall_ms},
      {"max_speed_mps", config.max_speed_mps}, {"max_motion_s", config.max_motion_s},
      {"standstill_timeout_s", config.standstill_timeout_s}})
  {
    require_finite(value, name);
  }

  if (config.arming_neutral_s < kMinArmingNeutralS) {
    fail(format("arming neutral must be at least %.1f s (the ESC arms on neutral)", kMinArmingNeutralS));
  }
  if (config.stall_ms < kMinStallMs || config.stall_ms > kMaxStallMs) {
    fail(format("stall limit can only be lowered, to at least %.0f ms (default and maximum 200 ms)", kMinStallMs));
  }
  if (config.max_speed_mps < kMinSpeedCapMps || config.max_speed_mps > kMaxSpeedCapMps) {
    fail(format("speed cap must be in [0.1, 1.0] m/s: it can only be lowered from %.1f", kMaxSpeedCapMps));
  }
  if (config.standstill_timeout_s < 1.0 || config.standstill_timeout_s > 60.0) {
    fail("standstill timeout must be in [1, 60] s");
  }
  if (config.max_motion_s <= 0.0 || config.max_motion_s > kMaxMotionCapS) {
    fail(format("motion time cap must be in (0, %.0f] s", kMaxMotionCapS));
  }
  if (config.gap_s < kMinGapS) {
    fail(format("neutral gap must be at least %.1f s so the car stops between steps", kMinGapS));
  }
  if (config.ready_timeout_s <= 0.0) {
    fail("ready timeout must be positive");
  }
  const double hold = effective_hold(config);
  if (hold < kMinHoldS || hold > kMaxHoldS) {
    fail("hold time must be in [1, 10] s");
  }
  if (std::fabs(config.straight_steer) > kMaxStraightSteer) {
    fail("straight steering must be within +/-0.5");
  }

  switch (config.mode) {
    case Mode::Throttle:
      if (config.throttle_start <= 0.0) {
        fail("throttle start must be above 0: a step at 0 is neutral, and below 0 is reverse");
      }
      if (config.throttle_stop > kThrottleCeiling) {
        fail(format("throttle stop above the %.2f ceiling", kThrottleCeiling));
      }
      if (config.throttle_stop < config.throttle_start) {
        fail("throttle stop must not be below the start");
      }
      if (config.throttle_step < 0.01) {
        fail("throttle step must be at least 0.01");
      }
      if (std::floor((config.throttle_stop - config.throttle_start) / config.throttle_step + 1e-9) + 1 > kMaxSteps) {
        fail("too many throttle steps (at most 40)");
      }
      break;
    case Mode::Steer:
      if (config.steer_throttle <= 0.0 || config.steer_throttle > kThrottleCeiling) {
        fail(format("steer throttle must be in (0, %.2f]", kThrottleCeiling));
      }
      if (config.steer_points < 3 || config.steer_points > 41 || config.steer_points % 2 == 0) {
        fail("steer points must be an odd number in [3, 41] so that 0 is one of them");
      }
      if (config.steer_limit <= 0.0 || config.steer_limit > kSteerCeiling) {
        fail("steer limit must be in (0, 1]");
      }
      break;
    case Mode::Bench:
      if (config.bench_steer <= 0.0 || config.bench_steer > kMaxBenchSteer) {
        fail("bench steering must be in (0, 0.5]");
      }
      if (config.bench_throttle_max <= 0.0 || config.bench_throttle_max > kThrottleCeiling) {
        fail(format("bench throttle cap must be in (0, %.2f]", kThrottleCeiling));
      }
      break;
    case Mode::Reverse:
      if (config.reverse_max <= 0.0 || config.reverse_max > -kReverseThrottleFloor) {
        fail(format("reverse max must be in (0, %.2f]", -kReverseThrottleFloor));
      }
      break;
  }

  // The plan must fit its own time cap with room to spare; the runner enforces the cap too.
  const double motion = motion_duration_s(make_plan(config));
  if (motion > 0.9 * config.max_motion_s) {
    fail(
      format("the plan takes %.0f s of motion, over 90% of the motion time cap", motion) +
      format(" (%.0f s): shorten the steps or raise --max-motion-s", config.max_motion_s));
  }
}

std::vector<PlanItem> build_plan(const SweepConfig & config)
{
  validate_config(config);
  return make_plan(config);
}

double throttle_floor(Mode mode)
{
  return mode == Mode::Reverse ? kReverseThrottleFloor : kThrottleFloor;
}

bool throttle_allowed(Mode mode, double throttle)
{
  return throttle >= throttle_floor(mode) && throttle <= kThrottleCeiling;
}

void validate_plan(const std::vector<PlanItem> & plan, double min_throttle)
{
  if (plan.size() < 2 || plan.front().phase != Phase::Arming) {
    fail("a plan starts with an arming item and has something after it");
  }
  for (size_t i = 0; i < plan.size(); ++i) {
    const PlanItem & item = plan[i];
    if (!std::isfinite(item.steer) || !std::isfinite(item.throttle) ||
      !std::isfinite(item.duration_s))
    {
      fail("plan values must be finite");
    }
    if (item.throttle < min_throttle || item.throttle > kThrottleCeiling) {
      fail(format(
        ("plan throttle outside [" + format("%.2f", min_throttle) + ", " +
        format("%.2f", kThrottleCeiling) +
        "]: %.3f (reverse and brake are forbidden outside the reverse mode)").c_str(), item.throttle));
    }
    if (std::fabs(item.steer) > kSteerCeiling) {
      fail(format(
        ("plan steering outside [-" + format("%.0f", kSteerCeiling) + ", " +
        format("%.0f", kSteerCeiling) + "]: %.3f").c_str(), item.steer));
    }
    if (item.duration_s <= 0.0) {
      fail("every plan item needs a positive duration");
    }
    if (item.phase != Phase::Step && item.throttle != 0.0) {
      fail("only a step may carry throttle");
    }
    if (item.phase == Phase::Arming && i != 0) {
      fail("only the first item is the arming neutral");
    }
    if (item.phase == Phase::Arming && item.duration_s < kMinArmingNeutralS) {
      fail(format("arming neutral shorter than %.1f s", kMinArmingNeutralS));
    }
  }
}

double motion_duration_s(const std::vector<PlanItem> & plan)
{
  double total = 0.0;
  for (const PlanItem & item : plan) {
    if (item.phase != Phase::Arming) {
      total += item.duration_s;
    }
  }
  return total;
}

}  // namespace uamc::actuator_sweep
