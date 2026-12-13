#pragma once

#include <string>
#include <vector>

namespace uamc::actuator_sweep
{

// Hard limits. Nothing a flag, a config file or a plan can say goes beyond these: the plan
// builder rejects the value, the runner re-checks every command before it is sent, and the
// numbers are compile-time constants on purpose.
/// Raw throttle command ceiling. The pre-v1 runs moved the car at 0.30-0.52; 0.45 is the plan's
/// agreed upper range (A6-phys safety rules). This is the one source of the number in C++: the
/// messages and the usage text print it, and a test checks that the Python fitter's copy
/// (actuator_fit.THROTTLE_CEILING) equals it.
constexpr double kThrottleCeiling = 0.45;
/// Reverse and brake are forbidden: a throttle below neutral is never sent, except in the
/// wheels-lifted reverse mode (kReverseThrottleFloor, see throttle_floor()).
constexpr double kThrottleFloor = 0.0;
/// Reverse mode only: the lowest throttle it may command.
constexpr double kReverseThrottleFloor = -0.5;
/// Reverse mode: the forward step at the end of the plan, for the wheel sign reference.
constexpr double kReverseForwardStep = 0.35;
constexpr double kSteerCeiling = 1.0;
/// The ESC needs about 3 s of neutral after power-up (docs/reference/camera-driver-and-esc-research.md
/// section 5), and the firmware holds neutral for 3 s at start.
constexpr double kMinArmingNeutralS = 3.0;
/// Telemetry stall limits: the IMU frame period is 20 ms, so 50 ms is the tightest useful limit.
constexpr double kMinStallMs = 50.0;
constexpr double kMaxStallMs = 200.0;
/// Speed cap: configurable lower only.
constexpr double kMaxSpeedCapMps = 1.0;
constexpr double kMinSpeedCapMps = 0.1;
constexpr double kMaxMotionCapS = 300.0;
/// A neutral gap lets the car stop and the encoder read zero before the next step.
constexpr double kMinGapS = 1.0;
constexpr double kMinHoldS = 1.0;
constexpr double kMaxHoldS = 10.0;
constexpr double kMaxStraightSteer = 0.5;
constexpr double kMaxBenchSteer = 0.5;
constexpr int kMaxSteps = 40;

enum class Mode { Bench, Throttle, Steer, Reverse };
/// Pause is never in a plan: the runner uses it to label the commands of an operator pause.
enum class Phase { Arming, Neutral, Step, Pause };

const char * mode_name(Mode mode);
const char * phase_name(Phase phase);

struct SweepConfig
{
  Mode mode{Mode::Throttle};

  // throttle mode: steps from start to stop in `throttle_step` increments, steering at
  // `straight_steer`.
  double throttle_start{0.20};
  double throttle_stop{kThrottleCeiling};
  double throttle_step{0.025};
  double straight_steer{0.0};

  // steer mode: `steer_points` values across [-steer_limit, steer_limit] (odd, includes 0) at
  // one throttle.
  double steer_throttle{0.30};
  int steer_points{9};
  double steer_limit{1.0};

  // bench mode (wheels lifted): the steering command magnitude, and the throttle cap of the
  // throttle steps (0.10, 0.15, ... up to the cap).
  double bench_steer{0.3};
  double bench_throttle_max{0.25};

  // reverse mode (wheels lifted): the largest reverse magnitude (steps 0.15, 0.25, 0.35, ...
  // up to it, never above kReverseThrottleFloor), and a forward 0.35 step at the end.
  double reverse_max{0.35};

  /// Seconds each step is held; zero means the mode's default (bench 3, reverse 3, throttle 2.5,
  /// steer 4).
  double hold_s{0.0};
  /// Neutral between steps (and before the first and after the last).
  double gap_s{2.0};
  double arming_neutral_s{kMinArmingNeutralS};
  /// How long after the link is up the telemetry may take to become usable before the run is
  /// abandoned without moving.
  double ready_timeout_s{10.0};
  double stall_ms{kMaxStallMs};
  double max_speed_mps{kMaxSpeedCapMps};
  double max_motion_s{120.0};

  /// Operator-paced schedule: before every step the run waits at neutral for the car to stand
  /// still, shows what comes next and waits for the operator to type n. The fixed neutral gaps
  /// of the plan then act as the minimum pause. The command line turns this on for throttle and
  /// steer; the library default is the fixed schedule.
  bool paced{false};
  /// A paused car that has not come to rest after this long ends the run.
  double standstill_timeout_s{10.0};
};

struct PlanItem
{
  Phase phase{Phase::Neutral};
  int step{-1};  // index of the step this item belongs to; -1 for arming
  double steer{0.0};
  double throttle{0.0};
  double duration_s{0.0};
  std::string label;
};

/// Throws std::invalid_argument naming the first bad value. Checks the hard limits, the
/// mode's own values and that the plan fits in max_motion_s.
void validate_config(const SweepConfig & config);

/// The command sequence, starting with the arming neutral. Validates the config first.
std::vector<PlanItem> build_plan(const SweepConfig & config);

/// Throws if any item breaks a hard limit (non-finite, throttle outside [min_throttle, 0.45], |steer| above
/// 1, a non-positive duration, a step before an arming item...). The runner calls this on
/// whatever plan it is given, so a plan from anywhere is checked the same way.
void validate_plan(const std::vector<PlanItem> & plan, double min_throttle = kThrottleFloor);

/// The lowest throttle a mode may command: 0 everywhere except the wheels-lifted reverse mode.
double throttle_floor(Mode mode);

/// The runner's send-time check: is `throttle` inside the mode's range [floor, 0.45]?
bool throttle_allowed(Mode mode, double throttle);

/// Seconds of the plan after the arming item (the motion time the cap applies to).
double motion_duration_s(const std::vector<PlanItem> & plan);

/// Default hold time of a mode.
double default_hold_s(Mode mode);

}  // namespace uamc::actuator_sweep
