#pragma once

#include <cstdint>
#include <optional>
#include <string>

namespace uamc::actuator_sweep
{

enum class AbortKind
{
  None,
  ImuStalled,
  WheelStalled,
  Overspeed,
  MotionTimeExceeded,
};

struct Abort
{
  AbortKind kind{AbortKind::None};
  std::string reason;
};

struct SafetyLimits
{
  int64_t stall_ns{200'000'000};
  double max_speed_mps{1.0};
  int64_t max_motion_ns{120'000'000'000};
};

/// The run's tripwires, kept free of I/O so each can be tested on its own. All times are host
/// steady-clock nanoseconds. Once an abort has been decided it stays decided: the first reason
/// wins and later calls return it again.
class SafetyMonitor
{
public:
  explicit SafetyMonitor(SafetyLimits limits) : limits_(limits) {}

  /// A usable IMU sample arrived (host receipt time).
  void on_imu(int64_t receipt_ns);
  /// A wheel speed sample arrived: signed speed in m/s along the car's forward axis. A speed whose
  /// magnitude is above the cap latches an abort at once, whatever the direction.
  void on_wheel(int64_t receipt_ns, double speed_mps);
  /// Motion starts (the cap on total motion time counts from here). Calling it while motion is
  /// already running does nothing; a fixed schedule calls it once and never ends it.
  void begin_motion(int64_t now_ns);
  /// Motion paused (operator pause at neutral): the time until the next begin_motion does not
  /// count towards the cap.
  void end_motion(int64_t now_ns);

  /// Both streams have delivered at least one sample (the stall rule only applies after that;
  /// before it the runner's ready timeout applies).
  bool streams_started() const { return imu_seen_ && wheel_seen_; }

  /// Evaluates the time-based rules at `now_ns` and returns the first abort decided so far.
  std::optional<Abort> check(int64_t now_ns);
  std::optional<Abort> aborted() const { return abort_; }

  int64_t last_imu_ns() const { return last_imu_ns_; }
  int64_t last_wheel_ns() const { return last_wheel_ns_; }
  /// True when a sample of each stream arrived within the stall limit.
  bool streams_fresh(int64_t now_ns) const;

private:
  void latch(AbortKind kind, std::string reason);

  SafetyLimits limits_;
  bool imu_seen_{false};
  bool wheel_seen_{false};
  int64_t last_imu_ns_{0};
  int64_t last_wheel_ns_{0};
  bool motion_active_{false};
  int64_t motion_start_ns_{0};
  int64_t motion_accumulated_ns_{0};
  std::optional<Abort> abort_;
};

}  // namespace uamc::actuator_sweep
