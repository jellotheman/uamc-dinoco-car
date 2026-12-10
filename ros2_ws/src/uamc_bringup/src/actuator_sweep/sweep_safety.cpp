#include "sweep_safety.hpp"

#include <cmath>
#include <cstdio>
#include <utility>

namespace uamc::actuator_sweep
{

void SafetyMonitor::latch(AbortKind kind, std::string reason)
{
  if (!abort_) {
    abort_ = Abort{kind, std::move(reason)};
  }
}

void SafetyMonitor::on_imu(int64_t receipt_ns)
{
  imu_seen_ = true;
  last_imu_ns_ = receipt_ns;
}

void SafetyMonitor::on_wheel(int64_t receipt_ns, double speed_mps)
{
  wheel_seen_ = true;
  last_wheel_ns_ = receipt_ns;
  // A speed that is not a number cannot be compared with the cap, so it is as bad as one above it.
  if (!std::isfinite(speed_mps) || std::fabs(speed_mps) > limits_.max_speed_mps) {
    char text[120];
    std::snprintf(
      text, sizeof(text), "wheel speed %.3f m/s is above the %.2f m/s cap", speed_mps,
      limits_.max_speed_mps);
    latch(AbortKind::Overspeed, text);
  }
}

void SafetyMonitor::begin_motion(int64_t now_ns)
{
  if (!motion_active_) {
    motion_active_ = true;
    motion_start_ns_ = now_ns;
  }
}

void SafetyMonitor::end_motion(int64_t now_ns)
{
  if (motion_active_) {
    motion_accumulated_ns_ += now_ns - motion_start_ns_;
    motion_active_ = false;
  }
}

bool SafetyMonitor::streams_fresh(int64_t now_ns) const
{
  return imu_seen_ && wheel_seen_ && now_ns - last_imu_ns_ <= limits_.stall_ns &&
         now_ns - last_wheel_ns_ <= limits_.stall_ns;
}

std::optional<Abort> SafetyMonitor::check(int64_t now_ns)
{
  if (abort_) {
    return abort_;
  }
  char text[140];
  if (imu_seen_ && now_ns - last_imu_ns_ > limits_.stall_ns) {
    std::snprintf(
      text, sizeof(text), "IMU telemetry stalled for %.0f ms (limit %.0f ms)",
      static_cast<double>(now_ns - last_imu_ns_) / 1e6, static_cast<double>(limits_.stall_ns) / 1e6);
    latch(AbortKind::ImuStalled, text);
  } else if (wheel_seen_ && now_ns - last_wheel_ns_ > limits_.stall_ns) {
    std::snprintf(
      text, sizeof(text), "wheel telemetry stalled for %.0f ms (limit %.0f ms)",
      static_cast<double>(now_ns - last_wheel_ns_) / 1e6,
      static_cast<double>(limits_.stall_ns) / 1e6);
    latch(AbortKind::WheelStalled, text);
  } else if (
    motion_accumulated_ns_ + (motion_active_ ? now_ns - motion_start_ns_ : 0) >
    limits_.max_motion_ns)
  {
    std::snprintf(
      text, sizeof(text), "motion time exceeded the %.0f s cap",
      static_cast<double>(limits_.max_motion_ns) / 1e9);
    latch(AbortKind::MotionTimeExceeded, text);
  }
  return abort_;
}

}  // namespace uamc::actuator_sweep
