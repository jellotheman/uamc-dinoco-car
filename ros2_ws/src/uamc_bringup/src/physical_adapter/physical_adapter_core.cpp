#include "physical_adapter_core.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace uamc::physical_adapter
{
namespace
{

constexpr double kEnvelopeEpsilon = 1e-6;

int64_t to_ns(std::chrono::milliseconds ms)
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(ms).count();
}

}  // namespace

PhysicalAdapterCore::PhysicalAdapterCore(
  PhysicalAdapterConfig config,
  ActuatorCalibration calibration,
  ActuatorSink & sink)
: config_(std::move(config)),
  calibration_(std::move(calibration)),
  sink_(sink)
{
  if (config_.session_id.empty() || config_.backend_session_id.empty()) {
    throw std::invalid_argument("session_id and backend_session_id must be non-empty");
  }
  if (!std::isfinite(config_.max_speed) || !(config_.max_speed > 0.0) ||
    !std::isfinite(config_.max_steering) ||
    !(config_.max_steering > 0.0 && config_.max_steering < 1.5))
  {
    throw std::invalid_argument("invalid motion envelope");
  }
  if (config_.command_timeout.count() <= 0 || config_.max_source_age.count() <= 0 ||
    config_.future_tolerance.count() < 0 || config_.clock_stall_timeout.count() <= 0)
  {
    throw std::invalid_argument("invalid timeout configuration");
  }

  calibration_.validate_caps(config_.max_speed, config_.max_steering);
}

bool PhysicalAdapterCore::observe_and_check(
  int64_t ros_now_ns, SteadyClock::time_point wall_now)
{
  const bool prior_stall = has_clock_sample_ &&
    wall_now - last_clock_advanced_wall_ >= config_.clock_stall_timeout;
  if (has_clock_sample_ && ros_now_ns < last_clock_ns_) {
    clock_reset_ = true;
  }
  if (!has_clock_sample_ || ros_now_ns > last_clock_ns_) {
    last_clock_advanced_wall_ = wall_now;
    has_clock_sample_ = true;
  }
  last_clock_ns_ = ros_now_ns;

  const bool clock_ok = clock_healthy(ros_now_ns, wall_now);
  if (prior_stall || !clock_ok || !sink_.is_ready()) {
    if (written_motion_budget_ || pending_budget_ || neutral_budget_ ||
      !needs_neutral_requalification_)
    {
      fault_to_neutral(
        prior_stall || !clock_ok ? "ROS clock reset or stalled" : "Serial transport unavailable");
    }
  } else {
    // Track frames that actually completed a host write: a merely queued
    // renewal must not erase the last written motion's budget.
    const uint64_t epoch = sink_.write_epoch();
    if (epoch != observed_write_epoch_) {
      observed_write_epoch_ = epoch;
      if (neutral_budget_) {
        neutral_budget_.reset();
        written_motion_budget_.reset();
        pending_budget_.reset();
        needs_neutral_requalification_ = false;
        last_fault_reason_.clear();
      } else if (pending_budget_) {
        written_motion_budget_ = pending_budget_;
        pending_budget_.reset();
      }
    }
    if (neutral_budget_) {
      if (expired(*neutral_budget_, ros_now_ns, wall_now)) {
        fault_to_neutral("Authorized neutral command expired before qualification");
      } else if (sink_.neutral_written()) {
        neutral_budget_.reset();
        written_motion_budget_.reset();
        pending_budget_.reset();
        needs_neutral_requalification_ = false;
        last_fault_reason_.clear();
      }
    }
    if (written_motion_budget_ && expired(*written_motion_budget_, ros_now_ns, wall_now)) {
      fault_to_neutral("Authorized drive command expired");
    } else if (!written_motion_budget_ && pending_budget_ &&
      expired(*pending_budget_, ros_now_ns, wall_now))
    {
      // The renewal is still unwritten; its expiry cannot extend the last
      // written motion, which is already covered above or absent.
      pending_budget_.reset();
    }
  }
  return clock_ok;
}

bool PhysicalAdapterCore::expired(
  const DecisionBudget & budget, int64_t ros_now_ns, SteadyClock::time_point wall_now) const
{
  const auto age = ros_now_ns - budget.source_stamp_ns;
  return wall_now >= budget.deadline || age >= to_ns(config_.max_source_age) ||
         age < -to_ns(config_.future_tolerance);
}

bool PhysicalAdapterCore::clock_healthy(
  int64_t ros_now_ns, SteadyClock::time_point wall_now) const
{
  return !clock_reset_ && has_clock_sample_ && ros_now_ns > 0 &&
         wall_now - last_clock_advanced_wall_ < config_.clock_stall_timeout;
}

void PhysicalAdapterCore::fault_to_neutral(const std::string & reason)
{
  last_fault_reason_ = reason;
  written_motion_budget_.reset();
  pending_budget_.reset();
  neutral_budget_.reset();
  needs_neutral_requalification_ = true;
  sink_.invalidate();
}

void PhysicalAdapterCore::on_authorized_drive(
  const AuthorizedDriveInput & msg,
  int64_t ros_now_ns,
  SteadyClock::time_point wall_now)
{
  if (msg.session_id != config_.session_id ||
    msg.backend_session_id != config_.backend_session_id || msg.sequence <= sequence_)
  {
    return;
  }

  sequence_ = msg.sequence;
  if (!observe_and_check(ros_now_ns, wall_now) || !sink_.is_ready()) {
    return;
  }
  if (msg.stamp_sec < 0 || msg.stamp_nanosec >= 1'000'000'000U) {
    fault_to_neutral("Malformed authorized drive timestamp");
    return;
  }

  const int64_t stamp_ns = int64_t{msg.stamp_sec} * 1'000'000'000 + msg.stamp_nanosec;
  const int64_t age_ns = ros_now_ns - stamp_ns;
  const int64_t max_age_ns = to_ns(config_.max_source_age);
  if (stamp_ns <= 0 || age_ns < -to_ns(config_.future_tolerance) || age_ns >= max_age_ns ||
    msg.frame_id != "base_link" ||
    !std::isfinite(msg.speed_mps) || !std::isfinite(msg.steering_angle_rad) ||
    msg.speed_mps < 0.0 || msg.speed_mps > config_.max_speed + kEnvelopeEpsilon ||
    std::abs(msg.steering_angle_rad) > config_.max_steering + kEnvelopeEpsilon ||
    (msg.speed_mps > 0.0 && (msg.arm_id.empty() || msg.run_id.empty())))
  {
    fault_to_neutral("Authorized drive command violated IF-ACTUATION contract");
    return;
  }

  // A pending stop cannot be replaced or renewed away by a drive command.
  if (neutral_budget_) {
    return;
  }
  const double clamped_speed = std::min(msg.speed_mps, config_.max_speed);
  const double clamped_steering = std::clamp(
    msg.steering_angle_rad, -config_.max_steering, config_.max_steering);
  const bool is_neutral_command = clamped_speed == 0.0 &&
    std::abs(clamped_steering) <= calibration_.steering.deadband;
  const auto deadline = std::min({
    wall_now + config_.command_timeout,
    wall_now + std::chrono::nanoseconds(max_age_ns - age_ns),
    last_clock_advanced_wall_ + config_.clock_stall_timeout});

  if (is_neutral_command) {
    if (!sink_.submit_neutral(deadline)) {
      fault_to_neutral("Serial transport rejected authorized neutral command");
      return;
    }
    neutral_budget_ = DecisionBudget{stamp_ns, deadline};
    return;
  }
  // A motion command while a stop is merely pending is inhibited, not fatal:
  // the queued neutral keeps its budget and the motion waits for a new decision.
  if (neutral_budget_) {
    return;
  }
  if (needs_neutral_requalification_) {
    if (last_fault_reason_.empty()) {
      fault_to_neutral("Non-neutral command rejected before neutral requalification");
    }
    return;
  }

  const auto mapped = calibration_.map_command(clamped_speed, clamped_steering);
  if (!sink_.submit(mapped.steering, mapped.throttle, deadline)) {
    fault_to_neutral("Serial transport rejected drive command");
    return;
  }
  pending_budget_ = DecisionBudget{stamp_ns, deadline};
  if (!written_motion_budget_) {
    // Until this renewal completes its host write, the last written motion's
    // budget stays in force; otherwise this is the first motion of the run.
    written_motion_budget_ = pending_budget_;
    pending_budget_.reset();
  }
}

AdapterBackendStatus PhysicalAdapterCore::tick(
  int64_t ros_now_ns,
  SteadyClock::time_point wall_now)
{
  const bool clock_ok = observe_and_check(ros_now_ns, wall_now);
  const bool transport_ok = sink_.is_ready();

  AdapterBackendStatus status;
  status.backend_session_id = config_.backend_session_id;
  status.ready = clock_ok && transport_ok;
  if (clock_reset_) {
    status.reason = "ROS clock reset requires a new session";
  } else if (!clock_ok) {
    status.reason = "Waiting for advancing ROS clock";
  } else if (!transport_ok) {
    const std::string err = sink_.status_error();
    status.reason = err.empty() ? "Waiting for ESP32 serial handshake" : err;
  } else {
    status.reason = "ESP32 legacy PWM link ready";
  }
  return status;
}

}  // namespace uamc::physical_adapter
