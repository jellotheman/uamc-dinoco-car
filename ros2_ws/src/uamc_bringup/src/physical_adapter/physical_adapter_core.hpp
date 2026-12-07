#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include "actuator_calibration.hpp"

namespace uamc::physical_adapter
{

using SteadyClock = std::chrono::steady_clock;

class ActuatorSink
{
public:
  virtual ~ActuatorSink() = default;
  virtual bool is_ready() const = 0;
  // Host accepted the complete neutral frame, not a firmware acknowledgement.
  virtual bool neutral_written() const = 0;
  // Advances once per completely written frame; never for a queued or dropped frame.
  virtual uint64_t write_epoch() const = 0;
  virtual std::string status_error() const = 0;
  virtual bool submit(
    double steering, double throttle, SteadyClock::time_point deadline) = 0;
  virtual bool submit_neutral(SteadyClock::time_point deadline) = 0;
  virtual void invalidate() = 0;
};

struct PhysicalAdapterConfig
{
  std::string session_id;
  std::string backend_session_id;
  double max_speed{0.24};
  double max_steering{0.50};
  std::chrono::milliseconds command_timeout{150};
  std::chrono::milliseconds max_source_age{150};
  std::chrono::milliseconds future_tolerance{10};
  std::chrono::milliseconds clock_stall_timeout{150};
};

struct AuthorizedDriveInput
{
  std::string session_id;
  std::string arm_id;
  std::string run_id;
  std::string backend_session_id;
  uint64_t sequence{0};
  std::string frame_id;
  int32_t stamp_sec{0};
  uint32_t stamp_nanosec{0};
  double speed_mps{0.0};
  double steering_angle_rad{0.0};
};

struct AdapterBackendStatus
{
  std::string backend_session_id;
  bool ready{false};
  std::string reason;
};

class PhysicalAdapterCore
{
public:
  PhysicalAdapterCore(
    PhysicalAdapterConfig config,
    ActuatorCalibration calibration,
    ActuatorSink & sink);

  void on_authorized_drive(
    const AuthorizedDriveInput & msg,
    int64_t ros_now_ns,
    SteadyClock::time_point wall_now);

  AdapterBackendStatus tick(
    int64_t ros_now_ns,
    SteadyClock::time_point wall_now);

  bool needs_neutral_requalification() const {return needs_neutral_requalification_;}
  bool motion_active() const {return written_motion_budget_ || pending_budget_;}
  bool clock_reset() const {return clock_reset_;}
  uint64_t last_sequence() const {return sequence_;}
  const std::string & last_fault_reason() const {return last_fault_reason_;}

private:
  struct DecisionBudget
  {
    int64_t source_stamp_ns;
    SteadyClock::time_point deadline;
  };

  bool observe_and_check(int64_t ros_now_ns, SteadyClock::time_point wall_now);
  bool expired(const DecisionBudget & budget, int64_t ros_now_ns,
    SteadyClock::time_point wall_now) const;
  bool clock_healthy(int64_t ros_now_ns, SteadyClock::time_point wall_now) const;
  void fault_to_neutral(const std::string & reason);

  PhysicalAdapterConfig config_;
  ActuatorCalibration calibration_;
  ActuatorSink & sink_;

  uint64_t sequence_{0};
  bool needs_neutral_requalification_{true};
  // The queued renewal never replaces the budget of the last written motion.
  std::optional<DecisionBudget> written_motion_budget_;
  std::optional<DecisionBudget> pending_budget_;
  std::optional<DecisionBudget> neutral_budget_;
  uint64_t observed_write_epoch_{0};

  bool has_clock_sample_{false};
  bool clock_reset_{false};
  int64_t last_clock_ns_{0};
  SteadyClock::time_point last_clock_advanced_wall_{};

  std::string last_fault_reason_;
};

}  // namespace uamc::physical_adapter
