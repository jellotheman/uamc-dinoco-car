#pragma once

#include <chrono>
#include <csignal>
#include <iosfwd>
#include <string>
#include <vector>

#include "sweep_plan.hpp"
#include "sweep_profile.hpp"

namespace uamc::actuator_sweep
{

/// Process exit codes of actuator_sweep.
constexpr int kExitCompleted = 0;       // the whole plan ran and ended in neutral
constexpr int kExitAborted = 1;         // a safety rule or a link failure stopped the run
constexpr int kExitUsage = 2;           // bad arguments, profile or output file; nothing was opened
constexpr int kExitOperatorStop = 3;    // declined, Enter, Ctrl-C, SIGTERM or end of input
constexpr int kExitNotStarted = 4;      // the port, firmware or telemetry was not usable; no motion

struct RunOptions
{
  std::string device;         // the ESP32 port (the profile's serial.esp32 unless overridden)
  int baud{115200};
  std::string out_path;       // the recording (JSON lines); created exclusively
  std::string note;           // free text for the recording header (surface, battery, ...)
  std::string profile_path;   // recorded in the header
  std::vector<std::string> argv;
  std::chrono::milliseconds handshake_timeout{5000};
  /// How long the program waits for the typed confirmation before it gives up (neutral is sent
  /// meanwhile).
  std::chrono::seconds confirm_timeout{300};
};

struct RunIo
{
  int stdin_fd{0};           // read for the confirmation and for Enter/EOF during the run
  std::ostream * out{nullptr};
  std::ostream * err{nullptr};
  /// Set non-zero by a signal handler; checked every 10 ms.
  const volatile std::sig_atomic_t * stop_signal{nullptr};
};

struct RunResult
{
  int exit_code{kExitUsage};
  std::string reason;
  bool moved{false};   // a non-zero throttle was sent
};

/// Runs the plan against the car. It owns the ESP32 port exclusively and never involves
/// mission or authority. Whatever happens it ends by sending neutral and closing the port.
RunResult run_sweep(
  const SweepConfig & config, const std::vector<PlanItem> & plan, const SweepProfile & profile,
  const RunOptions & options, RunIo & io);

}  // namespace uamc::actuator_sweep
