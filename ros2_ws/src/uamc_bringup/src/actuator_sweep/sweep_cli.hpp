#pragma once

#include <string>
#include <vector>

#include "sweep_plan.hpp"
#include "sweep_runner.hpp"

namespace uamc::actuator_sweep
{

struct CliArgs
{
  bool help{false};
  /// Non-empty when the command line is unusable; the message names the problem.
  std::string error;
  SweepConfig config;
  std::string profile_path;
  std::string device;          // empty: the profile's serial.esp32
  std::string out_path;
  std::string note;
  std::chrono::milliseconds handshake_timeout{5000};
};

std::string usage_text();

/// Parses `actuator_sweep MODE [options]`. Strict: an option that does not belong to the mode,
/// a repeated option, a value that is not a whole finite number and a missing value are errors.
/// The hard limits are enforced later by validate_config; this only reads the words.
/// `default_profile` is used when --profile is absent. `utc_stamp` names the default recording.
CliArgs parse_cli(
  const std::vector<std::string> & args, const std::string & default_profile,
  const std::string & utc_stamp);

}  // namespace uamc::actuator_sweep
