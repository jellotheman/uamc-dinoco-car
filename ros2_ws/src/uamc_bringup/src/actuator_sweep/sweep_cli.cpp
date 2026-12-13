#include "sweep_cli.hpp"

#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <sstream>

namespace uamc::actuator_sweep
{
namespace
{

bool parse_number(const std::string & text, double & out)
{
  if (text.empty()) {
    return false;
  }
  try {
    size_t used = 0;
    out = std::stod(text, &used);
    return used == text.size() && std::isfinite(out);
  } catch (const std::exception &) {
    return false;
  }
}

}  // namespace

std::string usage_text()
{
  std::string text =
    "usage: actuator_sweep MODE [options]\n"
    "\n"
    "Drives the car with small capped commands and records the encoder and gyro, for\n"
    "actuator_fit. It owns the ESP32 port (drive firmware): stop vehicle_link first. Never\n"
    "started by a launch file. It asks you to type 'go' before anything moves.\n"
    "\n"
    "MODE\n"
    "  bench      wheels lifted: steer -0.3, 0, +0.3, then throttle 0.10 .. cap, each held\n"
    "  throttle   on the ground, straight: throttle steps with neutral between (never below 0)\n"
    "  steer      on the ground, slow circles: steering steps across [-1, 1] at one throttle\n"
    "  reverse    WHEELS LIFTED ONLY: checks the ESC's brake/reverse behaviour with throttle\n"
    "             -0.15, neutral, -0.15, neutral, -0.25 ... -REVERSE_MAX, then forward 0.35.\n"
    "             The only mode that sends a negative throttle (never below -0.5)\n"
    "\n"
    "common options\n"
    "  --profile PATH          physical profile (default: the installed config)\n"
    "  --device PATH           ESP32 port (default: the profile's serial.esp32)\n"
    "  --out FILE              recording, JSON lines; never overwritten\n"
    "                          (default: actuator-sweep-MODE-<UTC time>.jsonl)\n"
    "  --note TEXT             surface, battery, anything that matters later; required for\n"
    "                          throttle and steer (it becomes calibration provenance)\n"
    "  --hold-s S              seconds per step (bench 3, reverse 3, throttle 2.5, steer 4; 1..10)\n"
    "  --gap-s S               neutral between steps (default 2, at least 1)\n"
    "  --arming-s S            neutral before the first move (default and minimum 3)\n"
    "  --ready-timeout-s S     give up without moving if telemetry is not ready (default 10)\n"
    "  --handshake-timeout-s S wait for the firmware banner (default 5)\n"
    "  --stall-ms MS           abort when IMU or wheel telemetry stalls (default 200; lower only,\n"
    "                          at least 50)\n"
    "  --max-speed MPS         abort above this wheel speed (default 1.0; lower only, at least 0.1)\n"
    "  --max-motion-s S        abort when motion lasts longer (default 120, at most 300)\n"
    "\n"
    "throttle options\n"
    "  --start T --stop T --step T   defaults 0.20 @CEILING@ 0.025; start above 0, stop at most @CEILING@\n"
    "  --straight-steer S            steering for straight driving (default 0, within +/-0.5)\n"
    "steer options\n"
    "  --steer-throttle T      throttle of the circles (default 0.30, at most @CEILING@)\n"
    "  --steer-points N        odd count across the range, includes 0 (default 9)\n"
    "  --steer-limit L         largest steering magnitude (default 1.0)\n"
    "  --fixed-schedule        run the steps back to back (default: operator-paced, below)\n"
    "reverse options\n"
    "  --reverse-max T         largest reverse magnitude (default 0.35, at most 0.5)\n"
    "bench options\n"
    "  --bench-steer S         steering magnitude (default 0.3, at most 0.5)\n"
    "  --bench-throttle-max T  throttle cap of the bench steps (default 0.25, at most @CEILING@)\n"
    "\n"
    "Operator-paced schedule (throttle and steer, unless --fixed-schedule): after each step the\n"
    "car goes to neutral and the program waits for the encoder to show it standing still, says\n"
    "which step comes next, and waits. Reposition the car, then type n + Enter to run that step,\n"
    "or q + Enter to end the run. The distance each step went is printed. Bench and reverse are always fixed.\n"
    "\n"
    "Stops: during motion ANY input (a key and Enter, or just Enter), Ctrl-C, SIGTERM and end of\n"
    "input send neutral and exit at once, as do a telemetry stall, the speed cap and the motion\n"
    "time cap. While paused at neutral: n runs the next step, q, end of input or a signal ends\n"
    "the run, and a stall still ends it.\n"
    "Exit codes: 0 completed, 1 aborted, 2 usage error, 3 stopped by the operator,\n"
    "4 could not start (port, firmware or telemetry).\n";
  // The throttle ceiling is printed from the constant the plan builder enforces.
  char ceiling[16];
  std::snprintf(ceiling, sizeof(ceiling), "%.2f", kThrottleCeiling);
  for (size_t at = text.find("@CEILING@"); at != std::string::npos; at = text.find("@CEILING@", at)) {
    text.replace(at, 9, ceiling);
  }
  return text;
}

CliArgs parse_cli(
  const std::vector<std::string> & args, const std::string & default_profile,
  const std::string & utc_stamp)
{
  CliArgs cli;
  cli.profile_path = default_profile;
  auto fail = [&](const std::string & what) {
      cli.error = what;
      return cli;
    };

  if (args.empty()) {
    return fail("missing MODE (bench, throttle, steer or reverse)");
  }
  size_t index = 0;
  if (args[0] == "-h" || args[0] == "--help") {
    cli.help = true;
    return cli;
  }
  const std::string mode = args[index++];
  if (mode == "bench") {
    cli.config.mode = Mode::Bench;
  } else if (mode == "throttle") {
    cli.config.mode = Mode::Throttle;
  } else if (mode == "steer") {
    cli.config.mode = Mode::Steer;
  } else if (mode == "reverse") {
    cli.config.mode = Mode::Reverse;
  } else {
    return fail("unknown mode '" + mode + "' (bench, throttle, steer or reverse)");
  }

  const std::set<Mode> all_modes = {Mode::Bench, Mode::Throttle, Mode::Steer, Mode::Reverse};
  const std::map<std::string, std::set<Mode>> numeric = {
    {"--hold-s", all_modes},
    {"--gap-s", all_modes},
    {"--arming-s", all_modes},
    {"--ready-timeout-s", all_modes},
    {"--handshake-timeout-s", all_modes},
    {"--stall-ms", all_modes},
    {"--max-speed", all_modes},
    {"--max-motion-s", all_modes},
    {"--start", {Mode::Throttle}}, {"--stop", {Mode::Throttle}}, {"--step", {Mode::Throttle}},
    {"--straight-steer", {Mode::Throttle}},
    {"--steer-throttle", {Mode::Steer}}, {"--steer-points", {Mode::Steer}},
    {"--steer-limit", {Mode::Steer}},
    {"--bench-steer", {Mode::Bench}}, {"--bench-throttle-max", {Mode::Bench}},
    {"--reverse-max", {Mode::Reverse}}};
  const std::set<std::string> text_options = {"--profile", "--device", "--out", "--note"};

  std::set<std::string> seen;
  bool fixed_schedule = false;
  for (; index < args.size(); ++index) {
    const std::string & name = args[index];
    if (name == "-h" || name == "--help") {
      cli.help = true;
      return cli;
    }
    if (name == "--fixed-schedule") {
      if (cli.config.mode == Mode::Bench || cli.config.mode == Mode::Reverse) {
        return fail(std::string(mode) + " always runs its fixed schedule; --fixed-schedule does not apply");
      }
      if (!seen.insert(name).second) {
        return fail("option --fixed-schedule given twice");
      }
      fixed_schedule = true;
      continue;
    }
    const bool is_text = text_options.count(name) > 0;
    const auto numeric_it = numeric.find(name);
    if (!is_text && numeric_it == numeric.end()) {
      return fail("unknown option '" + name + "'");
    }
    if (numeric_it != numeric.end() && numeric_it->second.count(cli.config.mode) == 0) {
      return fail("option " + name + " does not belong to mode " + mode);
    }
    if (!seen.insert(name).second) {
      return fail("option " + name + " given twice");
    }
    if (index + 1 >= args.size()) {
      return fail("option " + name + " needs a value");
    }
    const std::string & value = args[++index];
    if (is_text) {
      if (value.empty()) {
        return fail("option " + name + " needs a non-empty value");
      }
      if (name == "--profile") {cli.profile_path = value;}
      else if (name == "--device") {cli.device = value;}
      else if (name == "--out") {cli.out_path = value;}
      else {cli.note = value;}
      continue;
    }
    double number = 0.0;
    if (!parse_number(value, number)) {
      return fail("option " + name + " needs a finite number, got '" + value + "'");
    }
    SweepConfig & c = cli.config;
    if (name == "--hold-s") {c.hold_s = number;}
    else if (name == "--gap-s") {c.gap_s = number;}
    else if (name == "--arming-s") {c.arming_neutral_s = number;}
    else if (name == "--ready-timeout-s") {c.ready_timeout_s = number;}
    else if (name == "--handshake-timeout-s") {
      if (number <= 0.0 || number > 30.0) {
        return fail("--handshake-timeout-s must be in (0, 30]");
      }
      cli.handshake_timeout = std::chrono::milliseconds(static_cast<int>(number * 1000.0));
    }
    else if (name == "--stall-ms") {c.stall_ms = number;}
    else if (name == "--max-speed") {c.max_speed_mps = number;}
    else if (name == "--max-motion-s") {c.max_motion_s = number;}
    else if (name == "--start") {c.throttle_start = number;}
    else if (name == "--stop") {c.throttle_stop = number;}
    else if (name == "--step") {c.throttle_step = number;}
    else if (name == "--straight-steer") {c.straight_steer = number;}
    else if (name == "--steer-throttle") {c.steer_throttle = number;}
    else if (name == "--steer-points") {
      if (number != std::floor(number) || std::fabs(number) > 1000.0) {
        return fail("--steer-points needs a whole number");
      }
      c.steer_points = static_cast<int>(number);
    }
    else if (name == "--steer-limit") {c.steer_limit = number;}
    else if (name == "--bench-steer") {c.bench_steer = number;}
    else if (name == "--bench-throttle-max") {c.bench_throttle_max = number;}
    else if (name == "--reverse-max") {c.reverse_max = number;}
  }

  const bool lifted = cli.config.mode == Mode::Bench || cli.config.mode == Mode::Reverse;
  cli.config.paced = !lifted && !fixed_schedule;
  if (!lifted && cli.note.size() < 8) {
    return fail("--note is required for throttle and steer (surface, battery, ...; at least 8 characters)");
  }
  if (lifted && cli.note.empty()) {
    cli.note = std::string(mode) + " check, wheels lifted";
  }
  if (cli.out_path.empty()) {
    cli.out_path = std::string("actuator-sweep-") + mode_name(cli.config.mode) + "-" + utc_stamp + ".jsonl";
  }
  return cli;
}

}  // namespace uamc::actuator_sweep
