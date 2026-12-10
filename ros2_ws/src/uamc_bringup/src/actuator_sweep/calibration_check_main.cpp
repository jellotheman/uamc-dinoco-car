// calibration_check: loads an actuator calibration file with the same strict loader the physical
// adapter uses and, optionally, checks the operating caps against it. Prints one JSON object.
// Exit 0: valid (and caps fit); 1: rejected; 2: usage.
#include <cmath>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "actuator_calibration.hpp"
#include "sweep_profile.hpp"
#include "sweep_recorder.hpp"

namespace
{

int usage()
{
  std::cerr <<
    "usage: calibration_check FILE [--max-speed MPS] [--max-steering RAD | --profile PATH]\n"
    "  Loads FILE with the A2 adapter's loader. With --max-speed and a steering cap (given directly\n"
    "  or read from the profile's vehicle.max_steering_rad) it also runs validate_caps, which the\n"
    "  adapter does at start-up.\n";
  return 2;
}

bool number(const std::string & text, double & out)
{
  try {
    size_t used = 0;
    out = std::stod(text, &used);
    return used == text.size() && std::isfinite(out);
  } catch (const std::exception &) {
    return false;
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  using uamc::actuator_sweep::json_number;
  using uamc::actuator_sweep::json_string;
  std::vector<std::string> args(argv + 1, argv + argc);
  if (args.empty() || args[0].rfind("--", 0) == 0) {
    return usage();
  }
  const std::string file = args[0];
  double max_speed = 0.0;
  double max_steering = 0.0;
  bool have_speed = false;
  bool have_steering = false;
  std::string profile_path;
  for (size_t i = 1; i < args.size(); i += 2) {
    if (i + 1 >= args.size()) {
      return usage();
    }
    if (args[i] == "--max-speed" && number(args[i + 1], max_speed)) {
      have_speed = true;
    } else if (args[i] == "--max-steering" && number(args[i + 1], max_steering)) {
      have_steering = true;
    } else if (args[i] == "--profile") {
      profile_path = args[i + 1];
    } else {
      return usage();
    }
  }
  try {
    if (!profile_path.empty()) {
      max_steering = uamc::actuator_sweep::load_sweep_profile(profile_path).max_steering_rad;
      have_steering = true;
    }
    const auto calibration = uamc::physical_adapter::load_calibration_file(file);
    std::string caps = "null";
    if (have_speed || have_steering) {
      if (!have_speed || !have_steering) {
        std::cerr << "calibration_check: caps need both --max-speed and a steering cap\n";
        return 2;
      }
      calibration.validate_caps(max_speed, max_steering);
      caps = "{\"max_speed\":" + json_number(max_speed) + ",\"max_steering\":" +
        json_number(max_steering) + ",\"ok\":true}";
    }
    std::cout << "{\"valid\":true,\"version\":" << calibration.version
              << ",\"min_moving_speed\":" << json_number(calibration.min_moving_speed())
              << ",\"max_measured_speed\":" << json_number(calibration.max_measured_speed())
              << ",\"min_measured_steering\":" << json_number(calibration.min_measured_steering())
              << ",\"max_measured_steering\":" << json_number(calibration.max_measured_steering())
              << ",\"steering_deadband_rad\":" << json_number(calibration.steering.deadband)
              << ",\"throttle_deadband_mps\":" << json_number(calibration.throttle.deadband)
              << ",\"caps\":" << caps << "}\n";
    return 0;
  } catch (const std::exception & error) {
    std::cout << "{\"valid\":false,\"error\":" << json_string(error.what()) << "}\n";
    return 1;
  }
}
