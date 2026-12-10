// actuator_sweep: supervised raw-command sweep of the car's steering and throttle (A6-phys T5).
// Not part of any launch file: it owns the ESP32 port itself and never involves mission or
// authority. See uamc_bringup/README.md, "Actuator sweep and calibration fit".
#include <signal.h>

#include <chrono>
#include <csignal>
#include <ctime>
#include <iostream>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"

#include "sweep_cli.hpp"
#include "sweep_profile.hpp"
#include "sweep_runner.hpp"

namespace
{

volatile std::sig_atomic_t g_stop_signal = 0;

void on_signal(int signal_number)
{
  g_stop_signal = signal_number;
}

void install_handlers()
{
  struct sigaction action {};
  action.sa_handler = on_signal;
  sigemptyset(&action.sa_mask);
  action.sa_flags = 0;  // no SA_RESTART: a signal ends the poll wait at once
  for (const int signal_number : {SIGINT, SIGTERM, SIGHUP, SIGQUIT}) {
    sigaction(signal_number, &action, nullptr);
  }
  signal(SIGPIPE, SIG_IGN);
}

std::string utc_stamp()
{
  const std::time_t now = std::time(nullptr);
  char text[32];
  std::strftime(text, sizeof(text), "%Y%m%dT%H%M%SZ", std::gmtime(&now));
  return text;
}

std::string default_profile()
{
  try {
    return ament_index_cpp::get_package_share_directory("uamc_bringup") +
           "/config/physical_vehicle.yaml";
  } catch (const std::exception &) {
    return "";
  }
}

}  // namespace

namespace
{

int run_program(int argc, char ** argv);

}  // namespace

int main(int argc, char ** argv)
{
  // run_sweep ends a run that throws in neutral; this is the net for everything around it (the
  // arguments, the profile, the plan), so that nothing leaves main as an uncaught exception.
  try {
    return run_program(argc, argv);
  } catch (const std::exception & error) {
    std::cerr << "actuator_sweep: unexpected error: " << error.what() << "\n";
  } catch (...) {
    std::cerr << "actuator_sweep: unexpected error\n";
  }
  return uamc::actuator_sweep::kExitAborted;
}

namespace
{

int run_program(int argc, char ** argv)
{
  using namespace uamc::actuator_sweep;
  const std::vector<std::string> args(argv + 1, argv + argc);
  CliArgs cli = parse_cli(args, default_profile(), utc_stamp());
  if (cli.help) {
    std::cout << usage_text();
    return kExitCompleted;
  }
  if (!cli.error.empty()) {
    std::cerr << "actuator_sweep: " << cli.error << "\n\n" << usage_text();
    return kExitUsage;
  }
  if (cli.profile_path.empty()) {
    std::cerr << "actuator_sweep: no profile: pass --profile PATH\n";
    return kExitUsage;
  }

  SweepProfile profile;
  std::vector<PlanItem> plan;
  try {
    profile = load_sweep_profile(cli.profile_path);
    plan = build_plan(cli.config);
  } catch (const std::exception & error) {
    std::cerr << "actuator_sweep: " << error.what() << "\n";
    return kExitUsage;
  }

  RunOptions options;
  options.device = cli.device.empty() ? profile.bridge.serial_device : cli.device;
  options.baud = profile.bridge.serial_baud;
  options.out_path = cli.out_path;
  options.note = cli.note;
  options.profile_path = cli.profile_path;
  options.argv.assign(argv, argv + argc);
  options.handshake_timeout = cli.handshake_timeout;

  install_handlers();
  RunIo io;
  io.stdin_fd = 0;
  io.out = &std::cout;
  io.err = &std::cerr;
  io.stop_requested = []() {return static_cast<int>(g_stop_signal);};
  return run_sweep(cli.config, plan, profile, options, io).exit_code;
}

}  // namespace
