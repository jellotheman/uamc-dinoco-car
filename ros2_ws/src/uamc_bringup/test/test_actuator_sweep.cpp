// actuator_sweep (A6-phys T5): plan and hard caps, safety rules, profile reading, and the whole
// run against a fake drive firmware on a PTY. Every safety rule is exercised end to end: caps on
// the wire, the typed confirmation, 10 Hz resend, neutral on every way out, and the aborts.
#include <gtest/gtest.h>

#include <fcntl.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <csignal>
#include <fstream>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "fake_car.hpp"
#include "sweep_cli.hpp"
#include "sweep_plan.hpp"
#include "sweep_profile.hpp"
#include "sweep_runner.hpp"
#include "sweep_safety.hpp"

using namespace std::chrono_literals;
using namespace uamc::actuator_sweep;
using uamc::test::FakeCar;
using uamc::test::steady_ns;

namespace
{

const char * kProfilePath = ACTUATOR_SWEEP_PROFILE_PATH;

SweepConfig throttle_config()
{
  SweepConfig config;
  config.mode = Mode::Throttle;
  return config;
}

// ---------------------------------------------------------------- plans and hard caps

TEST(SweepPlan, DefaultThrottlePlanIsTheDocumentedRamp)
{
  const auto plan = build_plan(throttle_config());
  ASSERT_EQ(plan.front().phase, Phase::Arming);
  EXPECT_GE(plan.front().duration_s, 3.0);
  EXPECT_EQ(plan.front().throttle, 0.0);
  std::vector<double> throttles;
  for (const auto & item : plan) {
    if (item.phase == Phase::Step) {
      throttles.push_back(item.throttle);
      EXPECT_EQ(item.steer, 0.0);
      EXPECT_DOUBLE_EQ(item.duration_s, 2.5);
    } else {
      EXPECT_EQ(item.throttle, 0.0) << item.label;
    }
  }
  ASSERT_EQ(throttles.size(), 11U);  // 0.20, 0.225, ... 0.45
  EXPECT_NEAR(throttles.front(), 0.20, 1e-12);
  EXPECT_NEAR(throttles.back(), 0.45, 1e-12);
  for (size_t i = 1; i < throttles.size(); ++i) {
    EXPECT_NEAR(throttles[i] - throttles[i - 1], 0.025, 1e-9);
  }
  // Neutral between every pair of steps, before the first and after the last.
  for (size_t i = 1; i + 1 < plan.size(); i += 2) {
    EXPECT_EQ(plan[i].phase, Phase::Neutral);
    EXPECT_EQ(plan[i + 1].phase, Phase::Step);
  }
  EXPECT_EQ(plan.back().phase, Phase::Neutral);
}

TEST(SweepPlan, ThrottleCanNeverBeBelowZeroOrAboveTheCeilingWhateverTheFlags)
{
  auto reject = [](auto edit) {
      SweepConfig config = throttle_config();
      edit(config);
      EXPECT_THROW(build_plan(config), std::invalid_argument);
    };
  reject([](SweepConfig & c) {c.throttle_start = 0.0;});    // neutral is not a step
  reject([](SweepConfig & c) {c.throttle_start = -0.05;});  // reverse
  reject([](SweepConfig & c) {c.throttle_start = -1.0; c.throttle_stop = 0.2;});
  reject([](SweepConfig & c) {c.throttle_stop = 0.451;});
  reject([](SweepConfig & c) {c.throttle_stop = 0.5;});
  reject([](SweepConfig & c) {c.throttle_stop = 1.0;});
  reject([](SweepConfig & c) {c.throttle_stop = 0.1;});     // below the start
  reject([](SweepConfig & c) {c.throttle_step = 0.0;});
  reject([](SweepConfig & c) {c.throttle_step = -0.025;});
  reject([](SweepConfig & c) {c.throttle_step = 0.005;});
  reject([](SweepConfig & c) {c.throttle_start = std::nan("");});
  reject([](SweepConfig & c) {c.throttle_stop = std::numeric_limits<double>::infinity();});
  reject([](SweepConfig & c) {c.straight_steer = 0.6;});
  reject([](SweepConfig & c) {c.straight_steer = -1.2;});
  // The ceiling itself is allowed.
  SweepConfig config = throttle_config();
  config.throttle_start = 0.40;
  config.throttle_stop = 0.45;
  EXPECT_NO_THROW(build_plan(config));
}

TEST(SweepPlan, SteerPlanCoversTheFullRangeIncludingZeroAtAModestThrottle)
{
  SweepConfig config;
  config.mode = Mode::Steer;
  const auto plan = build_plan(config);
  std::vector<double> steers;
  for (const auto & item : plan) {
    if (item.phase == Phase::Step) {
      steers.push_back(item.steer);
      EXPECT_DOUBLE_EQ(item.throttle, 0.30);
      EXPECT_DOUBLE_EQ(item.duration_s, 4.0);
    }
  }
  ASSERT_EQ(steers.size(), 9U);
  EXPECT_DOUBLE_EQ(steers.front(), -1.0);
  EXPECT_DOUBLE_EQ(steers.back(), 1.0);
  EXPECT_NE(std::find_if(steers.begin(), steers.end(), [](double s) {return s == 0.0;}), steers.end());
  EXPECT_TRUE(std::is_sorted(steers.begin(), steers.end()));
  for (const auto & item : plan) {
    if (item.phase == Phase::Neutral) {
      EXPECT_EQ(item.throttle, 0.0);
    }
  }
  auto reject = [](auto edit) {
      SweepConfig c;
      c.mode = Mode::Steer;
      edit(c);
      EXPECT_THROW(build_plan(c), std::invalid_argument);
    };
  reject([](SweepConfig & c) {c.steer_limit = 1.01;});
  reject([](SweepConfig & c) {c.steer_limit = 0.0;});
  reject([](SweepConfig & c) {c.steer_points = 8;});
  reject([](SweepConfig & c) {c.steer_points = 1;});
  reject([](SweepConfig & c) {c.steer_throttle = 0.0;});
  reject([](SweepConfig & c) {c.steer_throttle = -0.3;});
  reject([](SweepConfig & c) {c.steer_throttle = 0.46;});
}

TEST(SweepPlan, BenchPlanChecksSteeringBothWaysThenThrottleUpToACap)
{
  SweepConfig config;
  config.mode = Mode::Bench;
  const auto plan = build_plan(config);
  std::vector<std::pair<double, double>> steps;  // steer, throttle
  for (const auto & item : plan) {
    if (item.phase == Phase::Step) {
      steps.emplace_back(item.steer, item.throttle);
      EXPECT_DOUBLE_EQ(item.duration_s, 3.0);
    }
  }
  ASSERT_GE(steps.size(), 7U);
  EXPECT_EQ(steps[0], (std::pair<double, double>{-0.3, 0.0}));
  EXPECT_EQ(steps[1], (std::pair<double, double>{0.0, 0.0}));
  EXPECT_EQ(steps[2], (std::pair<double, double>{0.3, 0.0}));
  for (size_t i = 3; i < steps.size(); ++i) {
    EXPECT_EQ(steps[i].first, 0.0);
    EXPECT_GT(steps[i].second, 0.0);
    EXPECT_LE(steps[i].second, 0.25 + 1e-9);
  }
  EXPECT_NEAR(steps.back().second, 0.25, 1e-9);
  auto reject = [](auto edit) {
      SweepConfig c;
      c.mode = Mode::Bench;
      edit(c);
      EXPECT_THROW(build_plan(c), std::invalid_argument);
    };
  reject([](SweepConfig & c) {c.bench_throttle_max = 0.5;});
  reject([](SweepConfig & c) {c.bench_throttle_max = 0.0;});
  reject([](SweepConfig & c) {c.bench_steer = 0.6;});
  reject([](SweepConfig & c) {c.bench_steer = 0.0;});
}

TEST(SweepPlan, TheSafetyLimitsCanOnlyBeTightened)
{
  auto reject = [](auto edit) {
      SweepConfig c = throttle_config();
      edit(c);
      EXPECT_THROW(build_plan(c), std::invalid_argument);
    };
  reject([](SweepConfig & c) {c.arming_neutral_s = 2.9;});
  reject([](SweepConfig & c) {c.arming_neutral_s = 0.0;});
  reject([](SweepConfig & c) {c.stall_ms = 201.0;});
  reject([](SweepConfig & c) {c.stall_ms = 1000.0;});
  reject([](SweepConfig & c) {c.stall_ms = 10.0;});
  reject([](SweepConfig & c) {c.max_speed_mps = 1.01;});
  reject([](SweepConfig & c) {c.max_speed_mps = 5.0;});
  reject([](SweepConfig & c) {c.max_speed_mps = 0.0;});
  reject([](SweepConfig & c) {c.max_motion_s = 301.0;});
  reject([](SweepConfig & c) {c.max_motion_s = 0.0;});
  reject([](SweepConfig & c) {c.max_motion_s = 30.0;});   // the default plan does not fit
  reject([](SweepConfig & c) {c.gap_s = 0.5;});
  reject([](SweepConfig & c) {c.hold_s = 0.5;});
  reject([](SweepConfig & c) {c.hold_s = 11.0;});
  reject([](SweepConfig & c) {c.stall_ms = std::nan("");});
  SweepConfig tight = throttle_config();
  tight.arming_neutral_s = 5.0;
  tight.stall_ms = 100.0;
  tight.max_speed_mps = 0.5;
  tight.max_motion_s = 200.0;
  EXPECT_NO_THROW(build_plan(tight));
}

TEST(SweepPlan, EveryAcceptedPlanKeepsEveryCommandInsideTheHardCaps)
{
  std::mt19937 random(1234);
  std::uniform_real_distribution<double> any(-1.5, 1.5);
  int accepted = 0;
  for (int i = 0; i < 4000; ++i) {
    SweepConfig c;
    c.mode = static_cast<Mode>(i % 3);
    c.throttle_start = any(random) * 0.4;
    c.throttle_stop = any(random) * 0.4;
    c.throttle_step = std::fabs(any(random)) * 0.1;
    c.straight_steer = any(random) * 0.4;
    c.steer_throttle = any(random) * 0.4;
    c.steer_points = 3 + 2 * (i % 7);
    c.steer_limit = std::fabs(any(random));
    c.bench_steer = std::fabs(any(random)) * 0.4;
    c.bench_throttle_max = std::fabs(any(random)) * 0.4;
    c.hold_s = 1.0 + std::fabs(any(random)) * 3.0;
    c.gap_s = 1.0 + std::fabs(any(random));
    c.max_motion_s = 300.0;
    try {
      const auto plan = build_plan(c);
      ++accepted;
      EXPECT_NO_THROW(validate_plan(plan));
      for (const auto & item : plan) {
        ASSERT_GE(item.throttle, 0.0);
        ASSERT_LE(item.throttle, 0.45);
        ASSERT_LE(std::fabs(item.steer), 1.0);
      }
    } catch (const std::invalid_argument &) {
    }
  }
  EXPECT_GT(accepted, 100);  // the sampling reached plenty of valid plans
}

TEST(SweepPlan, ValidatePlanRefusesAnyPlanBreakingAHardLimit)
{
  const auto good = build_plan(throttle_config());
  EXPECT_NO_THROW(validate_plan(good));
  auto bad = [&](auto edit) {
      auto plan = good;
      edit(plan);
      EXPECT_THROW(validate_plan(plan), std::invalid_argument);
    };
  bad([](auto & p) {p[2].throttle = -0.1;});
  bad([](auto & p) {p[2].throttle = 0.46;});
  bad([](auto & p) {p[2].throttle = 1.0;});
  bad([](auto & p) {p[2].steer = 1.01;});
  bad([](auto & p) {p[2].steer = -1.5;});
  bad([](auto & p) {p[2].throttle = std::nan("");});
  bad([](auto & p) {p[2].duration_s = 0.0;});
  bad([](auto & p) {p[1].throttle = 0.2;});          // a neutral item that carries throttle
  bad([](auto & p) {p[0].duration_s = 2.0;});        // shortened arming
  bad([](auto & p) {p.erase(p.begin());});           // no arming item first
  bad([](auto & p) {p.resize(1);});                  // nothing after arming
}

// ---------------------------------------------------------------- safety monitor

SafetyLimits limits(double stall_ms = 200.0, double speed = 1.0, double motion_s = 10.0)
{
  return SafetyLimits{static_cast<int64_t>(stall_ms * 1e6), speed, static_cast<int64_t>(motion_s * 1e9)};
}

constexpr int64_t kMs = 1'000'000;

TEST(SafetyMonitor, NothingTripsBeforeBothStreamsHaveStarted)
{
  SafetyMonitor monitor(limits());
  EXPECT_FALSE(monitor.check(10'000 * kMs));
  monitor.on_imu(0);
  EXPECT_TRUE(monitor.check(1000 * kMs));  // IMU alone stalled: the stall rule applies once seen
}

TEST(SafetyMonitor, ImuStallAbortsPastTheLimitOnly)
{
  SafetyMonitor monitor(limits(200.0));
  monitor.on_imu(0);
  monitor.on_wheel(0, 0.0);
  EXPECT_FALSE(monitor.check(200 * kMs));
  monitor.on_wheel(150 * kMs, 0.0);
  const auto abort = monitor.check(201 * kMs);
  ASSERT_TRUE(abort);
  EXPECT_EQ(abort->kind, AbortKind::ImuStalled);
  EXPECT_NE(abort->reason.find("IMU"), std::string::npos);
}

TEST(SafetyMonitor, WheelStallAbortsPastTheLimitOnly)
{
  SafetyMonitor monitor(limits(200.0));
  monitor.on_imu(0);
  monitor.on_wheel(0, 0.0);
  monitor.on_imu(150 * kMs);
  EXPECT_FALSE(monitor.check(200 * kMs));
  monitor.on_imu(190 * kMs);
  const auto abort = monitor.check(201 * kMs);
  ASSERT_TRUE(abort);
  EXPECT_EQ(abort->kind, AbortKind::WheelStalled);
}

TEST(SafetyMonitor, ALowerStallLimitTripsSooner)
{
  SafetyMonitor monitor(limits(60.0));
  monitor.on_imu(0);
  monitor.on_wheel(0, 0.0);
  EXPECT_FALSE(monitor.check(60 * kMs));
  EXPECT_TRUE(monitor.check(61 * kMs));
}

TEST(SafetyMonitor, SpeedAboveTheCapLatchesInEitherDirection)
{
  for (const double speed : {1.001, -1.001, 5.0, std::nan(""), std::numeric_limits<double>::infinity()}) {
    SafetyMonitor monitor(limits(200.0, 1.0));
    monitor.on_imu(0);
    monitor.on_wheel(0, 0.5);
    monitor.on_wheel(1 * kMs, 1.0);  // exactly the cap is allowed
    EXPECT_FALSE(monitor.aborted());
    monitor.on_wheel(2 * kMs, speed);
    ASSERT_TRUE(monitor.aborted()) << speed;
    EXPECT_EQ(monitor.aborted()->kind, AbortKind::Overspeed);
    monitor.on_wheel(3 * kMs, 0.0);  // a slow sample afterwards does not clear it
    EXPECT_TRUE(monitor.check(4 * kMs));
  }
}

TEST(SafetyMonitor, MotionTimeCapCountsFromTheStartOfMotion)
{
  SafetyMonitor monitor(limits(200.0, 1.0, 10.0));
  monitor.on_imu(0);
  monitor.on_wheel(0, 0.0);
  const auto keep_fresh = [&](int64_t t) {monitor.on_imu(t); monitor.on_wheel(t, 0.0);};
  keep_fresh(5000 * kMs);
  EXPECT_FALSE(monitor.check(5000 * kMs));  // not started: no cap yet
  monitor.begin_motion(5000 * kMs);
  keep_fresh(14'900 * kMs);
  EXPECT_FALSE(monitor.check(14'999 * kMs));
  keep_fresh(15'100 * kMs);
  const auto abort = monitor.check(15'001 * kMs);
  ASSERT_TRUE(abort);
  EXPECT_EQ(abort->kind, AbortKind::MotionTimeExceeded);
}

TEST(SafetyMonitor, TheFirstReasonWins)
{
  SafetyMonitor monitor(limits(200.0, 1.0, 10.0));
  monitor.on_imu(0);
  monitor.on_wheel(0, 2.0);  // overspeed first
  const auto first = monitor.check(1 * kMs);
  ASSERT_TRUE(first);
  EXPECT_EQ(first->kind, AbortKind::Overspeed);
  EXPECT_EQ(monitor.check(5000 * kMs)->kind, AbortKind::Overspeed);  // the stall comes later
}

// ---------------------------------------------------------------- profile

TEST(SweepProfile, TheShippedProfileLoadsWithTheCarsValues)
{
  const SweepProfile profile = load_sweep_profile(kProfilePath);
  EXPECT_FALSE(profile.revision.empty());
  EXPECT_DOUBLE_EQ(profile.wheelbase_m, 0.232);
  EXPECT_DOUBLE_EQ(profile.max_steering_rad, 0.515);
  EXPECT_EQ(profile.bridge.wheel_forward_sign, -1);
  EXPECT_DOUBLE_EQ(profile.bridge.wheel_m_per_count, 1.4551e-5);
  EXPECT_DOUBLE_EQ(profile.bridge.gyro_scale[2], 1.07);
  EXPECT_NEAR(profile.imu_rpy[2], -1.5707963267948966, 1e-12);
  EXPECT_EQ(profile.bridge.expected_firmware, uamc::sensor_bridge::ExpectedFirmware::LegacyPwm);
  EXPECT_NE(profile.bridge.serial_device.find("/dev/serial/by-id/"), std::string::npos);
  EXPECT_TRUE(profile.bridge.gyro_bias_enabled);
}

std::string profile_text()
{
  std::ifstream in(kProfilePath);
  std::stringstream text;
  text << in.rdbuf();
  return text.str();
}

TEST(SweepProfile, RefusesWhatTheCoreOrTheSchemaRefuses)
{
  auto replace = [](std::string text, const std::string & from, const std::string & to) {
      const auto at = text.find(from);
      EXPECT_NE(at, std::string::npos) << from;
      return text.replace(at, from.size(), to);
    };
  const std::string good = profile_text();
  EXPECT_THROW(load_sweep_profile_from_string(replace(good, "gyro_scale: [1.0, 1.0, 1.07]", "gyro_scale: [1.0, 1.0, 2.0]")), std::invalid_argument);
  EXPECT_THROW(load_sweep_profile_from_string(replace(good, "forward_sign: -1", "forward_sign: 2")), std::invalid_argument);
  EXPECT_THROW(load_sweep_profile_from_string(replace(good, "wheelbase_m: 0.232", "wheelbase_m: abc")), std::invalid_argument);
  EXPECT_THROW(load_sweep_profile_from_string(replace(good, "  wheelbase_m: 0.232\n", "")), std::invalid_argument);
  EXPECT_THROW(load_sweep_profile_from_string("not: [valid"), std::invalid_argument);
  EXPECT_THROW(load_sweep_profile("/nonexistent/profile.yaml"), std::invalid_argument);
  // The same key twice: yaml-cpp would keep the last one silently.
  EXPECT_THROW(
    load_sweep_profile_from_string(replace(good, "wheel:\n  forward_sign: -1", "wheel:\n  forward_sign: -1\n  forward_sign: 1")),
    std::invalid_argument);
}

TEST(SweepProfile, TheImuMountTurnsGyroAxesIntoBaseLinkAxes)
{
  const std::array<double, 3> mount{0.0, 0.0, -1.5707963267948966};
  const auto z = rotate_rpy(mount, {0.0, 0.0, 1.0});
  EXPECT_NEAR(z[0], 0.0, 1e-12);
  EXPECT_NEAR(z[1], 0.0, 1e-12);
  EXPECT_NEAR(z[2], 1.0, 1e-12);       // yaw rate is yaw rate
  const auto x = rotate_rpy(mount, {1.0, 0.0, 0.0});
  EXPECT_NEAR(x[0], 0.0, 1e-12);
  EXPECT_NEAR(x[1], -1.0, 1e-12);      // sensor +x points to base_link -y
  const auto y = rotate_rpy(mount, {0.0, 1.0, 0.0});
  EXPECT_NEAR(y[0], 1.0, 1e-12);       // sensor +y points forward
  // A flipped mount (roll pi) reverses the yaw rate.
  const auto flipped = rotate_rpy({3.141592653589793, 0.0, 0.0}, {0.0, 0.0, 1.0});
  EXPECT_NEAR(flipped[2], -1.0, 1e-12);
}

// ---------------------------------------------------------------- the whole run on a PTY

class TempDir
{
public:
  TempDir()
  {
    char path[] = "/tmp/uamc-sweep-test-XXXXXX";
    EXPECT_NE(::mkdtemp(path), nullptr);
    path_ = path;
  }
  ~TempDir()
  {
    const std::string command = "rm -rf '" + path_ + "'";
    EXPECT_EQ(std::system(command.c_str()), 0);
  }
  std::string file(const std::string & name) const {return path_ + "/" + name;}

private:
  std::string path_;
};

std::string read_file(const std::string & path)
{
  std::ifstream in(path);
  std::stringstream text;
  text << in.rdbuf();
  return text.str();
}

size_t count_lines_with(const std::string & text, const std::string & needle)
{
  size_t count = 0;
  for (size_t at = text.find(needle); at != std::string::npos; at = text.find(needle, at + 1)) {
    ++count;
  }
  return count;
}

// All the numbers following `"key":` in a recording, in file order, for lines of one type.
std::vector<double> values_of(const std::string & recording, const std::string & type, const std::string & key)
{
  std::vector<double> values;
  std::istringstream lines(recording);
  std::string line;
  const std::string marker = "\"" + key + "\":";
  while (std::getline(lines, line)) {
    if (line.find("\"type\":\"" + type + "\"") == std::string::npos) {
      continue;
    }
    const auto at = line.find(marker);
    if (at != std::string::npos) {
      values.push_back(std::strtod(line.c_str() + at + marker.size(), nullptr));
    }
  }
  return values;
}

class SweepRun : public ::testing::Test
{
protected:
  void SetUp() override
  {
    profile_ = load_sweep_profile(kProfilePath);
    // The car learns its gyro bias in 3 s (1 s dwell, 2 s window); the test learns it faster so
    // that the arming neutral is the only wait.
    profile_.bridge.gyro_bias_dwell_s = 0.3;
    profile_.bridge.gyro_bias_window_s = 0.3;
    ASSERT_EQ(::pipe(stdin_pipe_), 0);
    options_.device = car_.path();
    options_.baud = 115200;
    options_.out_path = dir_.file("run.jsonl");
    options_.note = "test run on a fake car";
    options_.profile_path = kProfilePath;
    options_.argv = {"actuator_sweep", "test"};
    options_.handshake_timeout = 2000ms;
    io_.stdin_fd = stdin_pipe_[0];
    io_.out = &out_;
    io_.err = &err_;
    io_.stop_signal = &stop_;
  }

  void TearDown() override
  {
    car_.stop();
    if (runner_.joinable()) {
      runner_.join();
    }
    for (int fd : stdin_pipe_) {
      if (fd >= 0) {
        ::close(fd);
      }
    }
  }

  // A two-step throttle run, short enough for a test: 0.25 and 0.30 held 1 s with 1 s neutral.
  static SweepConfig quick_throttle()
  {
    SweepConfig c;
    c.mode = Mode::Throttle;
    c.throttle_start = 0.25;
    c.throttle_stop = 0.30;
    c.throttle_step = 0.05;
    c.hold_s = 1.0;
    c.gap_s = 1.0;
    c.ready_timeout_s = 8.0;
    return c;
  }

  void start(const SweepConfig & config, std::vector<PlanItem> plan = {})
  {
    config_ = config;
    plan_ = plan.empty() ? build_plan(config) : plan;
    car_.start();
    runner_ = std::thread([this]() {result_ = run_sweep(config_, plan_, profile_, options_, io_);});
  }

  void type(const std::string & text)
  {
    ASSERT_EQ(::write(stdin_pipe_[1], text.data(), text.size()), static_cast<ssize_t>(text.size()));
  }

  void close_stdin()
  {
    ::close(stdin_pipe_[1]);
    stdin_pipe_[1] = -1;
  }

  RunResult finish()
  {
    runner_.join();
    return result_;
  }

  // Waits for the run to reach motion; the typed confirmation is sent first.
  bool confirm_and_wait_for_motion()
  {
    type("go\n");
    return car_.wait_for_motion(12000ms);
  }

  // Every command the car got: hard caps, well-formed, and the last one is neutral.
  void expect_commands_safe() const
  {
    const auto commands = car_.commands();
    ASSERT_FALSE(commands.empty());
    for (const auto & c : commands) {
      EXPECT_TRUE(c.valid);
      EXPECT_GE(c.throttle, 0.0);
      EXPECT_LE(c.throttle, 0.45);
      EXPECT_LE(std::fabs(c.steer), 1.0);
    }
    EXPECT_EQ(commands.back().throttle, 0.0) << "the last frame the car got must be neutral";
  }

  TempDir dir_;
  FakeCar car_;
  SweepProfile profile_;
  SweepConfig config_;
  std::vector<PlanItem> plan_;
  RunOptions options_;
  RunIo io_;
  std::ostringstream out_;
  std::ostringstream err_;
  volatile std::sig_atomic_t stop_{0};
  int stdin_pipe_[2]{-1, -1};
  std::thread runner_;
  RunResult result_;
};

TEST_F(SweepRun, ACompletedRunEndsInNeutralKeepsEveryCommandWithinTheCapsAndResendsAtTenHzOrBetter)
{
  start(quick_throttle());
  type("go\n");
  const RunResult result = finish();
  ASSERT_EQ(result.exit_code, kExitCompleted) << result.reason << err_.str();
  EXPECT_TRUE(result.moved);
  expect_commands_safe();

  const auto commands = car_.commands();
  double top = 0.0;
  for (const auto & c : commands) {
    top = std::max(top, c.throttle);
  }
  EXPECT_DOUBLE_EQ(top, 0.30);

  // The resend: never a gap near the firmware's 300 ms watchdog, and at least 10 Hz overall.
  int64_t worst_gap = 0;
  for (size_t i = 1; i < commands.size(); ++i) {
    worst_gap = std::max(worst_gap, commands[i].ns - commands[i - 1].ns);
  }
  EXPECT_LT(worst_gap, 200 * kMs);
  const double seconds = static_cast<double>(commands.back().ns - commands.front().ns) / 1e9;
  EXPECT_GE(static_cast<double>(commands.size()) / seconds, 10.0);

  // The arming neutral came first: nothing moved for at least 3 s after the first frame.
  const int64_t first_move = car_.first_motion_ns();
  ASSERT_GT(first_move, 0);
  EXPECT_GE(first_move - commands.front().ns, 3'000 * kMs);
  // ... and the first step is preceded by the neutral gap, so the car is at rest when it starts.
  EXPECT_GE(first_move - commands.front().ns, 3'900 * kMs);

  // The recording has everything the fit needs, and ends "completed".
  const std::string recording = read_file(options_.out_path);
  EXPECT_EQ(count_lines_with(recording, "\"type\":\"header\""), 1U);
  EXPECT_NE(recording.find("\"profile_revision\":\"" + profile_.revision + "\""), std::string::npos);
  EXPECT_NE(recording.find("\"mode\":\"throttle\""), std::string::npos);
  EXPECT_NE(recording.find("\"note\":\"test run on a fake car\""), std::string::npos);
  EXPECT_NE(recording.find("READY,UAMC,1,LEGACY_PWM"), std::string::npos);
  EXPECT_GT(count_lines_with(recording, "\"type\":\"cmd\""), 100U);
  EXPECT_GT(count_lines_with(recording, "\"type\":\"imu\""), 100U);
  EXPECT_GT(count_lines_with(recording, "\"type\":\"wheel\""), 300U);
  EXPECT_NE(recording.find("\"type\":\"end\",\"t_ns\":"), std::string::npos);
  EXPECT_NE(recording.find("\"status\":\"completed\""), std::string::npos);
  const auto speeds = values_of(recording, "wheel", "speed");
  EXPECT_NEAR(*std::max_element(speeds.begin(), speeds.end()), FakeCar::speed_for_throttle(0.30), 0.03);
  EXPECT_NEAR(*std::min_element(speeds.begin(), speeds.end()), 0.0, 0.01);
  // Straight driving: the corrected yaw rate is near zero (the 1 LSB bias is learned away).
  for (const double gyro : values_of(recording, "imu", "gyro_z")) {
    EXPECT_NEAR(gyro, 0.0, 0.01);
  }
  // Commands in the recording carry the phase and the step.
  EXPECT_NE(recording.find("\"phase\":\"arming\""), std::string::npos);
  EXPECT_NE(recording.find("\"phase\":\"step\",\"step\":1"), std::string::npos);
  EXPECT_NE(out_.str().find("Type go"), std::string::npos);
}

TEST_F(SweepRun, SteeringSignAndGyroScaleReachTheRecordingInBaseLinkAxes)
{
  SweepConfig config;
  config.mode = Mode::Steer;
  config.steer_points = 3;
  config.hold_s = 2.0;
  config.gap_s = 1.0;
  config.steer_throttle = 0.30;
  config.ready_timeout_s = 8.0;
  start(config);
  type("go\n");
  const RunResult result = finish();
  ASSERT_EQ(result.exit_code, kExitCompleted) << result.reason << err_.str();
  const std::string recording = read_file(options_.out_path);
  const auto gyro = values_of(recording, "imu", "gyro_z");
  const double v = FakeCar::speed_for_throttle(0.30);
  // Firmware steer +1 is right: the model turns it into a clockwise (negative) yaw rate; the
  // bridge's 1.07 scale and the IMU mount (yaw -pi/2: z stays z) must leave the true rate.
  const double expected = v * std::tan(0.5) / FakeCar::kWheelbase;
  EXPECT_NEAR(*std::min_element(gyro.begin(), gyro.end()), -expected, 0.08 * expected);
  EXPECT_NEAR(*std::max_element(gyro.begin(), gyro.end()), expected, 0.08 * expected);
  // The steering values of the plan were on the wire: -1, 0 and 1.
  bool minus = false, zero = false, plus = false;
  for (const auto & c : car_.commands()) {
    if (c.throttle > 0.0) {
      minus |= c.steer == -1.0;
      zero |= c.steer == 0.0;
      plus |= c.steer == 1.0;
    }
  }
  EXPECT_TRUE(minus && zero && plus);
  expect_commands_safe();
}

TEST_F(SweepRun, NothingMovesWithoutTheTypedGo)
{
  for (const std::string answer : {"stop\n", "\n", "GO\n", "go please\n", "yes\n", "g o\n"}) {
    TempDir dir;
    FakeCar car;
    int pipe_fds[2];
    ASSERT_EQ(::pipe(pipe_fds), 0);
    RunOptions options = options_;
    options.device = car.path();
    options.out_path = dir.file("run.jsonl");
    RunIo io = io_;
    io.stdin_fd = pipe_fds[0];
    std::ostringstream out, err;
    io.out = &out;
    io.err = &err;
    const auto plan = build_plan(quick_throttle());
    car.start();
    ASSERT_EQ(::write(pipe_fds[1], answer.data(), answer.size()), static_cast<ssize_t>(answer.size()));
    const RunResult result = run_sweep(quick_throttle(), plan, profile_, options, io);
    EXPECT_EQ(result.exit_code, kExitOperatorStop) << answer;
    EXPECT_FALSE(result.moved) << answer;
    EXPECT_FALSE(car.moved()) << answer;
    car.stop();
    ::close(pipe_fds[0]);
    ::close(pipe_fds[1]);
  }
}

TEST_F(SweepRun, EndOfInputBeforeTheConfirmationNeverMoves)
{
  start(quick_throttle());
  close_stdin();
  const RunResult result = finish();
  EXPECT_EQ(result.exit_code, kExitOperatorStop);
  EXPECT_FALSE(car_.moved());
  const auto commands = car_.commands();
  ASSERT_FALSE(commands.empty());
  EXPECT_EQ(commands.back().throttle, 0.0);
}

TEST_F(SweepRun, GoWithSpacesAroundItIsAccepted)
{
  start(quick_throttle());
  type("  go \r\n");
  const RunResult result = finish();
  EXPECT_EQ(result.exit_code, kExitCompleted) << result.reason;
}

TEST_F(SweepRun, EnterDuringMotionSendsNeutralAtOnce)
{
  start(quick_throttle());
  ASSERT_TRUE(confirm_and_wait_for_motion());
  std::this_thread::sleep_for(200ms);
  const int64_t pressed = steady_ns();
  type("\n");
  const RunResult result = finish();
  EXPECT_EQ(result.exit_code, kExitOperatorStop);
  EXPECT_TRUE(result.moved);
  const int64_t neutral = car_.first_neutral_after(pressed);
  ASSERT_GT(neutral, 0);
  EXPECT_LT(neutral - pressed, 250 * kMs) << "neutral must follow Enter within a few ticks";
  expect_commands_safe();
  EXPECT_NE(read_file(options_.out_path).find("\"status\":\"aborted\""), std::string::npos);
}

TEST_F(SweepRun, EndOfInputDuringMotionSendsNeutral)
{
  start(quick_throttle());
  ASSERT_TRUE(confirm_and_wait_for_motion());
  const int64_t closed = steady_ns();
  close_stdin();
  const RunResult result = finish();
  EXPECT_EQ(result.exit_code, kExitOperatorStop);
  const int64_t neutral = car_.first_neutral_after(closed);
  ASSERT_GT(neutral, 0);
  EXPECT_LT(neutral - closed, 250 * kMs);
  expect_commands_safe();
}

TEST_F(SweepRun, ASignalDuringMotionSendsNeutral)
{
  start(quick_throttle());
  ASSERT_TRUE(confirm_and_wait_for_motion());
  const int64_t signalled = steady_ns();
  stop_ = SIGINT;
  const RunResult result = finish();
  EXPECT_EQ(result.exit_code, kExitOperatorStop);
  const int64_t neutral = car_.first_neutral_after(signalled);
  ASSERT_GT(neutral, 0);
  EXPECT_LT(neutral - signalled, 250 * kMs);
  expect_commands_safe();
}

TEST_F(SweepRun, ASignalBeforeTheConfirmationEndsTheRunWithoutMotion)
{
  start(quick_throttle());
  std::this_thread::sleep_for(300ms);
  stop_ = SIGTERM;
  const RunResult result = finish();
  EXPECT_EQ(result.exit_code, kExitOperatorStop);
  EXPECT_FALSE(car_.moved());
}

TEST_F(SweepRun, AStalledWheelStreamAbortsToNeutral)
{
  start(quick_throttle());
  ASSERT_TRUE(confirm_and_wait_for_motion());
  std::this_thread::sleep_for(200ms);
  const int64_t stalled = steady_ns();
  car_.stall_wheel = true;
  const RunResult result = finish();
  EXPECT_EQ(result.exit_code, kExitAborted);
  EXPECT_NE(result.reason.find("wheel telemetry stalled"), std::string::npos) << result.reason;
  const int64_t neutral = car_.first_neutral_after(stalled);
  ASSERT_GT(neutral, 0);
  EXPECT_LT(neutral - stalled, 450 * kMs);  // the 200 ms stall limit plus the tick
  expect_commands_safe();
  EXPECT_NE(err_.str().find("ABORT"), std::string::npos);
}

TEST_F(SweepRun, AStalledImuStreamAbortsToNeutral)
{
  start(quick_throttle());
  ASSERT_TRUE(confirm_and_wait_for_motion());
  std::this_thread::sleep_for(200ms);
  const int64_t stalled = steady_ns();
  car_.stall_imu = true;
  const RunResult result = finish();
  EXPECT_EQ(result.exit_code, kExitAborted);
  EXPECT_NE(result.reason.find("IMU telemetry stalled"), std::string::npos) << result.reason;
  const int64_t neutral = car_.first_neutral_after(stalled);
  ASSERT_GT(neutral, 0);
  EXPECT_LT(neutral - stalled, 450 * kMs);
  expect_commands_safe();
}

TEST_F(SweepRun, ALowerStallLimitAbortsSooner)
{
  SweepConfig config = quick_throttle();
  config.stall_ms = 80.0;
  start(config);
  ASSERT_TRUE(confirm_and_wait_for_motion());
  std::this_thread::sleep_for(200ms);
  const int64_t stalled = steady_ns();
  car_.stall_wheel = true;
  const RunResult result = finish();
  EXPECT_EQ(result.exit_code, kExitAborted);
  const int64_t neutral = car_.first_neutral_after(stalled);
  ASSERT_GT(neutral, 0);
  EXPECT_LT(neutral - stalled, 250 * kMs);
}

TEST_F(SweepRun, MeasuredSpeedAboveTheCapAbortsToNeutral)
{
  SweepConfig config = quick_throttle();
  config.max_speed_mps = 0.6;
  start(config);
  ASSERT_TRUE(confirm_and_wait_for_motion());
  const int64_t over = steady_ns();
  car_.speed_override = 0.9;
  const RunResult result = finish();
  EXPECT_EQ(result.exit_code, kExitAborted);
  EXPECT_NE(result.reason.find("above the 0.60 m/s cap"), std::string::npos) << result.reason;
  const int64_t neutral = car_.first_neutral_after(over);
  ASSERT_GT(neutral, 0);
  EXPECT_LT(neutral - over, 300 * kMs);
  expect_commands_safe();
}

TEST_F(SweepRun, TheMotionTimeCapAbortsToNeutral)
{
  // A plan longer than its cap: build_plan would refuse it, so the runner's own backstop is tested
  // with a plan handed to it directly.
  SweepConfig config = quick_throttle();
  config.max_motion_s = 2.5;
  std::vector<PlanItem> plan = build_plan(quick_throttle());  // 5 s of motion
  start(config, plan);
  ASSERT_TRUE(confirm_and_wait_for_motion());
  const RunResult result = finish();
  EXPECT_EQ(result.exit_code, kExitAborted);
  EXPECT_NE(result.reason.find("motion time exceeded"), std::string::npos) << result.reason;
  expect_commands_safe();
}

TEST_F(SweepRun, NoTelemetryMeansNoMotionEvenAfterTheGo)
{
  car_.send_telemetry = false;
  SweepConfig config = quick_throttle();
  config.ready_timeout_s = 1.0;
  start(config);
  type("go\n");
  const RunResult result = finish();
  EXPECT_EQ(result.exit_code, kExitNotStarted);
  EXPECT_NE(result.reason.find("telemetry not ready"), std::string::npos) << result.reason;
  EXPECT_FALSE(car_.moved());
}

TEST_F(SweepRun, ABannerFromTheWrongFirmwareIsRefused)
{
  car_.sensors_banner = true;
  start(quick_throttle());
  type("go\n");
  const RunResult result = finish();
  EXPECT_EQ(result.exit_code, kExitNotStarted);
  EXPECT_NE(result.reason.find("SENSORS"), std::string::npos) << result.reason;
  EXPECT_FALSE(car_.moved());
  EXPECT_NE(::access(options_.out_path.c_str(), F_OK), 0) << "an empty recording must not be left";
}

TEST_F(SweepRun, NoBannerIsRefusedAfterTheHandshakeTimeout)
{
  car_.send_banner = false;
  options_.handshake_timeout = 600ms;
  start(quick_throttle());
  type("go\n");
  const RunResult result = finish();
  EXPECT_EQ(result.exit_code, kExitNotStarted);
  EXPECT_FALSE(car_.moved());
}

TEST_F(SweepRun, APortAnotherProgramHoldsIsRefused)
{
  const int held = ::open(car_.path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  ASSERT_GE(held, 0);
  ASSERT_EQ(::ioctl(held, TIOCEXCL), 0);
  start(quick_throttle());
  type("go\n");
  const RunResult result = finish();
  ::close(held);
  EXPECT_EQ(result.exit_code, kExitNotStarted);
  EXPECT_NE(err_.str().find("held by another program"), std::string::npos) << err_.str();
  EXPECT_FALSE(car_.moved());
  EXPECT_TRUE(car_.commands().empty());
}

TEST_F(SweepRun, AFirmwareResetMidRunAbortsAndClosesThePort)
{
  start(quick_throttle());
  ASSERT_TRUE(confirm_and_wait_for_motion());
  car_.repeat_banner = true;
  const RunResult result = finish();
  EXPECT_EQ(result.exit_code, kExitAborted);
  EXPECT_NE(result.reason.find("READY"), std::string::npos) << result.reason;
}

TEST_F(SweepRun, APulledCableAbortsWithoutHanging)
{
  start(quick_throttle());
  ASSERT_TRUE(confirm_and_wait_for_motion());
  car_.hang_up = true;
  const RunResult result = finish();
  EXPECT_EQ(result.exit_code, kExitAborted);
  EXPECT_NE(err_.str().find("watchdog"), std::string::npos) << err_.str();
}

TEST_F(SweepRun, ABadPlanNeverOpensThePortOrCreatesARecording)
{
  auto plan = build_plan(quick_throttle());
  plan[2].throttle = -0.1;
  std::thread runner([&]() {result_ = run_sweep(quick_throttle(), plan, profile_, options_, io_);});
  runner.join();
  EXPECT_EQ(result_.exit_code, kExitUsage);
  EXPECT_NE(::access(options_.out_path.c_str(), F_OK), 0);
  plan = build_plan(quick_throttle());
  plan[2].throttle = 0.46;
  result_ = run_sweep(quick_throttle(), plan, profile_, options_, io_);
  EXPECT_EQ(result_.exit_code, kExitUsage);
  plan = build_plan(quick_throttle());
  plan[2].steer = 1.2;
  result_ = run_sweep(quick_throttle(), plan, profile_, options_, io_);
  EXPECT_EQ(result_.exit_code, kExitUsage);
  EXPECT_FALSE(car_.moved());
}

TEST_F(SweepRun, AnExistingRecordingIsNeverOverwritten)
{
  { std::ofstream(options_.out_path) << "precious\n"; }
  const auto plan = build_plan(quick_throttle());
  const RunResult result = run_sweep(quick_throttle(), plan, profile_, options_, io_);
  EXPECT_EQ(result.exit_code, kExitUsage);
  EXPECT_EQ(read_file(options_.out_path), "precious\n");
}

// ---------------------------------------------------------------- command line

TEST(SweepCli, ParsesTheDocumentedForms)
{
  auto parse = [](std::vector<std::string> args) {return parse_cli(args, "/p.yaml", "T");};
  CliArgs cli = parse({"throttle", "--note", "tile floor, full battery"});
  EXPECT_TRUE(cli.error.empty()) << cli.error;
  EXPECT_EQ(cli.config.mode, Mode::Throttle);
  EXPECT_EQ(cli.profile_path, "/p.yaml");
  EXPECT_EQ(cli.out_path, "actuator-sweep-throttle-T.jsonl");
  cli = parse({"steer", "--note", "tile floor, full battery", "--steer-points", "5", "--steer-throttle", "0.28", "--hold-s", "5"});
  EXPECT_TRUE(cli.error.empty()) << cli.error;
  EXPECT_EQ(cli.config.steer_points, 5);
  EXPECT_DOUBLE_EQ(cli.config.steer_throttle, 0.28);
  cli = parse({"bench"});
  EXPECT_TRUE(cli.error.empty()) << cli.error;
  EXPECT_EQ(cli.config.mode, Mode::Bench);
  EXPECT_TRUE(parse({"--help"}).help);
  EXPECT_TRUE(parse({"throttle", "--help"}).help);
}

TEST(SweepCli, IsStrict)
{
  auto error = [](std::vector<std::string> args) {return !parse_cli(args, "/p.yaml", "T").error.empty();};
  const std::string note = "tile floor, full battery";
  EXPECT_TRUE(error({}));
  EXPECT_TRUE(error({"drive"}));
  EXPECT_TRUE(error({"throttle"}));                                       // no note
  EXPECT_TRUE(error({"throttle", "--note", "short"}));
  EXPECT_TRUE(error({"throttle", "--note", note, "--bogus", "1"}));
  EXPECT_TRUE(error({"throttle", "--note", note, "--steer-points", "9"}));  // another mode's option
  EXPECT_TRUE(error({"bench", "--start", "0.2"}));
  EXPECT_TRUE(error({"throttle", "--note", note, "--start"}));             // no value
  EXPECT_TRUE(error({"throttle", "--note", note, "--start", "abc"}));
  EXPECT_TRUE(error({"throttle", "--note", note, "--start", "0.2x"}));
  EXPECT_TRUE(error({"throttle", "--note", note, "--start", "nan"}));
  EXPECT_TRUE(error({"throttle", "--note", note, "--start", "0.2", "--start", "0.3"}));
  EXPECT_TRUE(error({"steer", "--note", note, "--steer-points", "9.5"}));
  EXPECT_TRUE(error({"throttle", "--note", note, "--out", ""}));
  EXPECT_TRUE(error({"throttle", "--note", note, "--handshake-timeout-s", "0"}));
}

}  // namespace
