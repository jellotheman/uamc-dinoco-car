#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "actuator_calibration.hpp"
#include "esp32_protocol.hpp"
#include "physical_adapter_core.hpp"
#include "pty_pair.hpp"
#include "serial_transport.hpp"

namespace uamc::physical_adapter
{
namespace
{

using namespace std::chrono_literals;
using uamc::test::PtyPair;

const char * kValidCalibrationYaml = R"YAML(
version: 1
provenance:
  board: "Dinoco ESP32-WROOM-32"
  firmware: "dinoco_esp32 drive commit abc123"
  esc: "Hobbywing QuicRun 1060"
  servo: "MG996R"
  measured_on: "2026-12-06"
  method: "Restrained bench steering angle + rear wheel speed sweep"
  conditions: "7.4V LiPo, indoor tile, unloaded rear axle"
  reference: "docs/wiki/2026-12-06-bench-calibration.md"
steering:
  deadband_rad: 0.02
  samples:
    - [-0.50, -0.80]
    - [-0.20, -0.30]
    - [0.00, 0.025]
    - [0.25, 0.45]
    - [0.55, 0.90]
throttle:
  deadband_mps: 0.03
  samples:
    - [0.00, -0.010]
    - [0.10, 0.15]
    - [0.30, 0.45]
    - [0.50, 0.85]
)YAML";

std::string make_crc_frame(const std::string & payload)
{
  const uint16_t crc = crc16_ccitt_false(payload);
  char suffix[16];
  std::snprintf(suffix, sizeof(suffix), ",%04X\n", static_cast<unsigned int>(crc));
  return payload + suffix;
}

class FakeActuatorSink : public ActuatorSink
{
public:
  struct Submission
  {
    double steering{};
    double throttle{};
    SteadyClock::time_point deadline{};
  };

  bool ready{true};
  bool neutral_written_to_host{true};
  bool complete_neutral_on_submit{true};
  bool accept_submissions{true};
  bool hold_writes{false};
  std::string error_text;
  std::vector<Submission> submissions;
  int invalidate_count{0};
  uint64_t written_frames{0};
  size_t held_frames{0};

  bool is_ready() const override {return ready;}
  bool neutral_written() const override {return ready && neutral_written_to_host;}
  uint64_t write_epoch() const override {return written_frames;}
  std::string status_error() const override {return error_text;}

  bool submit(double steering, double throttle, SteadyClock::time_point deadline) override
  {
    if (!ready || !accept_submissions) {
      return false;
    }
    submissions.push_back(Submission{steering, throttle, deadline});
    if (hold_writes) {
      ++held_frames;
    } else {
      ++written_frames;
    }
    return true;
  }

  // Completes the host writes of the held frames, advancing write_epoch.
  void flush()
  {
    written_frames += held_frames;
    held_frames = 0;
  }

  bool submit_neutral(SteadyClock::time_point deadline) override
  {
    // A queued neutral reports written only when the fake completes its
    // host write, mirroring the real transport's write_epoch behavior.
    neutral_written_to_host = complete_neutral_on_submit && !hold_writes;
    if (!ready || !accept_submissions) {
      return false;
    }
    submissions.push_back(Submission{0.025, -0.010, deadline});
    if (hold_writes || !complete_neutral_on_submit) {
      ++held_frames;
    } else {
      ++written_frames;
    }
    return true;
  }

  void invalidate() override
  {
    neutral_written_to_host = false;
    ++invalidate_count;
  }
};

// A real PTY with scripted short writes/backpressure at the nonblocking syscall seam.
struct WriteGate
{
  void allow(size_t bytes)
  {
    std::lock_guard<std::mutex> lock(mutex);
    allowance = bytes;
    cv.notify_all();
  }

  bool wait_for_backpressure(unsigned count)
  {
    std::unique_lock<std::mutex> lock(mutex);
    return cv.wait_for(lock, 1s, [&]() {return blocked >= count;});
  }

  // What the port took, without the handshake queries that open the stream.
  std::string accepted_bytes()
  {
    std::lock_guard<std::mutex> lock(mutex);
    std::string bytes = accepted;
    while (bytes.rfind("Q\n", 0) == 0) {
      bytes.erase(0, 2);
    }
    return bytes;
  }

  std::mutex mutex;
  std::condition_variable cv;
  size_t allowance{std::string::npos};
  unsigned blocked{0};
  bool wake_pending{false};
  std::string accepted;
};

struct ReleaseWriteGate
{
  ~ReleaseWriteGate() {gate.allow(std::string::npos);}
  WriteGate & gate;
};

class GatedSerialPort : public SerialPort
{
public:
  GatedSerialPort(std::unique_ptr<PosixSerialPort> port, WriteGate & gate)
  : port_(std::move(port)), gate_(gate) {}

  ReadResult read_byte(std::chrono::milliseconds timeout) override
  {
    return port_->read_byte(timeout);
  }

  size_t write_some(std::string_view data, std::string & error) override
  {
    std::lock_guard<std::mutex> lock(gate_.mutex);
    if (gate_.allowance == 0) {
      return 0;
    }
    const auto written = port_->write_some(data.substr(0, gate_.allowance), error);
    gate_.accepted.append(data.substr(0, written));
    if (gate_.allowance != std::string::npos) {
      gate_.allowance -= written;
    }
    return written;
  }

  void wait_writable(std::chrono::milliseconds timeout, std::string & error) override
  {
    std::unique_lock<std::mutex> lock(gate_.mutex);
    if (gate_.allowance != 0) {
      lock.unlock();
      port_->wait_writable(timeout, error);
      return;
    }
    if (!gate_.wake_pending) {
      ++gate_.blocked;
      gate_.cv.notify_all();
      gate_.cv.wait_for(lock, timeout, [&]() {return gate_.allowance != 0 || gate_.wake_pending;});
    }
    gate_.wake_pending = false;
  }

  void discard_input() override {port_->discard_input();}

  void wake() override
  {
    std::lock_guard<std::mutex> lock(gate_.mutex);
    gate_.wake_pending = true;
    gate_.cv.notify_all();
    port_->wake();
  }

private:
  std::unique_ptr<PosixSerialPort> port_;
  WriteGate & gate_;
};

SerialTransport::PortFactory gated_port(WriteGate & gate)
{
  return [&gate](const std::string & device, int baud, std::string & error)
         -> std::unique_ptr<SerialPort> {
           auto port = PosixSerialPort::open(device, baud, error);
           if (!port) {
             return nullptr;
           }
           return std::make_unique<GatedSerialPort>(std::move(port), gate);
         };
}

bool wait_until(const std::function<bool()> & predicate, std::chrono::milliseconds timeout = 1500ms)
{
  const auto deadline = SteadyClock::now() + timeout;
  while (SteadyClock::now() < deadline) {
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(5ms);
  }
  return predicate();
}

PhysicalAdapterConfig default_adapter_config()
{
  PhysicalAdapterConfig cfg;
  cfg.session_id = "sess-1";
  cfg.backend_session_id = "backend-1";
  cfg.max_speed = 0.30;
  cfg.max_steering = 0.45;
  cfg.command_timeout = 150ms;
  cfg.max_source_age = 150ms;
  cfg.future_tolerance = 10ms;
  cfg.clock_stall_timeout = 150ms;
  return cfg;
}

AuthorizedDriveInput make_drive(
  uint64_t seq, int64_t stamp_ns, double speed, double steering,
  const std::string & arm_id = "arm-1", const std::string & run_id = "run-1")
{
  AuthorizedDriveInput msg;
  msg.session_id = "sess-1";
  msg.backend_session_id = "backend-1";
  msg.arm_id = arm_id;
  msg.run_id = run_id;
  msg.sequence = seq;
  msg.frame_id = "base_link";
  msg.stamp_sec = stamp_ns / 1'000'000'000LL;
  msg.stamp_nanosec = stamp_ns % 1'000'000'000LL;
  msg.speed_mps = speed;
  msg.steering_angle_rad = steering;
  return msg;
}

TEST(ActuatorCalibrationTest, LoadsValidV1YamlAndFile)
{
  const auto cal = load_calibration_from_string(kValidCalibrationYaml);
  EXPECT_EQ(cal.version, 1);
  EXPECT_EQ(cal.provenance.board, "Dinoco ESP32-WROOM-32");
  EXPECT_DOUBLE_EQ(cal.min_moving_speed(), 0.10);
  EXPECT_DOUBLE_EQ(cal.max_measured_speed(), 0.50);
  EXPECT_DOUBLE_EQ(cal.min_measured_steering(), -0.50);
  EXPECT_DOUBLE_EQ(cal.max_measured_steering(), 0.55);

  char tmp_template[] = "/tmp/uamc_cal_test_XXXXXX";
  const int fd = ::mkstemp(tmp_template);
  ASSERT_GE(fd, 0);
  ::close(fd);
  {
    std::ofstream out(tmp_template);
    out << kValidCalibrationYaml;
  }
  const auto from_file = load_calibration_file(tmp_template);
  ::unlink(tmp_template);
  EXPECT_EQ(from_file.version, 1);
  EXPECT_EQ(from_file.steering.samples.size(), 5U);
  EXPECT_EQ(from_file.throttle.samples.size(), 4U);

  EXPECT_THROW(load_calibration_file("/tmp/uamc_nonexistent_cal_file.yaml"), std::invalid_argument);
}

TEST(ActuatorCalibrationTest, RejectsDuplicateMissingAndExtraKeys)
{
  const std::string dup_root = std::string(kValidCalibrationYaml) + "\nversion: 1\n";
  EXPECT_THROW(load_calibration_from_string(dup_root), std::invalid_argument);

  std::string dup_prov = kValidCalibrationYaml;
  const auto pos = dup_prov.find("  servo:");
  ASSERT_NE(pos, std::string::npos);
  dup_prov.insert(pos, "  esc: \"Duplicate ESC\"\n");
  EXPECT_THROW(load_calibration_from_string(dup_prov), std::invalid_argument);

  const std::string extra_root = std::string(kValidCalibrationYaml) + "\nextra: 123\n";
  EXPECT_THROW(load_calibration_from_string(extra_root), std::invalid_argument);

  std::string missing_prov = kValidCalibrationYaml;
  const auto ref_pos = missing_prov.find("  reference:");
  ASSERT_NE(ref_pos, std::string::npos);
  const auto ref_end = missing_prov.find('\n', ref_pos);
  missing_prov.erase(ref_pos, ref_end - ref_pos + 1);
  EXPECT_THROW(load_calibration_from_string(missing_prov), std::invalid_argument);

  const std::string extra_curve = R"YAML(
version: 1
provenance:
  board: "b"
  firmware: "f"
  esc: "e"
  servo: "s"
  measured_on: "2026-12-06"
  method: "m"
  conditions: "c"
  reference: "r"
steering:
  deadband_rad: 0.01
  extra_field: 0.0
  samples:
    - [-0.5, -0.5]
    - [0.0, 0.0]
    - [0.5, 0.5]
throttle:
  deadband_mps: 0.01
  samples:
    - [0.0, 0.0]
    - [0.1, 0.2]
)YAML";
  EXPECT_THROW(load_calibration_from_string(extra_curve), std::invalid_argument);
}

TEST(ActuatorCalibrationTest, RejectsPlaceholderEmptyAndNonStringProvenance)
{
  const std::vector<std::string> bad_values = {
    "\"\"", "\"   \"", "\"TODO\"", "\"unknown\"", "\"Placeholder\"",
    "\"tbd\"", "\"example\"", "\"unmeasured\"", "\"none\"", "123", "true", "null"
  };
  for (const auto & bad : bad_values) {
    std::string yaml = kValidCalibrationYaml;
    const auto pos = yaml.find("\"MG996R\"");
    ASSERT_NE(pos, std::string::npos);
    yaml.replace(pos, 8, bad);
    EXPECT_THROW(load_calibration_from_string(yaml), std::invalid_argument) << "bad=" << bad;
  }
}

TEST(ActuatorCalibrationTest, RejectsBooleansNanInfStringsAndOutOfRangeOutputs)
{
  const std::vector<std::string> bad_numbers = {
    "true", "false", "yes", "no", ".nan", ".inf", "-.inf", "\"0.5\"", "1.01", "-1.01", "0x1p0"
  };
  for (const auto & bad : bad_numbers) {
    std::string yaml = kValidCalibrationYaml;
    const auto pos = yaml.find("-0.80");
    ASSERT_NE(pos, std::string::npos);
    yaml.replace(pos, 5, bad);
    EXPECT_THROW(load_calibration_from_string(yaml), std::invalid_argument) << "bad=" << bad;
  }

  // Reject non-1 or non-integer version.
  for (const char * ver : {"2", "0", "1.0", "\"1\"", "true"}) {
    std::string yaml = kValidCalibrationYaml;
    const auto pos = yaml.find("version: 1");
    ASSERT_NE(pos, std::string::npos);
    yaml.replace(pos, 10, std::string("version: ") + ver);
    EXPECT_THROW(load_calibration_from_string(yaml), std::invalid_argument) << "ver=" << ver;
  }
}

TEST(ActuatorCalibrationTest, RequiresDecimalSyntaxForExplicitIntegerTag)
{
  for (const std::string scalar : {"!!int 0.5", "!!int 0e0", "!!int 0.0"}) {
    std::string yaml(kValidCalibrationYaml);
    yaml.replace(yaml.find("0.02"), 4, scalar);
    EXPECT_THROW(load_calibration_from_string(yaml), std::invalid_argument) << scalar;
  }
  std::string yaml(kValidCalibrationYaml);
  yaml.replace(yaml.find("0.02"), 4, "!!int +0");
  EXPECT_DOUBLE_EQ(load_calibration_from_string(yaml).steering.deadband, 0.0);
}

TEST(ActuatorCalibrationTest, RejectsAmbiguousYamlNumbersThatVaryFromV1)
{
  const auto replace_deadband = [](const std::string & value) {
      std::string yaml(kValidCalibrationYaml);
      const auto pos = yaml.find("deadband_rad: 0.02");
      yaml.replace(pos, std::string("deadband_rad: 0.02").size(),
        std::string("deadband_rad: ") + value);
      return yaml;
    };
  // v1 (PyYAML SafeLoader) values that a plain strtod would silently change.
  // Octal integers: "010" reads as 8 in v1; reject rather than reinterpret as 10.
  for (const std::string bad : {"010", "+010", "-010", "00", "01", "0_0", "1_000"}) {
    EXPECT_THROW(load_calibration_from_string(replace_deadband(bad)), std::invalid_argument)
      << bad;
  }
  // Float forms v1 treats as strings or parses differently: no silent changes.
  for (const std::string bad : {"1e-3", "1e3", "1.0e3", "1E-3", ".5", "-.5", "0.", "00.5"}) {
    EXPECT_THROW(load_calibration_from_string(replace_deadband(bad)), std::invalid_argument)
      << bad;
  }
  // Explicit tags keep the strict subsets: canonical forms still load.
  EXPECT_DOUBLE_EQ(
    load_calibration_from_string(replace_deadband("!!float 0.02")).steering.deadband, 0.02);
  EXPECT_NEAR(
    load_calibration_from_string(replace_deadband("!!float 1.0e-3")).steering.deadband,
    0.001, 1e-12);
  EXPECT_DOUBLE_EQ(
    load_calibration_from_string(replace_deadband("!!int 0")).steering.deadband, 0.0);
}

TEST(ActuatorCalibrationTest, RejectsNonIncreasingInputsAndNonMonotonicOutputs)
{
  // Non-increasing steering inputs (duplicate 0.0).
  {
    std::string yaml = kValidCalibrationYaml;
    const auto pos = yaml.find("[-0.20, -0.30]");
    ASSERT_NE(pos, std::string::npos);
    yaml.replace(pos, 14, "[0.00, -0.30]");
    EXPECT_THROW(load_calibration_from_string(yaml), std::invalid_argument);
  }

  // Non-monotonic outputs (peaks then drops).
  {
    std::string yaml = kValidCalibrationYaml;
    const auto pos = yaml.find("[0.25, 0.45]");
    ASSERT_NE(pos, std::string::npos);
    yaml.replace(pos, 12, "[0.25, 0.95]");
    EXPECT_THROW(load_calibration_from_string(yaml), std::invalid_argument);
  }

  // Flat output plateau (not strictly monotonic).
  {
    std::string yaml = kValidCalibrationYaml;
    const auto pos = yaml.find("[0.30, 0.45]");
    ASSERT_NE(pos, std::string::npos);
    yaml.replace(pos, 12, "[0.30, 0.15]");
    EXPECT_THROW(load_calibration_from_string(yaml), std::invalid_argument);
  }
}

TEST(ActuatorCalibrationTest, RejectsInvalidSteeringCenterDirectionsAndThrottleNeutral)
{
  // Missing zero center in steering.
  const std::string no_zero = R"YAML(
version: 1
provenance:
  board: "b"
  firmware: "f"
  esc: "e"
  servo: "s"
  measured_on: "2026-12-06"
  method: "m"
  conditions: "c"
  reference: "r"
steering:
  deadband_rad: 0.01
  samples:
    - [-0.5, -0.5]
    - [-0.1, -0.1]
    - [0.5, 0.5]
throttle:
  deadband_mps: 0.01
  samples:
    - [0.0, 0.0]
    - [0.1, 0.2]
)YAML";
  EXPECT_THROW(load_calibration_from_string(no_zero), std::invalid_argument);

  // Single-direction steering (no negative travel).
  const std::string single_dir = R"YAML(
version: 1
provenance:
  board: "b"
  firmware: "f"
  esc: "e"
  servo: "s"
  measured_on: "2026-12-06"
  method: "m"
  conditions: "c"
  reference: "r"
steering:
  deadband_rad: 0.01
  samples:
    - [0.0, 0.0]
    - [0.2, 0.2]
    - [0.5, 0.5]
throttle:
  deadband_mps: 0.01
  samples:
    - [0.0, 0.0]
    - [0.1, 0.2]
)YAML";
  EXPECT_THROW(load_calibration_from_string(single_dir), std::invalid_argument);

  // Invalid throttle neutral (first sample != 0.0).
  const std::string bad_throttle_neutral = R"YAML(
version: 1
provenance:
  board: "b"
  firmware: "f"
  esc: "e"
  servo: "s"
  measured_on: "2026-12-06"
  method: "m"
  conditions: "c"
  reference: "r"
steering:
  deadband_rad: 0.01
  samples:
    - [-0.5, -0.5]
    - [0.0, 0.0]
    - [0.5, 0.5]
throttle:
  deadband_mps: 0.01
  samples:
    - [0.02, 0.0]
    - [0.10, 0.2]
)YAML";
  EXPECT_THROW(load_calibration_from_string(bad_throttle_neutral), std::invalid_argument);

  // First moving throttle sample <= deadband.
  const std::string bad_throttle_deadband = R"YAML(
version: 1
provenance:
  board: "b"
  firmware: "f"
  esc: "e"
  servo: "s"
  measured_on: "2026-12-06"
  method: "m"
  conditions: "c"
  reference: "r"
steering:
  deadband_rad: 0.01
  samples:
    - [-0.5, -0.5]
    - [0.0, 0.0]
    - [0.5, 0.5]
throttle:
  deadband_mps: 0.10
  samples:
    - [0.0, 0.0]
    - [0.10, 0.2]
)YAML";
  EXPECT_THROW(load_calibration_from_string(bad_throttle_deadband), std::invalid_argument);
}

TEST(ActuatorCalibrationTest, ValidateCapsAndMapCommand)
{
  const auto cal = load_calibration_from_string(kValidCalibrationYaml);

  EXPECT_NO_THROW(cal.validate_caps(0.10, 0.50));
  EXPECT_NO_THROW(cal.validate_caps(0.50, 0.50));
  EXPECT_THROW(cal.validate_caps(0.09, 0.40), std::invalid_argument);
  EXPECT_THROW(cal.validate_caps(0.51, 0.40), std::invalid_argument);
  EXPECT_THROW(cal.validate_caps(0.30, 0.0), std::invalid_argument);
  EXPECT_THROW(cal.validate_caps(0.30, 0.51), std::invalid_argument);  // -0.51 < -0.50
  EXPECT_THROW(
    cal.validate_caps(std::numeric_limits<double>::quiet_NaN(), 0.30), std::invalid_argument);

  // Neutral command.
  const auto neutral = cal.neutral_command();
  EXPECT_DOUBLE_EQ(neutral.steering, 0.025);
  EXPECT_DOUBLE_EQ(neutral.throttle, -0.010);
  EXPECT_FALSE(neutral.sub_minimum_speed);

  // Deadband clamps small steering to exact calibrated center.
  const auto deadband_cmd = cal.map_command(0.0, 0.019);
  EXPECT_DOUBLE_EQ(deadband_cmd.steering, 0.025);
  EXPECT_DOUBLE_EQ(deadband_cmd.throttle, -0.010);
  EXPECT_FALSE(deadband_cmd.sub_minimum_speed);

  // Sub-minimum positive speed maps to neutral throttle with flag.
  const auto sub_min = cal.map_command(0.05, 0.25);
  EXPECT_TRUE(sub_min.sub_minimum_speed);
  EXPECT_DOUBLE_EQ(sub_min.throttle, -0.010);
  EXPECT_DOUBLE_EQ(sub_min.steering, 0.45);

  // Asymmetric piecewise linear interpolation.
  // Steering: (-0.50, -0.80) -> (-0.20, -0.30): midpoint -0.35 -> -0.55.
  // Throttle: (0.10, 0.15) -> (0.30, 0.45): midpoint 0.20 -> 0.30.
  const auto neg_interp = cal.map_command(0.20, -0.35);
  EXPECT_FALSE(neg_interp.sub_minimum_speed);
  EXPECT_NEAR(neg_interp.steering, -0.55, 1e-9);
  EXPECT_NEAR(neg_interp.throttle, 0.30, 1e-9);

  // Positive steering segment: (0.25, 0.45) -> (0.55, 0.90): 0.40 -> 0.675.
  // Throttle segment: (0.30, 0.45) -> (0.50, 0.85): 0.40 -> 0.65.
  const auto pos_interp = cal.map_command(0.40, 0.40);
  EXPECT_FALSE(pos_interp.sub_minimum_speed);
  EXPECT_NEAR(pos_interp.steering, 0.675, 1e-9);
  EXPECT_NEAR(pos_interp.throttle, 0.65, 1e-9);

  // Reverse and out-of-envelope rejection.
  EXPECT_THROW(cal.map_command(-0.01, 0.0), std::invalid_argument);
  EXPECT_THROW(cal.map_command(0.51, 0.0), std::invalid_argument);
  EXPECT_THROW(cal.map_command(0.20, -0.51), std::invalid_argument);
  EXPECT_THROW(cal.map_command(0.20, 0.56), std::invalid_argument);
}
TEST(Esp32ProtocolTest, EncodeDriveCommandFormattingAndBounds)
{
  EXPECT_EQ(encode_drive_command(0.0, 0.0), "S,0.000,0.000\n");
  EXPECT_EQ(encode_drive_command(-0.0, -0.0004), "S,0.000,0.000\n");
  EXPECT_EQ(encode_drive_command(-0.1234, 0.9876), "S,-0.123,0.988\n");
  EXPECT_EQ(encode_drive_command(-1.0, 1.0), "S,-1.000,1.000\n");

  EXPECT_THROW(encode_drive_command(1.001, 0.0), std::invalid_argument);
  EXPECT_THROW(encode_drive_command(0.0, -1.001), std::invalid_argument);
  EXPECT_THROW(
    encode_drive_command(std::numeric_limits<double>::quiet_NaN(), 0.0), std::invalid_argument);
  EXPECT_THROW(
    encode_drive_command(0.0, std::numeric_limits<double>::infinity()), std::invalid_argument);
}

TEST(Esp32ProtocolTest, Crc16CcittFalseMatchesStandardAndFirmware)
{
  // Standard CRC-16/CCITT-FALSE check value for "123456789".
  EXPECT_EQ(crc16_ccitt_false("123456789"), 0x29B1U);

  // Verify round-trip against Round 5 W1 and I1 frame formats.
  const std::string w1_frame = make_crc_frame("W1,42,123456,O,32,2048,12");
  const std::string i1_frame = make_crc_frame("I1,7,200000,1,10,-20,981,1,-2,3");
  EXPECT_EQ(classify_esp32_line(w1_frame).kind, Esp32LineKind::TelemetryValid);
  EXPECT_EQ(classify_esp32_line(i1_frame).kind, Esp32LineKind::TelemetryValid);
}

TEST(Esp32ProtocolTest, ClassifyEsp32Lines)
{
  EXPECT_EQ(classify_esp32_line("READY,UAMC,2,DRIVE\n").kind, Esp32LineKind::ReadyDrive);
  EXPECT_EQ(
    classify_esp32_line("READY,UAMC,2,DRIVE\r\n").kind, Esp32LineKind::ReadyDrive);
  EXPECT_EQ(classify_esp32_line("READY,UAMC,1,SENSORS\n").kind, Esp32LineKind::ReadySensors);

  const auto fault = classify_esp32_line("FAULT,UAMC,2,PWM_ATTACH\n");
  EXPECT_EQ(fault.kind, Esp32LineKind::Fault);
  EXPECT_EQ(fault.detail, "FAULT,UAMC,2,PWM_ATTACH");

  // Valid vs corrupted telemetry.
  const std::string valid_w1 = make_crc_frame("W1,0,1000,O,32,1024,0");
  EXPECT_EQ(classify_esp32_line(valid_w1).kind, Esp32LineKind::TelemetryValid);

  std::string bad_crc_w1 = valid_w1;
  bad_crc_w1[bad_crc_w1.size() - 2] =
    (bad_crc_w1[bad_crc_w1.size() - 2] == '0') ? '1' : '0';
  EXPECT_EQ(classify_esp32_line(bad_crc_w1).kind, Esp32LineKind::TelemetryInvalid);
  EXPECT_EQ(classify_esp32_line("I1,0,1000,1,0,0,0,0,0,0,abcd\n").kind,
    Esp32LineKind::TelemetryInvalid);
  EXPECT_EQ(classify_esp32_line("W1,0000\n").kind, Esp32LineKind::TelemetryInvalid);
  EXPECT_EQ(classify_esp32_line("I1,truncated\n").kind, Esp32LineKind::TelemetryInvalid);

  // Unknown lines.
  EXPECT_EQ(classify_esp32_line("HELLO\n").kind, Esp32LineKind::Unknown);
  EXPECT_EQ(classify_esp32_line("READY,UAMC,3,DRIVE\n").kind, Esp32LineKind::Unknown);
  EXPECT_EQ(classify_esp32_line("READY,UAMC,1,DRIVE\n").kind, Esp32LineKind::Unknown);
  EXPECT_EQ(classify_esp32_line("READY,UAMC,2,LEGACY_PWM\n").kind, Esp32LineKind::Unknown);
  EXPECT_EQ(
    classify_esp32_line("READY,UAMC,1,LEGACY_PWM\n").kind, Esp32LineKind::ReadyOldDrive);
  EXPECT_EQ(classify_esp32_line("\n").kind, Esp32LineKind::Unknown);
}

TEST(Esp32ProtocolTest, IncompleteControlRecordDetection)
{
  // Prefixes and splits of a firmware control record inhibit TX.
  for (const std::string_view partial : {
    "R", "RE", "REA", "READ", "READY", "READY,", "READY,U", "READY,UAMC",
    "READY,UAMC,1", "READY,UAMC,1,", "READY,UAMC,2,D", "READY,UAMC,2,DRIV",
    "READY,UAMC,2,DRIVE", "READY,UAMC,2,DRIVE\r", "READY,UAMC,1,SENSO",
    "F", "FA", "FAU", "FAUL", "FAULT", "FAULT,", "FAULT,UAMC,",
    "FAULT,UAMC,2,PWM_ATTACH",
  }) {
    EXPECT_TRUE(is_incomplete_control_record(partial)) << partial;
  }
  // Telemetry, noise and unknown data do not inhibit TX. Newline-complete
  // records are cleared by the caller before they reach this check.
  for (const std::string_view other : {
    "", "W", "I", "S", "W1", "I1", "1", "READ!", "FAULTY", "F0", "RES",
    "W1,2,110000,V,32,100,5", "0", "HELLO",
  }) {
    EXPECT_FALSE(is_incomplete_control_record(other)) << other;
  }
}
TEST(PhysicalAdapterCoreTest, StartupNeutralRequalificationAndFiltering)
{
  const auto cal = load_calibration_from_string(kValidCalibrationYaml);
  FakeActuatorSink sink;
  PhysicalAdapterCore core(default_adapter_config(), cal, sink);

  const auto t0 = SteadyClock::now();
  const int64_t ros0 = 1'000'000'000LL;

  EXPECT_TRUE(core.needs_neutral_requalification());
  const auto status0 = core.tick(ros0, t0);
  EXPECT_TRUE(status0.ready);
  EXPECT_EQ(status0.backend_session_id, "backend-1");

  // Mismatched session or backend is ignored without incrementing sequence or faulting.
  auto wrong_sess = make_drive(1, ros0, 0.20, 0.0);
  wrong_sess.session_id = "other-sess";
  core.on_authorized_drive(wrong_sess, ros0 + 10'000'000LL, t0 + 10ms);
  EXPECT_EQ(core.last_sequence(), 0U);
  EXPECT_EQ(sink.invalidate_count, 0);

  auto wrong_backend = make_drive(1, ros0, 0.20, 0.0);
  wrong_backend.backend_session_id = "other-backend";
  core.on_authorized_drive(wrong_backend, ros0 + 20'000'000LL, t0 + 20ms);
  EXPECT_EQ(core.last_sequence(), 0U);
  EXPECT_EQ(sink.invalidate_count, 0);

  // Nonzero command before neutral requalification is rejected.
  core.on_authorized_drive(make_drive(1, ros0 + 20'000'000LL, 0.20, 0.0), ros0 + 30'000'000LL,
    t0 + 30ms);
  EXPECT_TRUE(core.needs_neutral_requalification());
  EXPECT_FALSE(core.motion_active());
  EXPECT_EQ(sink.submissions.size(), 0U);
  EXPECT_EQ(sink.invalidate_count, 1);

  // Non-deadband steering with zero speed also does not qualify as neutral.
  core.on_authorized_drive(make_drive(2, ros0 + 35'000'000LL, 0.0, 0.20), ros0 + 40'000'000LL,
    t0 + 40ms);
  EXPECT_TRUE(core.needs_neutral_requalification());
  EXPECT_EQ(sink.invalidate_count, 1);

  // Valid neutral command (within deadband) clears requalification after host write.
  core.on_authorized_drive(
    make_drive(3, ros0 + 45'000'000LL, 0.0, 0.01, "", ""), ros0 + 50'000'000LL, t0 + 50ms);
  core.tick(ros0 + 50'000'000LL, t0 + 50ms);
  EXPECT_FALSE(core.needs_neutral_requalification());
  EXPECT_FALSE(core.motion_active());
  ASSERT_EQ(sink.submissions.size(), 1U);
  EXPECT_DOUBLE_EQ(sink.submissions.back().steering, 0.025);
  EXPECT_DOUBLE_EQ(sink.submissions.back().throttle, -0.010);

  // Stale/duplicate sequence is ignored.
  core.on_authorized_drive(make_drive(3, ros0 + 55'000'000LL, 0.20, 0.0), ros0 + 60'000'000LL,
    t0 + 60ms);
  EXPECT_EQ(sink.submissions.size(), 1U);

  // Now a valid armed nonzero drive command succeeds.
  core.on_authorized_drive(make_drive(4, ros0 + 65'000'000LL, 0.20, -0.35), ros0 + 70'000'000LL,
    t0 + 70ms);
  EXPECT_TRUE(core.motion_active());
  ASSERT_EQ(sink.submissions.size(), 2U);
  EXPECT_NEAR(sink.submissions.back().steering, -0.55, 1e-9);
  EXPECT_NEAR(sink.submissions.back().throttle, 0.30, 1e-9);
}

TEST(PhysicalAdapterCoreTest, RejectsContractViolationsAndRequiresRequalification)
{
  const auto cal = load_calibration_from_string(kValidCalibrationYaml);
  FakeActuatorSink sink;
  PhysicalAdapterCore core(default_adapter_config(), cal, sink);

  auto t = SteadyClock::now();
  int64_t ros = 2'000'000'000LL;
  uint64_t seq = 1;

  auto requalify_and_drive = [&]() {
      ros += 20'000'000LL;
      t += 20ms;
      core.on_authorized_drive(make_drive(seq++, ros, 0.0, 0.0), ros, t);
      core.tick(ros, t);
      ASSERT_FALSE(core.needs_neutral_requalification());
      ros += 20'000'000LL;
      t += 20ms;
      core.on_authorized_drive(make_drive(seq++, ros, 0.20, 0.0), ros, t);
      ASSERT_TRUE(core.motion_active());
    };

  // Wrong frame_id.
  requalify_and_drive();
  ros += 20'000'000LL;
  t += 20ms;
  auto bad_frame = make_drive(seq++, ros, 0.20, 0.0);
  bad_frame.frame_id = "odom";
  core.on_authorized_drive(bad_frame, ros, t);
  EXPECT_TRUE(core.needs_neutral_requalification());
  EXPECT_FALSE(core.motion_active());

  // Stale source age (> 150ms).
  requalify_and_drive();
  ros += 20'000'000LL;
  t += 20ms;
  core.on_authorized_drive(make_drive(seq++, ros - 160'000'000LL, 0.20, 0.0), ros, t);
  EXPECT_TRUE(core.needs_neutral_requalification());

  // Future skew (< -10ms).
  requalify_and_drive();
  ros += 20'000'000LL;
  t += 20ms;
  core.on_authorized_drive(make_drive(seq++, ros + 20'000'000LL, 0.20, 0.0), ros, t);
  EXPECT_TRUE(core.needs_neutral_requalification());

  // Missing arm_id / run_id when speed > 0.
  requalify_and_drive();
  ros += 20'000'000LL;
  t += 20ms;
  core.on_authorized_drive(make_drive(seq++, ros, 0.20, 0.0, "", "run-1"), ros, t);
  EXPECT_TRUE(core.needs_neutral_requalification());

  requalify_and_drive();
  ros += 20'000'000LL;
  t += 20ms;
  core.on_authorized_drive(make_drive(seq++, ros, 0.20, 0.0, "arm-1", ""), ros, t);
  EXPECT_TRUE(core.needs_neutral_requalification());

  // Exceeding speed / steering envelope or non-finite values.
  requalify_and_drive();
  ros += 20'000'000LL;
  t += 20ms;
  core.on_authorized_drive(make_drive(seq++, ros, 0.35, 0.0), ros, t);
  EXPECT_TRUE(core.needs_neutral_requalification());

  requalify_and_drive();
  ros += 20'000'000LL;
  t += 20ms;
  core.on_authorized_drive(make_drive(seq++, ros, 0.20, 0.46), ros, t);
  EXPECT_TRUE(core.needs_neutral_requalification());

  requalify_and_drive();
  ros += 20'000'000LL;
  t += 20ms;
  core.on_authorized_drive(
    make_drive(seq++, ros, std::numeric_limits<double>::quiet_NaN(), 0.0), ros, t);
  EXPECT_TRUE(core.needs_neutral_requalification());
}

TEST(PhysicalAdapterCoreTest, WatchdogTimeoutClockRollbackAndClockStall)
{
  const auto cal = load_calibration_from_string(kValidCalibrationYaml);
  FakeActuatorSink sink;
  PhysicalAdapterCore core(default_adapter_config(), cal, sink);

  auto t = SteadyClock::now();
  int64_t ros = 5'000'000'000LL;
  core.on_authorized_drive(make_drive(1, ros, 0.0, 0.0), ros, t);
  ros += 20'000'000LL;
  t += 20ms;
  core.on_authorized_drive(make_drive(2, ros, 0.20, 0.0), ros, t);
  ASSERT_TRUE(core.motion_active());
  const int inv_before = sink.invalidate_count;

  // Keep ROS clock advancing, but let command expire (> 150ms).
  ros += 100'000'000LL;
  t += 100ms;
  EXPECT_TRUE(core.tick(ros, t).ready);
  EXPECT_TRUE(core.motion_active());

  ros += 60'000'000LL;
  t += 60ms;
  const auto status_expired = core.tick(ros, t);
  EXPECT_TRUE(status_expired.ready);
  EXPECT_FALSE(core.motion_active());
  EXPECT_TRUE(core.needs_neutral_requalification());
  EXPECT_EQ(sink.invalidate_count, inv_before + 1);

  // Requalify and start moving again.
  ros += 20'000'000LL;
  t += 20ms;
  core.on_authorized_drive(make_drive(3, ros, 0.0, 0.0), ros, t);
  ros += 20'000'000LL;
  t += 20ms;
  core.on_authorized_drive(make_drive(4, ros, 0.20, 0.0), ros, t);
  ASSERT_TRUE(core.motion_active());

  // ROS clock stall: wall advances > 150ms without ROS clock advancing.
  t += 160ms;
  const auto status_stalled = core.tick(ros, t);
  EXPECT_FALSE(status_stalled.ready);
  EXPECT_FALSE(core.motion_active());
  EXPECT_TRUE(core.needs_neutral_requalification());

  // ROS clock resumes -> ready again (still requires neutral requalification).
  ros += 20'000'000LL;
  t += 20ms;
  EXPECT_TRUE(core.tick(ros, t).ready);
  EXPECT_TRUE(core.needs_neutral_requalification());
  core.on_authorized_drive(make_drive(5, ros, 0.0, 0.0), ros, t);
  core.tick(ros, t);
  EXPECT_FALSE(core.needs_neutral_requalification());

  // ROS clock rollback permanently marks clock_reset.
  ros -= 1'000'000LL;
  t += 20ms;
  const auto status_rollback = core.tick(ros, t);
  EXPECT_FALSE(status_rollback.ready);
  EXPECT_TRUE(core.clock_reset());
  EXPECT_NE(status_rollback.reason.find("reset"), std::string::npos);

  // Even if ROS clock later moves forward, reset remains latched.
  ros += 100'000'000LL;
  t += 20ms;
  EXPECT_FALSE(core.tick(ros, t).ready);
}

TEST(PhysicalAdapterCoreTest, ChecksPriorExpiryAndStallBeforeRenewalWithoutTick)
{
  for (const auto & scenario : {"wall expiry", "ROS source expiry", "clock stall"}) {
    SCOPED_TRACE(scenario);
    auto config = default_adapter_config();
    const bool stall = std::string_view(scenario) == "clock stall";
    const bool source_expiry = std::string_view(scenario) == "ROS source expiry";
    config.clock_stall_timeout = stall ? 50ms : 500ms;
    const auto wall = SteadyClock::now();
    constexpr int64_t ros = 10'000'000'000LL;
    FakeActuatorSink sink;
    PhysicalAdapterCore core(config, load_calibration_from_string(kValidCalibrationYaml), sink);
    core.on_authorized_drive(make_drive(1, ros, 0.0, 0.0), ros, wall);
    core.on_authorized_drive(make_drive(2, ros, 0.20, 0.0), ros, wall);
    ASSERT_TRUE(core.motion_active());

    const auto renewal_wall = wall + (source_expiry || stall ? 60ms : 151ms);
    const auto renewal_ros = ros + (source_expiry ? 151'000'000LL : 10'000'000LL);
    core.on_authorized_drive(
      make_drive(3, renewal_ros, 0.20, 0.0), renewal_ros, renewal_wall);
    EXPECT_EQ(sink.submissions.size(), 2U);
    EXPECT_EQ(sink.invalidate_count, 1);
    EXPECT_FALSE(core.motion_active());
    EXPECT_TRUE(core.needs_neutral_requalification());
    EXPECT_EQ(core.last_fault_reason(),
      stall ? "ROS clock reset or stalled" : "Authorized drive command expired");
  }
}

TEST(PhysicalAdapterCoreTest, QualifiesOnlyAfterHostWriteAndWatchesMotionUntilStopWritten)
{
  auto config = default_adapter_config();
  config.clock_stall_timeout = 500ms;
  const auto wall = SteadyClock::now();
  constexpr int64_t ros = 10'000'000'000LL;
  FakeActuatorSink sink;
  sink.complete_neutral_on_submit = false;
  PhysicalAdapterCore core(config, load_calibration_from_string(kValidCalibrationYaml), sink);
  core.on_authorized_drive(make_drive(1, ros, 0.20, 0.0), ros, wall);
  core.on_authorized_drive(make_drive(2, ros, 0.0, 0.0), ros, wall);
  core.on_authorized_drive(make_drive(3, ros, 0.20, 0.0), ros, wall);
  EXPECT_TRUE(core.needs_neutral_requalification());
  EXPECT_FALSE(core.motion_active());
  ASSERT_EQ(sink.submissions.size(), 1U);
  EXPECT_EQ(sink.invalidate_count, 1);
  sink.neutral_written_to_host = true;
  core.on_authorized_drive(make_drive(4, ros, 0.20, 0.0), ros, wall);
  EXPECT_FALSE(core.needs_neutral_requalification());
  EXPECT_TRUE(core.motion_active());

  const int64_t later_ros = ros + 140'000'000LL;
  core.on_authorized_drive(make_drive(5, later_ros, 0.0, 0.0), later_ros, wall + 140ms);
  EXPECT_TRUE(core.motion_active());
  core.on_authorized_drive(make_drive(6, later_ros, 0.20, 0.0), later_ros, wall + 141ms);
  ASSERT_EQ(sink.submissions.size(), 3U);
  EXPECT_TRUE(core.motion_active());
  core.tick(ros + 151'000'000LL, wall + 151ms);
  EXPECT_EQ(sink.invalidate_count, 2);
  EXPECT_TRUE(core.needs_neutral_requalification());
}

TEST(PhysicalAdapterCoreTest, MalformedWireTimestampsRespectIdentityAndFaultToNeutral)
{
  constexpr int64_t ros = 10'000'000'000LL;
  const auto wall = SteadyClock::now();
  for (const auto nanosec : {0U, 1'000'000'000U}) {
    SCOPED_TRACE(nanosec);
    FakeActuatorSink sink;
    PhysicalAdapterCore core(default_adapter_config(),
      load_calibration_from_string(kValidCalibrationYaml), sink);
    core.on_authorized_drive(make_drive(1, ros, 0.0, 0.0), ros, wall);
    core.on_authorized_drive(make_drive(2, ros, 0.20, 0.0), ros, wall);
    ASSERT_TRUE(core.motion_active());
    auto malformed = make_drive(3, ros, 0.20, 0.0);
    malformed.stamp_sec = nanosec == 0 ? -1 : 9;
    malformed.stamp_nanosec = nanosec;
    malformed.session_id = "foreign";
    EXPECT_NO_THROW(core.on_authorized_drive(malformed, ros, wall));
    EXPECT_EQ(core.last_sequence(), 2U);
    EXPECT_TRUE(core.motion_active());
    EXPECT_EQ(sink.invalidate_count, 0);
    malformed.session_id = "sess-1";
    EXPECT_NO_THROW(core.on_authorized_drive(malformed, ros, wall));
    EXPECT_EQ(core.last_sequence(), 3U);
    EXPECT_FALSE(core.motion_active());
    EXPECT_EQ(sink.invalidate_count, 1);
    EXPECT_TRUE(core.needs_neutral_requalification());
    EXPECT_EQ(core.last_fault_reason(), "Malformed authorized drive timestamp");
  }
}

TEST(PhysicalAdapterCoreTest, QueuedRenewalCannotHideExpiryOfLastWrittenMotion)
{
  auto config = default_adapter_config();
  config.clock_stall_timeout = 500ms;
  const auto wall = SteadyClock::now();
  constexpr int64_t ros = 10'000'000'000LL;

  // Requalify, then write motion A with a 150 ms budget.
  FakeActuatorSink sink;
  PhysicalAdapterCore core(config, load_calibration_from_string(kValidCalibrationYaml), sink);
  core.on_authorized_drive(make_drive(1, ros, 0.0, 0.0), ros, wall);
  core.on_authorized_drive(make_drive(2, ros, 0.20, 0.0), ros, wall);
  ASSERT_TRUE(core.motion_active());

  // Queue renewal B 140 ms later, but hold it unwritten past A's deadline.
  sink.hold_writes = true;
  core.on_authorized_drive(make_drive(3, ros + 140'000'000LL, 0.20, 0.0),
    ros + 140'000'000LL, wall + 140ms);
  ASSERT_TRUE(core.motion_active());

  // A tick past A's deadline must fault and neutral: B is still unwritten.
  const auto status = core.tick(ros + 160'000'000LL, wall + 160ms);
  EXPECT_TRUE(core.needs_neutral_requalification());
  EXPECT_FALSE(core.motion_active());
  EXPECT_EQ(sink.invalidate_count, 1);
  EXPECT_EQ(core.last_fault_reason(), "Authorized drive command expired");
  EXPECT_TRUE(status.ready);

  // Ordinary timely renewal still works when B is written before A expires.
  FakeActuatorSink sink2;
  PhysicalAdapterCore core2(config, load_calibration_from_string(kValidCalibrationYaml), sink2);
  core2.on_authorized_drive(make_drive(1, ros, 0.0, 0.0), ros, wall);
  core2.on_authorized_drive(make_drive(2, ros, 0.20, 0.0), ros, wall);
  core2.on_authorized_drive(make_drive(3, ros + 140'000'000LL, 0.20, 0.0),
    ros + 140'000'000LL, wall + 140ms);
  EXPECT_TRUE(core2.motion_active());
  EXPECT_TRUE(core2.tick(ros + 149'000'000LL, wall + 149ms).ready);
  EXPECT_TRUE(core2.motion_active());
}

TEST(PhysicalAdapterCoreTest, HonestBackendStatusTracksTransportReadiness)
{
  const auto cal = load_calibration_from_string(kValidCalibrationYaml);
  FakeActuatorSink sink;
  sink.ready = false;
  sink.error_text = "Serial link unavailable: handshake timeout";
  PhysicalAdapterCore core(default_adapter_config(), cal, sink);

  const auto t = SteadyClock::now();
  const auto status = core.tick(1'000'000'000LL, t);
  EXPECT_FALSE(status.ready);
  EXPECT_EQ(status.backend_session_id, "backend-1");
  EXPECT_EQ(status.reason, "Serial link unavailable: handshake timeout");
}
TEST(SerialTransportPtyTest, HandshakeWithInterleavedTelemetryAndCalibratedNeutral)
{
  PtyPair pty{true};
  SerialTransportConfig cfg;
  cfg.device = pty.slave_path();
  cfg.baud = 115200;
  cfg.handshake_timeout = 1500ms;
  cfg.write_timeout = 100ms;
  cfg.neutral_steering = 0.025;
  cfg.neutral_throttle = -0.010;

  SerialTransport transport(cfg);

  // Emit valid W1 and I1 telemetry lines before READY.
  ASSERT_TRUE(pty.write_all(make_crc_frame("W1,0,1000,O,32,2048,0")));
  ASSERT_TRUE(pty.write_all(make_crc_frame("I1,0,1000,1,0,0,981,0,0,0")));
  std::this_thread::sleep_for(50ms);
  EXPECT_FALSE(transport.is_ready());
  EXPECT_FALSE(transport.status().failed);

  // Emit READY,UAMC,2,DRIVE -> transport must send calibrated neutral before ready.
  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));

  std::string initial_neutral;
  ASSERT_TRUE(pty.read_line(initial_neutral, 1500ms));
  EXPECT_EQ(initial_neutral, "S,0.025,-0.010\n");

  ASSERT_TRUE(wait_until([&]() {return transport.is_ready();}));
  EXPECT_TRUE(transport.neutral_written());
  EXPECT_FALSE(transport.status().failed);

  transport.close();
}

TEST(SerialTransportPtyTest, RejectsSensorsModeAndFaultBanner)
{
  {
    PtyPair pty{true};
    SerialTransportConfig cfg;
    cfg.device = pty.slave_path();
    cfg.handshake_timeout = 1000ms;
    SerialTransport transport(cfg);

    ASSERT_TRUE(pty.write_all("READY,UAMC,1,SENSORS\n"));
    ASSERT_TRUE(wait_until([&]() {return transport.status().failed;}));
    EXPECT_FALSE(transport.is_ready());
    EXPECT_NE(transport.status_error().find("SENSORS"), std::string::npos);
    transport.close();
  }

  {
    PtyPair pty{true};
    SerialTransportConfig cfg;
    cfg.device = pty.slave_path();
    cfg.handshake_timeout = 1000ms;
    SerialTransport transport(cfg);

    ASSERT_TRUE(pty.write_all("FAULT,UAMC,2,PWM_ATTACH\n"));
    ASSERT_TRUE(wait_until([&]() {return transport.status().failed;}));
    EXPECT_FALSE(transport.is_ready());
    EXPECT_NE(transport.status_error().find("PWM_ATTACH"), std::string::npos);
    transport.close();
  }
}

// The handshake against a board that is already running (opening the port does not reset it),
// or one that resets on open. The PTY master plays the board; `PtyPair pty{false}` keeps it
// silent until the test writes.
const char * const kBootText[] = {
  "ets Jun  8 2016 00:22:57\r\n", "\r\n", "rst:0x1 (POWERON_RESET),boot:0x13 (SPI_FAST_FLASH_BOOT)\r\n",
  "configsip: 0, SPIWP:0xee\r\n", "clk_drv:0x00,q_drv:0x00,d_drv:0x00,cs0_drv:0x00,hd_drv:0x00\r\n",
  "mode:DIO, clock div:2\r\n", "load:0x3fff0030,len:1156\r\n", "load:0x40078000,len:11456\r\n",
  "entry 0x400806b4\r\n"};

TEST(SerialTransportHandshakeTest, ARunningBoardAnswersOnlyAfterTheQueryWhileTelemetryFlows)
{
  PtyPair pty;
  SerialTransportConfig cfg;
  cfg.device = pty.slave_path();
  cfg.handshake_timeout = 3000ms;
  cfg.write_timeout = 100ms;
  SerialTransport transport(cfg);

  // The board streams telemetry but never volunteers the banner: the host must ask.
  ASSERT_TRUE(pty.wait_for_queries(1)) << "the host never sent a handshake query";
  ASSERT_TRUE(pty.write_all(make_crc_frame("W1,0,1000,B,32,2048,0")));
  ASSERT_TRUE(pty.write_all(make_crc_frame("I1,0,1000,1,0,0,981,0,0,0")));
  ASSERT_TRUE(pty.wait_for_queries(2)) << "the host did not repeat the query";
  EXPECT_FALSE(transport.is_ready());
  EXPECT_FALSE(transport.status().failed) << transport.status_error();
  ASSERT_TRUE(pty.write_all(make_crc_frame("W1,1,11000,V,32,2040,-8")));

  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
  std::string line;
  ASSERT_TRUE(pty.read_line(line, 1500ms));
  EXPECT_EQ(line, "S,0.000,0.000\n");
  ASSERT_TRUE(wait_until([&]() {return transport.is_ready();}));
  EXPECT_FALSE(transport.status().failed);
  EXPECT_GE(transport.status().handshake_queries, 2u);
  EXPECT_EQ(transport.status().handshake_noise_lines, 0u);
  transport.close();
}

TEST(SerialTransportHandshakeTest, ABoardThatResetsOnOpenToleratesItsBootTextBeforeTheBanner)
{
  PtyPair pty;
  SerialTransportConfig cfg;
  cfg.device = pty.slave_path();
  cfg.handshake_timeout = 3000ms;
  cfg.write_timeout = 100ms;
  SerialTransport transport(cfg);

  ASSERT_TRUE(pty.wait_for_queries(1));
  for (const char * text : kBootText) {
    ASSERT_TRUE(pty.write_all(text));
  }
  ASSERT_TRUE(pty.write_all(make_crc_frame("W1,0,1000,B,32,2048,0")));
  std::this_thread::sleep_for(100ms);
  EXPECT_FALSE(transport.status().failed) << transport.status_error();
  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
  std::string line;
  ASSERT_TRUE(pty.read_line(line, 1500ms));
  EXPECT_EQ(line, "S,0.000,0.000\n");
  ASSERT_TRUE(wait_until([&]() {return transport.is_ready();}));
  EXPECT_EQ(transport.status().handshake_noise_lines, std::size(kBootText));
  transport.close();
}

TEST(SerialTransportHandshakeTest, APartialFirstLineIsTolerated)
{
  PtyPair pty;
  SerialTransportConfig cfg;
  cfg.device = pty.slave_path();
  cfg.handshake_timeout = 3000ms;
  cfg.write_timeout = 100ms;
  SerialTransport transport(cfg);

  ASSERT_TRUE(pty.wait_for_queries(1));
  // The tail of a wheel frame the host opened in the middle of, then good frames, then the banner.
  ASSERT_TRUE(pty.write_all("0,2048,3,1C2F\n"));
  ASSERT_TRUE(pty.write_all(make_crc_frame("I1,5,1000,1,0,0,981,0,0,0")));
  std::this_thread::sleep_for(100ms);
  EXPECT_FALSE(transport.status().failed) << transport.status_error();
  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
  ASSERT_TRUE(wait_until([&]() {return transport.is_ready();}, 3000ms)) << transport.status_error();
  EXPECT_EQ(transport.status().handshake_noise_lines, 1u);
  transport.close();
}

TEST(SerialTransportHandshakeTest, ABannerCutByAFlushIsRecoveredByTheNextQuery)
{
  PtyPair pty;
  SerialTransportConfig cfg;
  cfg.device = pty.slave_path();
  cfg.handshake_timeout = 3000ms;
  cfg.write_timeout = 100ms;
  SerialTransport transport(cfg);

  ASSERT_TRUE(pty.wait_for_queries(1));
  // Boot text without its final newline runs into the banner: that line is garbage.
  ASSERT_TRUE(pty.write_all("entry 0x400806b4READY,UAMC,2,DRIVE\n"));
  std::this_thread::sleep_for(100ms);
  EXPECT_FALSE(transport.is_ready());
  EXPECT_FALSE(transport.status().failed) << transport.status_error();
  const int seen = pty.queries();
  ASSERT_TRUE(pty.wait_for_queries(seen + 1));
  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
  ASSERT_TRUE(wait_until([&]() {return transport.is_ready();}, 3000ms)) << transport.status_error();
  transport.close();
}

TEST(SerialTransportHandshakeTest, SensorsBannerAndFaultStillFailAtOnceEvenAfterBootText)
{
  const std::vector<std::pair<std::string, std::string>> cases = {
    {"READY,UAMC,1,SENSORS\n", "SENSORS"},
    {"FAULT,UAMC,2,PWM_ATTACH\n", "PWM_ATTACH"},
  };
  for (const auto & [banner, expected] : cases) {
    PtyPair pty;
    SerialTransportConfig cfg;
    cfg.device = pty.slave_path();
    cfg.handshake_timeout = 3000ms;
    SerialTransport transport(cfg);

    ASSERT_TRUE(pty.wait_for_queries(1));
    ASSERT_TRUE(pty.write_all(kBootText[0]));
    ASSERT_TRUE(pty.write_all(kBootText[2]));
    ASSERT_TRUE(pty.write_all(banner));
    // Faster than a second query (250 ms): no waiting for the timeout, no more tolerance.
    ASSERT_TRUE(wait_until([&]() {return transport.status().failed;}, 200ms)) << banner;
    EXPECT_FALSE(transport.is_ready());
    EXPECT_NE(transport.status_error().find(expected), std::string::npos)
      << transport.status_error();
    transport.close();
  }
}

TEST(SerialTransportHandshakeTest, TooManyUnknownLinesAndAnOversizedLineFail)
{
  {
    PtyPair pty;
    SerialTransportConfig cfg;
    cfg.device = pty.slave_path();
    cfg.handshake_timeout = 3000ms;
    SerialTransport transport(cfg);
    ASSERT_TRUE(pty.wait_for_queries(1));
    std::string flood;
    for (int i = 0; i < 200; ++i) {
      flood += "I (" + std::to_string(i) + ") cpu_start: noise\r\n";
    }
    ASSERT_TRUE(pty.write_all(flood, 2000ms));
    ASSERT_TRUE(wait_until([&]() {return transport.status().failed;}, 1000ms));
    EXPECT_NE(transport.status_error().find("unexpected"), std::string::npos)
      << transport.status_error();
    transport.close();
  }
  {
    PtyPair pty;
    SerialTransportConfig cfg;
    cfg.device = pty.slave_path();
    cfg.handshake_timeout = 3000ms;
    SerialTransport transport(cfg);
    ASSERT_TRUE(pty.wait_for_queries(1));
    ASSERT_TRUE(pty.write_all(std::string(200, 'x')));
    ASSERT_TRUE(wait_until([&]() {return transport.status().failed;}, 200ms));
    EXPECT_NE(transport.status_error().find("oversized"), std::string::npos)
      << transport.status_error();
    transport.close();
  }
  {
    // Bad-CRC telemetry counts as noise too.
    PtyPair pty;
    SerialTransportConfig cfg;
    cfg.device = pty.slave_path();
    cfg.handshake_timeout = 3000ms;
    SerialTransport transport(cfg);
    ASSERT_TRUE(pty.wait_for_queries(1));
    std::string flood;
    for (int i = 0; i < 200; ++i) {
      flood += "W1," + std::to_string(i) + ",1000,V,32,2048,0,0000\n";
    }
    ASSERT_TRUE(pty.write_all(flood, 2000ms));
    ASSERT_TRUE(wait_until([&]() {return transport.status().failed;}, 1000ms));
    transport.close();
  }
}

TEST(SerialTransportHandshakeTest, TheOldDriveBannerFailsAtOnceWithAReflashMessage)
{
  PtyPair pty;
  SerialTransportConfig cfg;
  cfg.device = pty.slave_path();
  cfg.handshake_timeout = 3000ms;
  SerialTransport transport(cfg);
  ASSERT_TRUE(pty.wait_for_queries(1));
  ASSERT_TRUE(pty.write_all("READY,UAMC,1,LEGACY_PWM\n"));
  ASSERT_TRUE(wait_until([&]() {return transport.status().failed;}, 200ms));
  EXPECT_FALSE(transport.is_ready());
  EXPECT_NE(transport.status_error().find("reflash the DRIVE build"), std::string::npos)
    << transport.status_error();
  transport.close();
}

TEST(SerialTransportHandshakeTest, TheNoiseLimitIsExactlyTheConfiguredCount)
{
  const auto run = [](uint32_t lines) {
      PtyPair pty;
      SerialTransportConfig cfg;
      cfg.device = pty.slave_path();
      cfg.handshake_timeout = 3000ms;
      cfg.write_timeout = 100ms;
      cfg.max_handshake_noise_lines = 5;
      SerialTransport transport(cfg);
      EXPECT_TRUE(pty.wait_for_queries(1));
      std::string text;
      for (uint32_t i = 0; i < lines; ++i) {
        text += "noise " + std::to_string(i) + "\r\n";
      }
      EXPECT_TRUE(pty.write_all(text + "READY,UAMC,2,DRIVE\n"));
      const bool done = wait_until(
        [&]() {return transport.is_ready() || transport.status().failed;}, 2000ms);
      const bool ready = transport.is_ready();
      EXPECT_TRUE(done);
      transport.close();
      return ready;
    };
  EXPECT_TRUE(run(5));
  EXPECT_FALSE(run(6));
}

TEST(SerialTransportHandshakeTest, NoQueryIsSentOnceTheBannerArrived)
{
  PtyPair pty;
  SerialTransportConfig cfg;
  cfg.device = pty.slave_path();
  cfg.handshake_timeout = 3000ms;
  cfg.write_timeout = 100ms;
  SerialTransport transport(cfg);

  ASSERT_TRUE(pty.wait_for_queries(1));
  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
  std::string line;
  ASSERT_TRUE(pty.read_line(line, 1500ms));
  EXPECT_EQ(line, "S,0.000,0.000\n");
  ASSERT_TRUE(wait_until([&]() {return transport.is_ready();}));
  const int before = pty.queries();

  // Several query periods of an active session, with commands, telemetry and a neutral request.
  ASSERT_TRUE(transport.submit(0.1, 0.1, SteadyClock::now() + 500ms));
  ASSERT_TRUE(pty.read_line(line, 1000ms));
  EXPECT_EQ(line, "S,0.100,0.100\n");
  for (int i = 0; i < 12; ++i) {
    ASSERT_TRUE(pty.write_all(make_crc_frame("W1," + std::to_string(i) + ",1000,V,32,2048,0")));
    std::this_thread::sleep_for(100ms);
  }
  transport.invalidate();
  ASSERT_TRUE(pty.read_line(line, 1000ms));
  EXPECT_EQ(line, "S,0.000,0.000\n");
  EXPECT_FALSE(pty.read_line(line, 600ms)) << "unexpected line " << line;
  EXPECT_EQ(pty.queries(), before);
  EXPECT_TRUE(transport.is_ready());
  transport.close();
}

TEST(SerialTransportPtyTest, HandshakeTimeoutFailsClosed)
{
  PtyPair pty{true};
  SerialTransportConfig cfg;
  cfg.device = pty.slave_path();
  cfg.handshake_timeout = 150ms;
  SerialTransport transport(cfg);

  ASSERT_TRUE(wait_until([&]() {return transport.status().failed;}, 1500ms));
  EXPECT_FALSE(transport.is_ready());
  EXPECT_NE(transport.status_error().find("timeout"), std::string::npos);
  EXPECT_FALSE(transport.submit(0.0, 0.0, SteadyClock::now() + 100ms));
  transport.close();
}

TEST(SerialTransportPtyTest, FramingExpiredDropInvalidateAndCleanCloseNeutral)
{
  PtyPair pty{true};
  SerialTransportConfig cfg;
  cfg.device = pty.slave_path();
  cfg.handshake_timeout = 1500ms;
  cfg.write_timeout = 100ms;
  cfg.neutral_steering = 0.025;
  cfg.neutral_throttle = -0.010;
  SerialTransport transport(cfg);

  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
  std::string line;
  ASSERT_TRUE(pty.read_line(line, 1500ms));
  EXPECT_EQ(line, "S,0.025,-0.010\n");
  ASSERT_TRUE(wait_until([&]() {return transport.is_ready();}));

  // Expired command must be dropped without writing.
  ASSERT_TRUE(transport.submit(0.750, 0.500, SteadyClock::now() - 20ms));
  EXPECT_FALSE(pty.read_line(line, 100ms));

  // Valid active command is written with exact formatting.
  ASSERT_TRUE(transport.submit(-0.250, 0.300, SteadyClock::now() + 500ms));
  ASSERT_TRUE(pty.read_line(line, 1000ms));
  EXPECT_EQ(line, "S,-0.250,0.300\n");

  // Invalidate sends calibrated neutral and confirms neutral.
  transport.invalidate();
  ASSERT_TRUE(pty.read_line(line, 1000ms));
  EXPECT_EQ(line, "S,0.025,-0.010\n");
  ASSERT_TRUE(wait_until([&]() {return transport.neutral_written();}));

  // Drive again, then clean close() must transmit calibrated neutral.
  ASSERT_TRUE(transport.submit(0.100, 0.200, SteadyClock::now() + 500ms));
  ASSERT_TRUE(pty.read_line(line, 1000ms));
  EXPECT_EQ(line, "S,0.100,0.200\n");

  transport.close();
  ASSERT_TRUE(pty.read_line(line, 1000ms));
  EXPECT_EQ(line, "S,0.025,-0.010\n");
  EXPECT_TRUE(transport.status().closed);
  EXPECT_FALSE(transport.is_ready());
}

TEST(SerialTransportPtyTest, RemainingSourceBudgetExpiresDuringBackpressure)
{
  PtyPair pty{true};
  WriteGate gate;
  const auto start = SteadyClock::now();
  std::atomic<int> elapsed_ms{0};
  const auto clock = [&]() {return start + std::chrono::milliseconds(elapsed_ms.load());};
  SerialTransportConfig cfg;
  cfg.device = pty.slave_path();
  cfg.write_timeout = 1s;
  cfg.neutral_steering = 0.025;
  cfg.neutral_throttle = -0.010;
  SerialTransport transport(cfg, gated_port(gate), clock);
  ReleaseWriteGate release_gate{gate};
  PhysicalAdapterCore core(default_adapter_config(),
    load_calibration_from_string(kValidCalibrationYaml), transport);
  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
  std::string line;
  ASSERT_TRUE(pty.read_line(line));
  ASSERT_TRUE(wait_until([&]() {return transport.is_ready();}));
  constexpr int64_t ros = 10'000'000'000LL;
  core.on_authorized_drive(make_drive(1, ros, 0.0, 0.0), ros, clock());
  ASSERT_TRUE(wait_until([&]() {return transport.neutral_written();}));
  ASSERT_TRUE(pty.read_line(line));

  gate.allow(0);
  core.on_authorized_drive(make_drive(2, ros - 149'000'000LL, 0.20, 0.0), ros, clock());
  ASSERT_TRUE(gate.wait_for_backpressure(1));
  elapsed_ms.store(1);
  gate.allow(std::string::npos);
  // A distinct later packet proves the worker progressed without sending the stale one.
  ASSERT_TRUE(transport.submit(0.45, 0.10, clock() + 200ms));
  ASSERT_TRUE(pty.read_line(line));
  EXPECT_EQ(line, "S,0.450,0.100\n");
  EXPECT_EQ(gate.accepted_bytes(), "S,0.025,-0.010\nS,0.025,-0.010\nS,0.450,0.100\n");
}

TEST(SerialTransportPtyTest, ExpiryOrInvalidationAfterShortWriteCannotCompleteStaleMotion)
{
  for (bool invalidate : {false, true}) {
    SCOPED_TRACE(invalidate ? "invalidation" : "expiry");
    PtyPair pty{true};
    WriteGate gate;
    const auto start = SteadyClock::now();
    std::atomic<int> elapsed_ms{0};
    const auto clock = [&]() {return start + std::chrono::milliseconds(elapsed_ms.load());};
    SerialTransportConfig cfg;
    cfg.device = pty.slave_path();
    cfg.write_timeout = 5s;
    SerialTransport transport(cfg, gated_port(gate), clock);
    ReleaseWriteGate release_gate{gate};
    ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
    std::string line;
    ASSERT_TRUE(pty.read_line(line));
    ASSERT_TRUE(wait_until([&]() {return transport.is_ready();}));

    // Leave only the newline unwritten: a bare newline would commit stale motion.
    const std::string frame = "S,0.750,0.500\n";
    gate.allow(frame.size() - 1);
    ASSERT_TRUE(transport.submit(0.75, 0.50, clock() + (invalidate ? 5s : 200ms)));
    ASSERT_TRUE(gate.wait_for_backpressure(1));
    if (invalidate) {
      transport.invalidate();  // Must wake the blocked writer without writable readiness.
    } else {
      elapsed_ms.store(200);
      gate.allow(std::string::npos);
    }
    ASSERT_TRUE(wait_until([&]() {return transport.status().failed;}, 1s));
    EXPECT_NE(transport.status_error().find("partial serial frame"), std::string::npos);
    EXPECT_EQ(gate.accepted_bytes(), line + frame.substr(0, frame.size() - 1));
    EXPECT_FALSE(transport.submit(0.55, 0.30, clock() + 200ms));
  }
}

TEST(SerialTransportPtyTest, NeutralCannotBeReplacedAndQualifiesOnlyOnFullHostWrite)
{
  PtyPair pty{true};
  WriteGate gate;
  const auto now = SteadyClock::now();
  const auto deadline = now + 5s;
  SerialTransportConfig cfg;
  cfg.device = pty.slave_path();
  cfg.write_timeout = 5s;
  SerialTransport transport(cfg, gated_port(gate), [now]() {return now;});
  ReleaseWriteGate release_gate{gate};
  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
  std::string line;
  ASSERT_TRUE(pty.read_line(line));
  ASSERT_TRUE(wait_until([&]() {return transport.neutral_written();}));

  gate.allow(0);
  ASSERT_TRUE(transport.submit(0.75, 0.50, deadline));
  ASSERT_TRUE(gate.wait_for_backpressure(1));
  transport.invalidate();
  ASSERT_TRUE(transport.submit_neutral(deadline));
  EXPECT_FALSE(transport.submit(0.25, 0.60, deadline));
  ASSERT_TRUE(gate.wait_for_backpressure(2));
  gate.allow(line.size() - 1);
  ASSERT_TRUE(gate.wait_for_backpressure(3));
  ASSERT_EQ(gate.accepted_bytes().size(), 2 * line.size() - 1);
  EXPECT_FALSE(transport.neutral_written());
  EXPECT_FALSE(transport.submit(0.25, 0.60, deadline));
  gate.allow(std::string::npos);
  ASSERT_TRUE(pty.read_line(line));
  EXPECT_EQ(line, "S,0.000,0.000\n");
  ASSERT_TRUE(wait_until([&]() {return transport.neutral_written();}));
  ASSERT_TRUE(transport.submit(0.25, 0.60, deadline));
  ASSERT_TRUE(pty.read_line(line));
  EXPECT_EQ(line, "S,0.250,0.600\n");
}

TEST(SerialTransportPtyTest, RepeatedReadyAmongTelemetryDiscardsPendingMotion)
{
  PtyPair pty{true};
  WriteGate gate;
  const auto now = SteadyClock::now();
  SerialTransportConfig cfg;
  cfg.device = pty.slave_path();
  cfg.write_timeout = 1s;
  SerialTransport transport(cfg, gated_port(gate), [now]() {return now;});
  ReleaseWriteGate release_gate{gate};
  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
  std::string line;
  ASSERT_TRUE(pty.read_line(line));
  ASSERT_TRUE(wait_until([&]() {return transport.is_ready();}));
  gate.allow(0);
  ASSERT_TRUE(transport.submit(0.75, 0.50, now + 1s));
  ASSERT_TRUE(gate.wait_for_backpressure(1));
  ASSERT_TRUE(transport.submit(0.85, 0.60, now + 1s));

  std::string rx;
  for (int i = 0; i < 12; ++i) {
    rx += make_crc_frame("I1,1,100000,1,0,0,981,0,0,0");
  }
  rx += "READY,UAMC,2,DRIVE\n";
  rx += make_crc_frame("W1,2,110000,V,32,100,5");
  ASSERT_TRUE(pty.write_all(rx));
  gate.allow(std::string::npos);
  ASSERT_TRUE(wait_until([&]() {return transport.status().failed;}));
  EXPECT_FALSE(transport.is_ready());
  EXPECT_NE(transport.status_error().find("repeated READY"), std::string::npos);
  EXPECT_EQ(gate.accepted_bytes(), line);
  EXPECT_FALSE(transport.submit(0.20, 0.30, now + 1s));
}

TEST(SerialTransportPtyTest, SplitRebootBannerNewlineWithheldInhibitsMotion)
{
  PtyPair pty{true};
  WriteGate gate;
  const auto now = SteadyClock::now();
  SerialTransportConfig cfg;
  cfg.device = pty.slave_path();
  cfg.write_timeout = 1s;
  SerialTransport transport(cfg, gated_port(gate), [now]() {return now;});
  ReleaseWriteGate release_gate{gate};

  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
  std::string line;
  ASSERT_TRUE(pty.read_line(line));
  ASSERT_TRUE(wait_until([&]() {return transport.is_ready();}));

  // Deliver a reboot banner minus its newline, then queue pending motion.
  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRI"));
  gate.allow(0);
  ASSERT_TRUE(transport.submit(0.75, 0.50, now + 2s));
  // The partial control record must inhibit TX: with the gate open, no
  // motion bytes are accepted for a bounded window.
  std::this_thread::sleep_for(150ms);
  EXPECT_EQ(gate.accepted_bytes(), line);

  // Completing the banner fails the link before any pending motion is sent.
  ASSERT_TRUE(pty.write_all("VE\n"));
  ASSERT_TRUE(wait_until([&]() {return transport.status().failed;}, 1500ms));
  EXPECT_FALSE(transport.is_ready());
  EXPECT_NE(transport.status_error().find("repeated READY"), std::string::npos);
  EXPECT_EQ(gate.accepted_bytes(), line);
  EXPECT_FALSE(transport.submit(0.20, 0.30, now + 1s));
  transport.close();
}

TEST(SerialTransportPtyTest, EofDisconnectFailsClosedWithoutReconnect)
{
  PtyPair pty{true};
  SerialTransportConfig cfg;
  cfg.device = pty.slave_path();
  cfg.handshake_timeout = 1500ms;
  cfg.write_timeout = 100ms;
  SerialTransport transport(cfg);

  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
  std::string line;
  ASSERT_TRUE(pty.read_line(line, 1500ms));
  ASSERT_TRUE(wait_until([&]() {return transport.is_ready();}));

  // Close peer side -> EOF disconnect.
  pty.close_master();

  ASSERT_TRUE(wait_until([&]() {return transport.status().failed;}, 1500ms));
  EXPECT_FALSE(transport.is_ready());
  EXPECT_FALSE(transport.submit(0.0, 0.0, SteadyClock::now() + 100ms));

  // Stays failed (no auto-reconnect).
  std::this_thread::sleep_for(50ms);
  EXPECT_FALSE(transport.is_ready());
  EXPECT_TRUE(transport.status().failed);
  transport.close();
}

TEST(SerialTransportPtyTest, CoreAndTransportEndToEndExpirySendsNeutral)
{
  PtyPair pty{true};
  const auto cal = load_calibration_from_string(kValidCalibrationYaml);
  const auto neutral = cal.neutral_command();

  SerialTransportConfig tcfg;
  tcfg.device = pty.slave_path();
  tcfg.handshake_timeout = 1500ms;
  tcfg.write_timeout = 100ms;
  tcfg.neutral_steering = neutral.steering;
  tcfg.neutral_throttle = neutral.throttle;

  SerialTransport transport(tcfg);
  PhysicalAdapterCore core(default_adapter_config(), cal, transport);

  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
  std::string line;
  ASSERT_TRUE(pty.read_line(line, 1500ms));
  EXPECT_EQ(line, "S,0.025,-0.010\n");
  ASSERT_TRUE(wait_until([&]() {return transport.is_ready();}));

  auto wall = SteadyClock::now();
  int64_t ros = 10'000'000'000LL;
  EXPECT_TRUE(core.tick(ros, wall).ready);

  // Requalify with neutral, then send a forward driving command.
  core.on_authorized_drive(make_drive(1, ros, 0.0, 0.0), ros, wall);
  ASSERT_TRUE(pty.read_line(line, 1000ms));
  EXPECT_EQ(line, "S,0.025,-0.010\n");

  ASSERT_TRUE(wait_until([&]() {return transport.neutral_written();}));
  ros += 20'000'000LL;
  wall += 20ms;
  core.on_authorized_drive(make_drive(2, ros, 0.20, -0.35), ros, wall);
  ASSERT_TRUE(pty.read_line(line, 1000ms));
  EXPECT_EQ(line, "S,-0.550,0.300\n");

  // Advance past local command_timeout -> core invalidates and transport writes neutral.
  ros += 200'000'000LL;
  wall += 200ms;
  core.tick(ros, wall);
  ASSERT_TRUE(pty.read_line(line, 1000ms));
  EXPECT_EQ(line, "S,0.025,-0.010\n");
  EXPECT_TRUE(core.needs_neutral_requalification());

  transport.close();
}

// Records what the transport forwards to the telemetry sink.
class RecordingLineSink : public LineSink
{
public:
  void on_link_up(SteadyClock::time_point) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    events_.push_back("UP");
  }
  void on_line(std::string_view line, SteadyClock::time_point receipt) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (line.find('\n') != std::string_view::npos) {
      ++lines_with_newline_;
    }
    events_.push_back(std::string(line));
    receipts_.push_back(receipt);
  }
  void on_link_down(const std::string & reason) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    events_.push_back("DOWN");
    down_reason_ = reason;
  }
  std::string down_reason() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return down_reason_;
  }
  std::vector<std::string> events() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return events_;
  }
  size_t count(const std::string & event) const
  {
    const auto all = events();
    return static_cast<size_t>(std::count(all.begin(), all.end(), event));
  }
  bool has(const std::string & event) const {return count(event) > 0;}
  /// Lines that reached the sink with a '\n' in them: the contract says none do.
  size_t lines_with_newline() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return lines_with_newline_;
  }
  std::vector<SteadyClock::time_point> receipts() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return receipts_;
  }

private:
  mutable std::mutex mutex_;
  std::vector<std::string> events_;
  std::vector<SteadyClock::time_point> receipts_;
  size_t lines_with_newline_{0};
  std::string down_reason_;
};

// A transport frame without its newline, as the sink sees it.
std::string bare(const std::string & framed)
{
  return framed.substr(0, framed.size() - 1);
}

SerialTransportConfig sink_config(const PtyPair & pty)
{
  SerialTransportConfig cfg;
  cfg.device = pty.slave_path();
  cfg.baud = 115200;
  cfg.handshake_timeout = 1500ms;
  cfg.write_timeout = 100ms;
  return cfg;
}

TEST(TransportLineSinkTest, ForwardsHandshakeAndActiveLinesInOrderBetweenLinkUpAndDown)
{
  PtyPair pty{true};
  RecordingLineSink sink;
  const auto w1 = make_crc_frame("W1,0,1000,B,32,2048,0");
  const auto i1 = make_crc_frame("I1,0,1000,1,0,0,981,0,0,0");
  const auto w2 = make_crc_frame("W1,1,11000,V,32,2048,0");
  {
    SerialTransport transport(sink_config(pty), nullptr, nullptr, &sink);
    ASSERT_TRUE(pty.write_all(w1 + i1));
    ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
    std::string neutral;
    ASSERT_TRUE(pty.read_line(neutral, 1500ms));
    ASSERT_TRUE(wait_until([&]() {return transport.is_ready();}));
    ASSERT_TRUE(pty.write_all(w2));
    ASSERT_TRUE(wait_until([&]() {return sink.has(bare(w2));}));
    transport.close();
  }
  const std::vector<std::string> expected = {
    "UP", bare(w1), bare(i1), "READY,UAMC,2,DRIVE", bare(w2), "DOWN"};
  EXPECT_EQ(sink.events(), expected);
  // Receipt times never go backwards.
  const auto receipts = sink.receipts();
  EXPECT_TRUE(std::is_sorted(receipts.begin(), receipts.end()));
}

TEST(TransportLineSinkTest, TelemetryBehindTheBannerIsForwardedWhileTheNeutralIsWritten)
{
  PtyPair pty{true};
  RecordingLineSink sink;
  SerialTransport transport(sink_config(pty), nullptr, nullptr, &sink);
  const auto w = make_crc_frame("W1,1,11000,V,32,2048,0");
  // One chunk: the banner and a frame right behind it, before the neutral write starts.
  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n" + w));
  std::string neutral;
  ASSERT_TRUE(pty.read_line(neutral, 1500ms));
  ASSERT_TRUE(wait_until([&]() {return sink.has(bare(w));}));
  ASSERT_TRUE(wait_until([&]() {return transport.is_ready();}));
  transport.close();
}

TEST(TransportLineSinkTest, TelemetryKeepsFlowingWhileDriveFramesAreWritten)
{
  PtyPair pty{true};
  RecordingLineSink sink;
  SerialTransport transport(sink_config(pty), nullptr, nullptr, &sink);
  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
  std::string line;
  ASSERT_TRUE(pty.read_line(line, 1500ms));
  ASSERT_TRUE(wait_until([&]() {return transport.is_ready();}));
  ASSERT_TRUE(wait_until([&]() {return transport.neutral_written();}));

  size_t sent = 0;
  for (int i = 0; i < 20; ++i) {
    // 100 Hz wheel and 50 Hz IMU in the real stream; a drive frame every iteration.
    const auto frame = make_crc_frame("W1," + std::to_string(i) + ",1000,V,32,2048,0");
    ASSERT_TRUE(pty.write_all(frame));
    ++sent;
    ASSERT_TRUE(transport.submit(0.1, 0.2 + 0.01 * i, SteadyClock::now() + 500ms));
    ASSERT_TRUE(pty.read_line(line, 1000ms));
    // The drive frame arrives intact: telemetry never splices into it.
    char expected[32];
    std::snprintf(expected, sizeof(expected), "S,0.100,%.3f\n", 0.2 + 0.01 * i);
    EXPECT_EQ(line, expected);
    ASSERT_TRUE(wait_until([&]() {return transport.write_epoch() >= static_cast<uint64_t>(i + 2);}));
  }
  ASSERT_TRUE(wait_until([&]() {return sink.events().size() >= sent + 2;}));
  EXPECT_EQ(sink.events().size(), sent + 2);  // UP, banner, 20 frames
  transport.close();
}

TEST(TransportLineSinkTest, ALongTelemetryBurstIsForwardedWithoutLoss)
{
  PtyPair pty{true};
  RecordingLineSink sink;
  SerialTransport transport(sink_config(pty), nullptr, nullptr, &sink);
  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
  std::string line;
  ASSERT_TRUE(pty.read_line(line, 1500ms));
  ASSERT_TRUE(wait_until([&]() {return transport.is_ready();}));
  // Two seconds of the real stream (100 Hz wheel, 50 Hz IMU), as fast as the pty takes it.
  constexpr int kWheel = 200;
  for (int i = 0; i < kWheel; ++i) {
    ASSERT_TRUE(
      pty.write_all(make_crc_frame("W1," + std::to_string(i) + ",1000,V,32,2048,0")));
    if (i % 2 == 0) {
      ASSERT_TRUE(
        pty.write_all(make_crc_frame("I1," + std::to_string(i / 2) + ",1000,1,0,0,981,0,0,0")));
    }
  }
  const size_t expected = 2 + kWheel + kWheel / 2;  // UP, banner, frames
  ASSERT_TRUE(wait_until([&]() {return sink.events().size() >= expected;}, 3000ms));
  EXPECT_EQ(sink.events().size(), expected);
  EXPECT_FALSE(transport.status().failed);
  transport.close();
}

TEST(TransportLineSinkTest, BadCrcAndUnknownActiveLinesAreForwardedForCounting)
{
  PtyPair pty{true};
  RecordingLineSink sink;
  SerialTransport transport(sink_config(pty), nullptr, nullptr, &sink);
  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
  std::string line;
  ASSERT_TRUE(pty.read_line(line, 1500ms));
  ASSERT_TRUE(wait_until([&]() {return transport.is_ready();}));
  ASSERT_TRUE(pty.write_all("W1,1,1000,V,32,2048,0,0000\nnoise\n"));
  ASSERT_TRUE(wait_until([&]() {return sink.has("noise");}));
  EXPECT_TRUE(sink.has("W1,1,1000,V,32,2048,0,0000"));
  EXPECT_FALSE(transport.status().failed);  // the transport's own rules are unchanged
  transport.close();
}

TEST(TransportLineSinkTest, SensorsBannerIsForwardedThenTheLinkFailsAndGoesDown)
{
  PtyPair pty{true};
  RecordingLineSink sink;
  SerialTransport transport(sink_config(pty), nullptr, nullptr, &sink);
  ASSERT_TRUE(pty.write_all("READY,UAMC,1,SENSORS\n"));
  ASSERT_TRUE(wait_until([&]() {return transport.status().failed;}));
  ASSERT_TRUE(wait_until([&]() {return sink.has("DOWN");}));
  const std::vector<std::string> expected = {"UP", "READY,UAMC,1,SENSORS", "DOWN"};
  EXPECT_EQ(sink.events(), expected);
  EXPECT_NE(transport.status_error().find("SENSORS"), std::string::npos);
  transport.close();
}

TEST(TransportLineSinkTest, LinkDownCarriesTheReasonSoTheSinkNeverAsksTheTransport)
{
  {
    PtyPair pty{true};
    RecordingLineSink sink;
    SerialTransport transport(sink_config(pty), nullptr, nullptr, &sink);
    ASSERT_TRUE(pty.write_all("READY,UAMC,1,SENSORS\n"));
    ASSERT_TRUE(wait_until([&]() {return sink.has("DOWN");}));
    EXPECT_EQ(sink.down_reason(), transport.status_error());
    EXPECT_NE(sink.down_reason().find("SENSORS"), std::string::npos) << sink.down_reason();
    transport.close();
  }
  {
    PtyPair pty{true};
    RecordingLineSink sink;
    SerialTransport transport(sink_config(pty), nullptr, nullptr, &sink);
    ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
    ASSERT_TRUE(wait_until([&]() {return transport.is_ready();}));
    transport.close();
    EXPECT_EQ(sink.down_reason(), "Serial link closed");
  }
}

TEST(TransportLineSinkTest, MidStreamBannerIsForwardedThenTheLinkFailsClosed)
{
  PtyPair pty{true};
  RecordingLineSink sink;
  SerialTransport transport(sink_config(pty), nullptr, nullptr, &sink);
  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
  std::string line;
  ASSERT_TRUE(pty.read_line(line, 1500ms));
  ASSERT_TRUE(wait_until([&]() {return transport.is_ready();}));
  const auto w = make_crc_frame("W1,1,11000,V,32,2048,0");
  ASSERT_TRUE(pty.write_all(w + "READY,UAMC,2,DRIVE\n"));
  ASSERT_TRUE(wait_until([&]() {return transport.status().failed;}));
  ASSERT_TRUE(wait_until([&]() {return sink.has("DOWN");}));
  EXPECT_NE(transport.status_error().find("repeated READY"), std::string::npos);
  EXPECT_EQ(sink.count("READY,UAMC,2,DRIVE"), 2u);
  EXPECT_EQ(sink.count(bare(w)), 1u);
  EXPECT_EQ(sink.events().back(), "DOWN");
  transport.close();
}

TEST(TransportLineSinkTest, NoPathForwardsALineWithItsNewline)
{
  // Handshake path, idle read path and the path that completes a firmware control record while a
  // drive frame waits to be written: each hands the sink the line without its '\n'.
  PtyPair pty{true};
  RecordingLineSink sink;
  SerialTransport transport(sink_config(pty), nullptr, nullptr, &sink);
  const auto w = make_crc_frame("W1,1,11000,V,32,2048,0");
  ASSERT_TRUE(pty.write_all("noise before the banner\n" "READY,UAMC,2,DRIVE\n"));
  std::string line;
  ASSERT_TRUE(pty.read_line(line, 1500ms));
  ASSERT_TRUE(wait_until([&]() {return transport.neutral_written();}));
  ASSERT_TRUE(pty.write_all(w));
  ASSERT_TRUE(wait_until([&]() {return sink.has(bare(w));}));
  // Half a banner is read while idle; the next drive frame then waits for the record to end.
  ASSERT_TRUE(pty.write_all("READY,UAMC,2"));
  std::this_thread::sleep_for(60ms);
  ASSERT_TRUE(transport.submit(0.0, 0.1, SteadyClock::now() + 500ms));
  std::this_thread::sleep_for(30ms);   // the write is now waiting inside the record (100 ms budget)
  ASSERT_TRUE(pty.write_all(",DRIVE\n"));
  ASSERT_TRUE(wait_until([&]() {return sink.has("DOWN");}));
  EXPECT_NE(transport.status_error().find("repeated READY"), std::string::npos);
  EXPECT_TRUE(sink.has("READY,UAMC,2,DRIVE"));
  EXPECT_TRUE(sink.has("noise before the banner"));
  EXPECT_EQ(sink.lines_with_newline(), 0U);
  transport.close();
}

TEST(TransportLineSinkTest, HandshakeTimeoutAndMissingDeviceReportLinkDownCorrectly)
{
  {
    PtyPair pty{true};
    RecordingLineSink sink;
    auto cfg = sink_config(pty);
    cfg.handshake_timeout = 150ms;
    SerialTransport transport(cfg, nullptr, nullptr, &sink);
    ASSERT_TRUE(wait_until([&]() {return transport.status().failed;}));
    ASSERT_TRUE(wait_until([&]() {return sink.has("DOWN");}));
    const std::vector<std::string> expected = {"UP", "DOWN"};
    EXPECT_EQ(sink.events(), expected);
    transport.close();
  }
  {
    RecordingLineSink sink;
    SerialTransportConfig cfg;
    cfg.device = "/dev/uamc-no-such-device";
    SerialTransport transport(cfg, nullptr, nullptr, &sink);
    ASSERT_TRUE(wait_until([&]() {return transport.status().failed;}));
    transport.close();
    EXPECT_TRUE(sink.events().empty());  // never opened: never up, never down
  }
}

// ---------------------------------------------------------------- the advisory port lock
// TIOCEXCL does not stop root. An advisory flock on the device, held while the port is open,
// makes vehicle_link, physical_adapter and actuator_sweep exclude each other whoever runs them.

// Another program that holds only the lock (no TIOCEXCL), as root would be able to.
class LockHolder
{
public:
  explicit LockHolder(const std::string & path)
  {
    fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ >= 0 && ::flock(fd_, LOCK_EX | LOCK_NB) != 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }
  ~LockHolder() {release();}
  bool holds() const {return fd_ >= 0;}
  void release()
  {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

private:
  int fd_{-1};
};

TEST(PortLockTest, AProgramHoldingTheLockKeepsTheTransportOffTheDevice)
{
  PtyPair pty{true};
  LockHolder other(pty.slave_path());
  ASSERT_TRUE(other.holds());
  SerialTransport transport(sink_config(pty), nullptr, nullptr, nullptr);
  ASSERT_TRUE(wait_until([&]() {return transport.status().failed;}));
  const auto status = transport.status();
  EXPECT_NE(status.error.find("locked"), std::string::npos) << status.error;
  EXPECT_FALSE(status.ready);
  EXPECT_EQ(pty.queries(), 0) << "nothing may be written to a port another program holds";
  transport.close();
}

TEST(PortLockTest, TheLockIsHeldForTheLifeOfTheLinkAndReleasedAtClose)
{
  PtyPair pty{true};
  // An open descriptor from before the link (TIOCEXCL only stops new opens, and a pty keeps the
  // flag after its last close), used to ask whether the lock is held.
  const int probe = ::open(pty.slave_path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  ASSERT_GE(probe, 0);
  SerialTransport first(sink_config(pty), nullptr, nullptr, nullptr);
  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
  std::string line;
  ASSERT_TRUE(pty.read_line(line, 1500ms));
  ASSERT_TRUE(wait_until([&]() {return first.is_ready();}));

  // Whoever else asks, as root or not, is refused while the link lives.
  EXPECT_NE(::flock(probe, LOCK_EX | LOCK_NB), 0);
  EXPECT_EQ(errno, EWOULDBLOCK);
  std::string error;
  EXPECT_EQ(PosixSerialPort::open(pty.slave_path(), 115200, error), nullptr);
  EXPECT_FALSE(error.empty());

  first.close();
  EXPECT_EQ(::flock(probe, LOCK_EX | LOCK_NB), 0) << "the lock must go with the port";
  ::close(probe);
}

TEST(PortLockTest, TwoTransportsOnOneDeviceExcludeEachOther)
{
  PtyPair pty{true};
  SerialTransport first(sink_config(pty), nullptr, nullptr, nullptr);
  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
  ASSERT_TRUE(wait_until([&]() {return first.is_ready();}));
  SerialTransport second(sink_config(pty), nullptr, nullptr, nullptr);
  ASSERT_TRUE(wait_until([&]() {return second.status().failed;}));
  EXPECT_FALSE(second.status().ready);
  EXPECT_TRUE(first.is_ready()) << "the second open must not disturb the first link";
  second.close();
  first.close();
}

}  // namespace
}  // namespace uamc::physical_adapter
