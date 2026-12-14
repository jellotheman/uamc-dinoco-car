// End-to-end tests of vehicle_link: a real PTY stands in for the ESP32 running the drive
// firmware, the real node runs in process, and the test plays authority (drive commands) and
// subscriber (sensor topics, /feedback/motion, backend status, diagnostics).
#include <gtest/gtest.h>

#include <stdlib.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "uamc_interfaces/msg/authorized_drive_v2.hpp"
#include "uamc_interfaces/msg/backend_status.hpp"
#include "uamc_interfaces/msg/motion_feedback.hpp"
#include "uamc_interfaces/msg/wheel_encoder.hpp"

#include "esp32_protocol.hpp"
#include "fake_car.hpp"
#include "physical_adapter_messages.hpp"
#include "pty_pair.hpp"
#include "vehicle_link_node.hpp"

using namespace std::chrono_literals;
using diagnostic_msgs::msg::DiagnosticStatus;
using uamc::test::FakeCar;
using uamc::test::PtyPair;
using uamc::vehicle_link::VehicleLinkNode;
using Feedback = uamc_interfaces::msg::MotionFeedback;
using Backend = uamc_interfaces::msg::BackendStatus;
using Drive = uamc_interfaces::msg::AuthorizedDriveV2;

namespace
{

const char * kCalibration = R"YAML(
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

const std::string kNeutral = "S,0.025,-0.010\n";
const std::string kMotion = "S,-0.550,0.300\n";  // 0.20 m/s, -0.35 rad through kCalibration

std::string frame(const std::string & payload)
{
  char crc[8];
  std::snprintf(crc, sizeof(crc), ",%04X\n", uamc::physical_adapter::crc16_ccitt_false(payload));
  return payload + crc;
}

// The ESP32 telemetry in real time on a thread: a wheel frame every 10 ms and an IMU frame
// every 20 ms, like the firmware. Never stops writing a drive frame's way: it only writes
// to the master side, the test reads the other direction.
class Feeder
{
public:
  explicit Feeder(PtyPair & pty)
  : pty_(pty) {}
  ~Feeder() {stop();}

  void start()
  {
    if (running_) {
      return;
    }
    running_ = true;
    thread_ = std::thread([this]() {loop();});
  }

  void stop()
  {
    running_ = false;
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  // Frames in the wheel's state; `delta` counts per 10 ms in state V.
  void set_state(char state) {state_ = state;}
  void set_delta(int delta) {delta_ = delta;}
  // A silence of `ms` on the ESP32's own clock too (the wire was quiet for that long).
  void skip_clock(int64_t ms) {skip_us_ += ms * 1000;}
  int ticks() const {return ticks_;}

private:
  void loop()
  {
    auto next = std::chrono::steady_clock::now();
    while (running_) {
      const int i = ticks_;
      const int64_t us = 1'000'000 + 10'000 * static_cast<int64_t>(i) + skip_us_;
      const char state = (i == 0 && state_ == 'V') ? 'B' : state_.load();
      std::string wheel;
      if (state == 'E') {
        wheel = "W1," + std::to_string(i) + "," + std::to_string(us) + ",E,-1,-1,0";
      } else if (state == 'M') {
        wheel = "W1," + std::to_string(i) + "," + std::to_string(us) + ",M,8,2048,0";
      } else {
        const int delta = state == 'V' ? delta_.load() : 0;
        raw_ = ((raw_ + delta) % 4096 + 4096) % 4096;
        wheel = "W1," + std::to_string(i) + "," + std::to_string(us) + "," + state + ",32," +
          std::to_string(raw_) + "," + std::to_string(delta);
      }
      pty_.write_all(frame(wheel));
      if (i % 2 == 0) {
        pty_.write_all(
          frame("I1," + std::to_string(i / 2) + "," + std::to_string(us) + ",1,0,0,981,0,0,0"));
      }
      ++ticks_;
      next += 10ms;
      std::this_thread::sleep_until(next);
    }
  }

  PtyPair & pty_;
  std::atomic<bool> running_{false};
  std::atomic<char> state_{'V'};
  std::atomic<int> delta_{0};
  std::atomic<int> ticks_{0};
  std::atomic<int64_t> skip_us_{0};
  int raw_{2000};
  std::thread thread_;
};

class VehicleLinkTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    char path[] = "/tmp/uamc-vehicle-link-cal-XXXXXX";
    const int fd = ::mkstemp(path);
    ASSERT_GE(fd, 0);
    ::close(fd);
    calibration_path_ = path;
    std::ofstream(calibration_path_) << kCalibration;
  }

  void TearDown() override
  {
    feeder_.reset();
    executor_.cancel();
    if (spinner_.joinable()) {
      spinner_.join();
    }
    if (node_) {
      node_->shutdown();
    }
    node_.reset();
    ::unlink(calibration_path_.c_str());
  }

  // Every value the physical profile supplies (the bridge has no defaults), plus the adapter's.
  template<typename Device>
  std::vector<rclcpp::Parameter> params(
    const Device & pty, std::vector<rclcpp::Parameter> overrides = {})
  {
    std::vector<rclcpp::Parameter> p = {
      rclcpp::Parameter("serial_device", pty.slave_path()),
      rclcpp::Parameter("serial_baud", 115200),
      rclcpp::Parameter("wheel_forward_sign", -1),
      rclcpp::Parameter("wheel_m_per_count", 1.4551e-5),
      rclcpp::Parameter("wheel_speed_sigma_mps", 0.01),
      rclcpp::Parameter("wheel_speed_relative_sigma", 0.03),
      rclcpp::Parameter("wheel_lateral_sigma_mps", 0.05),
      rclcpp::Parameter("gyro_noise_sigma_rad_s", std::vector<double>{0.0013, 0.0015, 0.0011}),
      rclcpp::Parameter("gyro_scale", std::vector<double>{1.0, 1.0, 1.0}),
      rclcpp::Parameter("accel_noise_sigma_m_s2", std::vector<double>{0.014, 0.020, 0.023}),
      rclcpp::Parameter("stale_timeout_ms", 300),
      rclcpp::Parameter("max_line_bytes", 128),
      rclcpp::Parameter("settle_ms", 1),
      rclcpp::Parameter("gyro_bias_enabled", true),
      rclcpp::Parameter("gyro_bias_dwell_s", 1.0),
      rclcpp::Parameter("gyro_bias_window_s", 2.0),
      rclcpp::Parameter("gyro_bias_rotation_guard_rad_s", 0.02),
      rclcpp::Parameter("gyro_bias_blend", 0.2),
      rclcpp::Parameter("gyro_bias_standstill_max_delta_counts", 1),
      rclcpp::Parameter("gyro_bias_standstill_max_net_counts", 2),
      rclcpp::Parameter("gyro_bias_max_wheel_gap_s", 0.05),
      rclcpp::Parameter("motion_feedback_stale_report_period_ms", 50),
      rclcpp::Parameter("session_id", "sess-1"),
      rclcpp::Parameter("backend_session_id", "backend-1"),
      rclcpp::Parameter("max_speed", 0.30),
      rclcpp::Parameter("max_steering", 0.45),
      rclcpp::Parameter("calibration_file", calibration_path_),
      rclcpp::Parameter("handshake_timeout_ms", 3000),
      rclcpp::Parameter("write_timeout_ms", 100),
    };
    for (auto & override : overrides) {
      bool replaced = false;
      for (auto & existing : p) {
        if (existing.get_name() == override.get_name()) {
          existing = override;
          replaced = true;
        }
      }
      if (!replaced) {
        p.push_back(override);
      }
    }
    return p;
  }

  // Compatible with the best-effort sensor topics, deep enough for a burst the test sends.
  static rclcpp::QoS probe_qos() {return rclcpp::QoS(rclcpp::KeepLast(500)).best_effort();}

  template<typename Device>
  void start(const Device & pty, std::vector<rclcpp::Parameter> overrides = {})
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(params(pty, std::move(overrides)));
    node_ = std::make_shared<VehicleLinkNode>(options);
    probe_ = std::make_shared<rclcpp::Node>("vehicle_link_probe");
    feedback_sub_ = probe_->create_subscription<Feedback>(
      "/feedback/motion", rclcpp::QoS(500), [this](Feedback::ConstSharedPtr m) {
        std::lock_guard<std::mutex> l(mutex_);
        feedback_.push_back(*m);
      });
    backend_sub_ = probe_->create_subscription<Backend>(
      "/physical/backend", rclcpp::QoS(500), [this](Backend::ConstSharedPtr m) {
        std::lock_guard<std::mutex> l(mutex_);
        backend_.push_back(*m);
      });
    imu_sub_ = probe_->create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data_raw", probe_qos(), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        std::lock_guard<std::mutex> l(mutex_);
        imu_.push_back(*m);
      });
    twist_sub_ = probe_->create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
      "/wheel/twist", probe_qos(),
      [this](geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr m) {
        std::lock_guard<std::mutex> l(mutex_);
        twist_.push_back(*m);
      });
    encoder_sub_ = probe_->create_subscription<uamc_interfaces::msg::WheelEncoder>(
      "/wheel/encoder", probe_qos(),
      [this](uamc_interfaces::msg::WheelEncoder::ConstSharedPtr m) {
        std::lock_guard<std::mutex> l(mutex_);
        encoder_.push_back(*m);
      });
    diag_sub_ = probe_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", rclcpp::QoS(10),
      [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr m) {
        std::lock_guard<std::mutex> l(mutex_);
        for (const auto & status : m->status) {
          diag_[status.name] = status;
        }
        ++diag_updates_;
      });
    drive_pub_ = probe_->create_publisher<Drive>("/drive/authorized", rclcpp::QoS(1));
    executor_.add_node(node_);
    executor_.add_node(probe_);
    spinner_ = std::thread([this]() {executor_.spin();});
    std::this_thread::sleep_for(300ms);  // discovery
  }

  template<typename Pred>
  bool wait_for(Pred pred, std::chrono::milliseconds timeout = 4000ms)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      {
        std::lock_guard<std::mutex> l(mutex_);
        if (pred()) {
          return true;
        }
      }
      std::this_thread::sleep_for(5ms);
    }
    std::lock_guard<std::mutex> l(mutex_);
    return pred();
  }

  // Boot banner, then the calibrated neutral the adapter writes before it reports ready.
  void boot(PtyPair & pty)
  {
    ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
    std::string line;
    ASSERT_TRUE(pty.read_line(line, 2000ms));
    ASSERT_EQ(line, kNeutral);
    ASSERT_TRUE(wait_for([&] {return !backend_.empty() && backend_.back().ready;}));
  }

  Drive drive(uint64_t sequence, double speed, double steering)
  {
    Drive d;
    d.identity.session_id = "sess-1";
    d.identity.arm_id = "arm-1";
    d.identity.run_id = "run-1";
    d.backend_session_id = "backend-1";
    d.sequence = sequence;
    d.command.header.stamp = probe_->now();
    d.command.header.frame_id = "base_link";
    d.command.drive.speed = static_cast<float>(speed);
    d.command.drive.steering_angle = static_cast<float>(steering);
    return d;
  }

  std::string diag_value(const std::string & status_suffix, const std::string & key)
  {
    std::lock_guard<std::mutex> l(mutex_);
    for (const auto & [name, status] : diag_) {
      if (name.size() >= status_suffix.size() &&
        name.compare(name.size() - status_suffix.size(), status_suffix.size(), status_suffix) == 0)
      {
        for (const auto & kv : status.values) {
          if (kv.key == key) {
            return kv.value;
          }
        }
      }
    }
    return "<missing>";
  }

  // True once a diagnostics update (1 Hz) has `key` of the status ending in `suffix` equal to
  // `expected`.
  bool wait_diag(const std::string & suffix, const std::string & key, const std::string & expected)
  {
    const auto deadline = std::chrono::steady_clock::now() + 4000ms;
    while (std::chrono::steady_clock::now() < deadline) {
      if (diag_value(suffix, key) == expected) {
        return true;
      }
      std::this_thread::sleep_for(50ms);
    }
    return false;
  }

  std::string calibration_path_;
  std::shared_ptr<VehicleLinkNode> node_;
  std::shared_ptr<rclcpp::Node> probe_;
  std::unique_ptr<Feeder> feeder_;
  rclcpp::executors::MultiThreadedExecutor executor_{rclcpp::ExecutorOptions(), 3};
  std::thread spinner_;
  rclcpp::Subscription<Feedback>::SharedPtr feedback_sub_;
  rclcpp::Subscription<Backend>::SharedPtr backend_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr twist_sub_;
  rclcpp::Subscription<uamc_interfaces::msg::WheelEncoder>::SharedPtr encoder_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_sub_;
  rclcpp::Publisher<Drive>::SharedPtr drive_pub_;
  std::mutex mutex_;
  std::vector<Feedback> feedback_;
  std::vector<Backend> backend_;
  std::vector<sensor_msgs::msg::Imu> imu_;
  std::vector<geometry_msgs::msg::TwistWithCovarianceStamped> twist_;
  std::vector<uamc_interfaces::msg::WheelEncoder> encoder_;
  std::map<std::string, DiagnosticStatus> diag_;
  int diag_updates_{0};
};

// The message mapping that physical_adapter and vehicle_link share: one function each, so the two
// nodes cannot drift apart.
TEST(SharedAdapterMessages, EveryFieldOfTheAuthorizedDriveReachesTheAdapterInput)
{
  Drive message;
  message.identity.session_id = "sess-9";
  message.identity.arm_id = "arm-8";
  message.identity.run_id = "run-7";
  message.backend_session_id = "backend-6";
  message.sequence = 12345;
  message.command.header.frame_id = "base_link";
  message.command.header.stamp.sec = 42;
  message.command.header.stamp.nanosec = 987654321U;
  message.command.drive.speed = 0.25F;
  message.command.drive.steering_angle = -0.5F;
  const auto input = uamc::physical_adapter::to_adapter_input(message);
  EXPECT_EQ(input.session_id, "sess-9");
  EXPECT_EQ(input.arm_id, "arm-8");
  EXPECT_EQ(input.run_id, "run-7");
  EXPECT_EQ(input.backend_session_id, "backend-6");
  EXPECT_EQ(input.sequence, 12345U);
  EXPECT_EQ(input.frame_id, "base_link");
  EXPECT_EQ(input.stamp_sec, 42);
  EXPECT_EQ(input.stamp_nanosec, 987654321U);
  EXPECT_DOUBLE_EQ(input.speed_mps, 0.25);
  EXPECT_DOUBLE_EQ(input.steering_angle_rad, -0.5);
}

TEST(SharedAdapterMessages, EveryFieldOfTheAdapterStatusReachesTheBackendStatus)
{
  uamc::physical_adapter::AdapterBackendStatus adapter;
  adapter.backend_session_id = "backend-6";
  adapter.ready = true;
  adapter.reason = "needs neutral";
  const auto status = uamc::physical_adapter::to_backend_status(adapter, rclcpp::Time(7, 8));
  EXPECT_EQ(status.backend_session_id, "backend-6");
  EXPECT_TRUE(status.ready);
  EXPECT_EQ(status.reason, "needs neutral");
  EXPECT_EQ(status.header.stamp.sec, 7);
  EXPECT_EQ(status.header.stamp.nanosec, 8U);
}

TEST_F(VehicleLinkTest, TelemetryAndDriveFramesShareOnePortWithoutDisturbingEither)
{
  PtyPair pty{true};
  start(pty);
  boot(pty);
  // Moving: -100 counts per 10 ms is 0.14551 m/s forward with the profile's sign and scale.
  feeder_ = std::make_unique<Feeder>(pty);
  feeder_->set_delta(-100);
  feeder_->start();

  // The authority's side: neutral to requalify, then motion renewed well inside the 150 ms
  // command timeout, all while the telemetry stream runs.
  std::atomic<bool> commanding{true};
  std::thread commander([&]() {
      uint64_t seq = 1;
      drive_pub_->publish(drive(seq++, 0.0, 0.0));
      std::this_thread::sleep_for(80ms);
      for (int i = 0; i < 40 && commanding; ++i) {
        drive_pub_->publish(drive(seq++, 0.20, -0.35));
        std::this_thread::sleep_for(30ms);
      }
    });

  std::vector<std::string> lines;
  std::string line;
  const auto until = std::chrono::steady_clock::now() + 1500ms;
  while (std::chrono::steady_clock::now() < until) {
    if (pty.read_line(line, 100ms)) {
      lines.push_back(line);
    }
  }
  commander.join();
  // After the last command the 150 ms timeout writes neutral again.
  const auto settle_until = std::chrono::steady_clock::now() + 800ms;
  while (std::chrono::steady_clock::now() < settle_until) {
    if (pty.read_line(line, 100ms)) {
      lines.push_back(line);
    }
  }
  const bool final_neutral = !lines.empty() && lines.back() == kNeutral;

  // Every byte the ESP32 received is a whole, correct drive frame: telemetry never splices
  // into them and they never stall behind it.
  ASSERT_GE(lines.size(), 4u);
  size_t motion_frames = 0;
  for (const auto & l : lines) {
    EXPECT_TRUE(l == kNeutral || l == kMotion) << l;
    motion_frames += l == kMotion;
  }
  EXPECT_GE(motion_frames, 5u);
  EXPECT_EQ(lines.front(), kNeutral);
  EXPECT_TRUE(final_neutral);

  // The sensor topics carry what the stream said, exactly as sensor_bridge would publish it.
  ASSERT_TRUE(wait_for([&] {return imu_.size() >= 20 && twist_.size() >= 50;}));
  std::lock_guard<std::mutex> l(mutex_);
  EXPECT_EQ(imu_.front().header.frame_id, "imu_link");
  EXPECT_NEAR(imu_.front().linear_acceleration.z, 9.81, 1e-9);
  bool saw_speed = false;
  for (const auto & t : twist_) {
    saw_speed = saw_speed || std::abs(t.twist.twist.linear.x - 0.14551) < 1e-6;
  }
  EXPECT_TRUE(saw_speed);
  EXPECT_EQ(twist_.front().header.frame_id, "base_link");
  // Diagnostics are the bridge's, under this node's name, and the link is up on drive firmware.
  EXPECT_NE(diag_.find("vehicle_link: link"), diag_.end());
  EXPECT_NE(diag_.find("vehicle_link: imu topic status"), diag_.end());
  EXPECT_NE(diag_.find("vehicle_link: wheel topic status"), diag_.end());
  EXPECT_NE(diag_.find("vehicle_link: gyro bias"), diag_.end());
}

TEST_F(VehicleLinkTest, FeedbackIsValidAtStandstillWithZeroSpeedAndTheWheelStamp)
{
  PtyPair pty{true};
  start(pty);
  boot(pty);
  feeder_ = std::make_unique<Feeder>(pty);
  feeder_->set_delta(0);
  feeder_->start();

  ASSERT_TRUE(wait_for([&] {
    return std::count_if(
      feedback_.begin(), feedback_.end(), [](const Feedback & f) {return f.valid;}) >= 30;
  }));
  std::lock_guard<std::mutex> l(mutex_);
  std::set<int64_t> wheel_stamps;
  for (const auto & e : encoder_) {
    wheel_stamps.insert(rclcpp::Time(e.header.stamp).nanoseconds());
  }
  int64_t previous = 0;
  int64_t first = 0;
  size_t valid = 0;
  size_t matching = 0;
  for (const auto & f : feedback_) {
    if (!f.valid) {
      continue;
    }
    ++valid;
    EXPECT_EQ(f.speed_mps, 0.0);
    EXPECT_FALSE(std::signbit(f.speed_mps));
    EXPECT_EQ(f.header.frame_id, "base_link");
    EXPECT_EQ(f.backend_session_id, "backend-1");
    EXPECT_FALSE(f.reason.empty());
    // Acquisition time of the wheel sample, the same stamp /wheel/encoder carries.
    const int64_t stamp = rclcpp::Time(f.header.stamp).nanoseconds();
    // /wheel/encoder is best effort and may lose a sample on the way to the probe.
    matching += wheel_stamps.count(stamp);
    EXPECT_GT(stamp, previous);
    if (first == 0) {
      first = stamp;
    }
    previous = stamp;
  }
  ASSERT_GE(valid, 30u);
  EXPECT_GE(static_cast<double>(matching), 0.8 * static_cast<double>(valid));
  // One per wheel sample: the 100 Hz the stream arrives at.
  const double period_ms = static_cast<double>(previous - first) * 1e-6 / (valid - 1);
  EXPECT_NEAR(period_ms, 10.0, 3.0);
}

TEST_F(VehicleLinkTest, FeedbackSpeedIsAMagnitudeMatchingWheelTwist)
{
  PtyPair pty{true};
  start(pty);
  boot(pty);
  feeder_ = std::make_unique<Feeder>(pty);
  feeder_->set_delta(-100);
  feeder_->start();
  ASSERT_TRUE(wait_for([&] {
    return std::count_if(
      feedback_.begin(), feedback_.end(),
      [](const Feedback & f) {return f.valid && f.speed_mps > 0.1;}) >= 20;
  }));
  // And backwards: the speed stays a magnitude (the authority rejects negative speeds).
  feeder_->set_delta(100);
  ASSERT_TRUE(wait_for([&] {
    return std::count_if(
      twist_.begin(), twist_.end(),
      [](const auto & t) {return t.twist.twist.linear.x < -0.1;}) >= 20;
  }));
  ASSERT_TRUE(wait_for([&] {
    return std::count_if(
      feedback_.begin(), feedback_.end(),
      [](const Feedback & f) {return f.valid && std::abs(f.speed_mps - 0.14551) < 1e-6;}) >= 40;
  }));
  std::lock_guard<std::mutex> l(mutex_);
  for (const auto & f : feedback_) {
    if (f.valid) {
      EXPECT_GE(f.speed_mps, 0.0);
    }
  }
}

TEST_F(VehicleLinkTest, FeedbackGoesInvalidWhenTheWheelFramesStopAndRecoversWhenTheyReturn)
{
  PtyPair pty{true};
  start(pty);
  boot(pty);
  feeder_ = std::make_unique<Feeder>(pty);
  feeder_->start();
  ASSERT_TRUE(wait_for([&] {
    return !feedback_.empty() && feedback_.back().valid;
  }));
  feeder_->stop();  // the stream goes silent; stale_timeout_ms is 300 in this test

  ASSERT_TRUE(wait_for([&] {
    return !feedback_.empty() && !feedback_.back().valid;
  }, 2000ms));
  {
    std::lock_guard<std::mutex> l(mutex_);
    EXPECT_NE(feedback_.back().reason.find("stale"), std::string::npos) << feedback_.back().reason;
    EXPECT_EQ(feedback_.back().header.frame_id, "base_link");
    EXPECT_EQ(feedback_.back().backend_session_id, "backend-1");
    EXPECT_EQ(feedback_.back().speed_mps, 0.0);
    EXPECT_GT(rclcpp::Time(feedback_.back().header.stamp).nanoseconds(), 0);
  }
  // It keeps saying so while silent (a fixed cadence, not a single message).
  size_t first;
  {
    std::lock_guard<std::mutex> l(mutex_);
    first = feedback_.size();
  }
  ASSERT_TRUE(wait_for([&] {return feedback_.size() >= first + 3;}, 1000ms));

  // The stream returns (the ESP32's clock moved on while it was quiet): valid again.
  feeder_->skip_clock(1500);
  feeder_->start();
  ASSERT_TRUE(wait_for([&] {
    return !feedback_.empty() && feedback_.back().valid;
  }, 3000ms));
}

TEST_F(VehicleLinkTest, OnlyTrackingFramesAreMeasuredMotion)
{
  PtyPair pty{true};
  start(pty);
  boot(pty);
  feeder_ = std::make_unique<Feeder>(pty);
  feeder_->start();
  ASSERT_TRUE(wait_for([&] {
    return !feedback_.empty() && feedback_.back().valid;
  }));

  for (const char state : {'E', 'M'}) {
    size_t before;
    {
      std::lock_guard<std::mutex> l(mutex_);
      before = feedback_.size();
    }
    feeder_->set_state(state);
    ASSERT_TRUE(wait_for([&] {
      return feedback_.size() > before + 6 && !feedback_.back().valid;
    })) << state;
    {
      std::lock_guard<std::mutex> l(mutex_);
      EXPECT_EQ(feedback_.back().speed_mps, 0.0);
      EXPECT_NE(
        feedback_.back().reason.find(std::string("state ") + state), std::string::npos)
        << feedback_.back().reason;
    }
    // Back to tracking: the first frame re-baselines (B), then V again.
    feeder_->set_state('B');
    feeder_->set_state('V');
    ASSERT_TRUE(wait_for([&] {return feedback_.back().valid;}));
  }
}

TEST_F(VehicleLinkTest, TransientBaselineDoesNotInvalidateValidMotionFeedback)
{
  PtyPair pty{true};
  start(pty);
  boot(pty);
  feeder_ = std::make_unique<Feeder>(pty);
  feeder_->start();
  ASSERT_TRUE(wait_for([&] {
    return !feedback_.empty() && feedback_.back().valid;
  }));

  size_t before;
  {
    std::lock_guard<std::mutex> l(mutex_);
    before = feedback_.size();
  }
  feeder_->set_state('B');
  std::this_thread::sleep_for(std::chrono::milliseconds(40));
  feeder_->set_state('V');
  ASSERT_TRUE(wait_for([&] {return feedback_.size() > before + 5;}));
  std::lock_guard<std::mutex> l(mutex_);
  for (size_t i = before; i < feedback_.size(); ++i) {
    EXPECT_TRUE(feedback_[i].valid) << feedback_[i].reason;
  }
}

TEST_F(VehicleLinkTest, TheHandshakeCompletesAgainstARunningBoardThatOnlyAnswersQueries)
{
  FakeCar car;  // already running: opening the port does not reset it, no banner unasked
  car.start();
  start(car);
  ASSERT_TRUE(wait_for([&] {return !backend_.empty() && backend_.back().ready;}, 6000ms))
    << "the handshake never completed";
  EXPECT_GE(car.query_count(), 1);
  EXPECT_EQ(car.banner_count(), 1);
  // The query is a handshake tool only: none after the banner, and the link stays up.
  const int queries = car.query_count();
  std::this_thread::sleep_for(900ms);
  EXPECT_EQ(car.query_count(), queries);
  EXPECT_EQ(car.banner_count(), 1);
  EXPECT_TRUE(backend_.back().ready);
}

TEST_F(VehicleLinkTest, TheHandshakeCompletesAgainstABoardThatResetsOnOpen)
{
  FakeCar car;
  car.reset_on_open = true;
  car.startup_ms = 800;
  // ROM boot text, ending in a partial line that runs into the banner.
  car.boot_output += "load:0x3fff0030,len:1156\r\nentry 0x400806";
  car.start();
  start(car);
  ASSERT_TRUE(wait_for([&] {return !backend_.empty() && backend_.back().ready;}, 6000ms))
    << "the handshake never completed";
  const int queries = car.query_count();
  std::this_thread::sleep_for(900ms);
  EXPECT_EQ(car.query_count(), queries);
  EXPECT_TRUE(backend_.back().ready);
}

TEST_F(VehicleLinkTest, NoFeedbackBeforeTheFirmwareBannerOrWithoutTelemetry)
{
  PtyPair pty{true};
  start(pty);
  // Link not up: the first thing published is an invalid report, never a valid one.
  ASSERT_TRUE(wait_for([&] {return !feedback_.empty();}, 2000ms));
  {
    std::lock_guard<std::mutex> l(mutex_);
    for (const auto & f : feedback_) {
      EXPECT_FALSE(f.valid);
    }
  }
  // Telemetry that arrives before the banner (stale bytes of an earlier session) is not
  // published and does not make the feedback valid.
  feeder_ = std::make_unique<Feeder>(pty);
  feeder_->start();
  std::this_thread::sleep_for(400ms);
  {
    std::lock_guard<std::mutex> l(mutex_);
    EXPECT_TRUE(imu_.empty());
    EXPECT_TRUE(twist_.empty());
    for (const auto & f : feedback_) {
      EXPECT_FALSE(f.valid);
    }
  }
}

TEST_F(VehicleLinkTest, TelemetryIsForwardedWhileTheAdapterIsStillInItsHandshake)
{
  PtyPair pty{true};
  start(pty);
  // The banner and a telemetry burst arrive together: the burst is read while the neutral
  // write that completes the handshake is still pending.
  std::string burst = "READY,UAMC,2,DRIVE\n";
  for (int i = 0; i < 30; ++i) {
    burst += frame(
      "W1," + std::to_string(i) + "," + std::to_string(1'000'000 + 10'000 * i) + "," +
      (i == 0 ? "B" : "V") + ",32,2000,0");
    if (i % 2 == 0) {
      burst += frame(
        "I1," + std::to_string(i / 2) + "," + std::to_string(1'000'000 + 10'000 * i) +
        ",1,0,0,981,0,0,0");
    }
  }
  ASSERT_TRUE(pty.write_all(burst));
  std::string line;
  ASSERT_TRUE(pty.read_line(line, 2000ms));
  EXPECT_EQ(line, kNeutral);
  // 10 frames ready the clock; the rest are published.
  ASSERT_TRUE(wait_for([&] {return imu_.size() >= 5 && twist_.size() >= 10;}));
  ASSERT_TRUE(wait_for([&] {return !backend_.empty() && backend_.back().ready;}));
  std::lock_guard<std::mutex> l(mutex_);
  EXPECT_EQ(backend_.back().backend_session_id, "backend-1");
}

TEST_F(VehicleLinkTest, TelemetryBeforeTheBannerIsDiscardedAndCounted)
{
  PtyPair pty{true};
  start(pty);
  std::string stale;
  for (int i = 0; i < 6; ++i) {
    stale += frame(
      "I1," + std::to_string(i) + "," + std::to_string(500'000 + 20'000 * i) + ",1,0,0,981,0,0,0");
  }
  ASSERT_TRUE(pty.write_all(stale));
  std::this_thread::sleep_for(200ms);
  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
  std::string line;
  ASSERT_TRUE(pty.read_line(line, 2000ms));
  EXPECT_EQ(line, kNeutral);
  ASSERT_TRUE(wait_for([&] {return diag_updates_ >= 2;}));
  EXPECT_TRUE(wait_for([&] {return diag_.count("vehicle_link: link") == 1;}));
  EXPECT_TRUE(wait_diag("link", "settle_discarded", "6"));
  std::lock_guard<std::mutex> l(mutex_);
  EXPECT_TRUE(imu_.empty());
}

TEST_F(VehicleLinkTest, SensorsFirmwareIsWrongFirmwareAndDrivesNothing)
{
  PtyPair pty{true};
  start(pty);
  ASSERT_TRUE(pty.write_all("READY,UAMC,1,SENSORS\n"));
  ASSERT_TRUE(wait_for([&] {
    return !backend_.empty() && !backend_.back().ready &&
           backend_.back().reason.find("SENSORS") != std::string::npos;
  }));
  drive_pub_->publish(drive(1, 0.0, 0.0));
  std::string line;
  EXPECT_FALSE(pty.read_line(line, 400ms)) << line;  // nothing was ever written to the car
  EXPECT_TRUE(wait_diag("link", "firmware", "SENSORS"));
  EXPECT_TRUE(wait_diag("link", "refused", "true"));
  std::lock_guard<std::mutex> l(mutex_);
  EXPECT_EQ(diag_["vehicle_link: link"].level, DiagnosticStatus::ERROR);
  EXPECT_TRUE(imu_.empty());
  EXPECT_TRUE(twist_.empty());
  for (const auto & f : feedback_) {
    EXPECT_FALSE(f.valid);
  }
}

TEST_F(VehicleLinkTest, MidStreamBannerFailsTheLinkClosedAndFeedbackGoesInvalid)
{
  PtyPair pty{true};
  start(pty);
  boot(pty);
  feeder_ = std::make_unique<Feeder>(pty);
  feeder_->start();
  ASSERT_TRUE(wait_for([&] {return !feedback_.empty() && feedback_.back().valid;}));

  // The ESP32 reset itself (brown-out): the A2 rule applies unchanged, the adapter fails closed
  // and needs a new process; the bridge side reports the link down.
  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
  feeder_->stop();  // nobody reads the port any more
  ASSERT_TRUE(wait_for([&] {
    return !backend_.empty() && !backend_.back().ready &&
           backend_.back().reason.find("repeated READY") != std::string::npos;
  }));
  ASSERT_TRUE(wait_for([&] {return !feedback_.empty() && !feedback_.back().valid;}));
  {
    std::lock_guard<std::mutex> l(mutex_);
    EXPECT_NE(feedback_.back().reason.find("Serial link down"), std::string::npos)
      << feedback_.back().reason;
  }
  drive_pub_->publish(drive(1, 0.0, 0.0));
  EXPECT_TRUE(wait_diag("link", "serial_connected", "false"));
}

TEST_F(VehicleLinkTest, AConstructorThatFailsAfterTheLinkStartedTearsDownCleanly)
{
  // The status topic is created last, after the transport's worker and the telemetry relay run:
  // an invalid name fails the constructor with the link already coming up. What is torn down
  // then must not touch anything already destroyed (the relay used to ask the transport why the
  // link ended, while the transport was being destroyed).
  for (int i = 0; i < 25; ++i) {
    PtyPair pty{true};
    rclcpp::NodeOptions options;
    options.parameter_overrides(params(pty, {rclcpp::Parameter("status_topic", "not a valid topic")}));
    EXPECT_THROW(VehicleLinkNode node(options), rclcpp::exceptions::InvalidTopicNameError) << i;
  }
}

TEST_F(VehicleLinkTest, AnExceptionOutOfTheExecutorStillEndsTheLinkInNeutralWithANonZeroResult)
{
  PtyPair pty{true};
  rclcpp::NodeOptions options;
  options.parameter_overrides(params(pty));
  auto node = std::make_shared<VehicleLinkNode>(options);
  // Another node on the same executor stands in for any callback that throws.
  auto other = std::make_shared<rclcpp::Node>("vehicle_link_thrower");
  std::atomic<bool> armed{false};
  auto timer = other->create_wall_timer(10ms, [&armed]() {
      if (armed) {
        throw std::runtime_error("injected callback failure");
      }
    });
  auto drive_pub = other->create_publisher<Drive>("/drive/authorized", rclcpp::QoS(1));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(other);
  std::atomic<int> code{-1};
  std::thread spinner([&]() {code = uamc::vehicle_link::run_until_stopped(node, executor);});

  ASSERT_TRUE(pty.write_all("READY,UAMC,2,DRIVE\n"));
  std::string line;
  ASSERT_TRUE(pty.read_line(line, 2000ms));
  ASSERT_EQ(line, kNeutral);

  // Motion renewed every 30 ms by a thread that keeps going after the failure.
  std::atomic<bool> commanding{true};
  std::thread commander([&]() {
      uint64_t seq = 1;
      auto make = [&](double speed, double steering) {
          Drive d;
          d.identity.session_id = "sess-1";
          d.identity.arm_id = "arm-1";
          d.identity.run_id = "run-1";
          d.backend_session_id = "backend-1";
          d.sequence = seq++;
          d.command.header.stamp = other->now();
          d.command.header.frame_id = "base_link";
          d.command.drive.speed = static_cast<float>(speed);
          d.command.drive.steering_angle = static_cast<float>(steering);
          return d;
        };
      drive_pub->publish(make(0.0, 0.0));
      std::this_thread::sleep_for(80ms);
      while (commanding) {
        drive_pub->publish(make(0.20, -0.35));
        std::this_thread::sleep_for(30ms);
      }
    });
  bool moving = false;
  const auto until = std::chrono::steady_clock::now() + 3000ms;
  while (!moving && std::chrono::steady_clock::now() < until) {
    moving = pty.read_line(line, 100ms) && line == kMotion;
  }
  ASSERT_TRUE(moving);

  armed = true;   // the next timer tick throws out of the executor
  const auto stopped_by = std::chrono::steady_clock::now() + 4000ms;
  while (code == -1 && std::chrono::steady_clock::now() < stopped_by) {
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_EQ(code.load(), 1);

  // The commander keeps publishing; the last frame the car gets must still be neutral.
  std::vector<std::string> after;
  const auto read_until = std::chrono::steady_clock::now() + 500ms;
  while (std::chrono::steady_clock::now() < read_until) {
    if (pty.read_line(line, 50ms)) {
      after.push_back(line);
    }
  }
  commanding = false;
  commander.join();
  if (code == -1) {
    executor.cancel();   // the run did not stop: do not hang the test on it
  }
  spinner.join();
  ASSERT_FALSE(after.empty());
  EXPECT_EQ(after.back(), kNeutral) << "the last frame the car got must be neutral";
}

TEST_F(VehicleLinkTest, InvalidParametersAreRejectedBeforeAnyPortIsOpened)
{
  PtyPair pty{true};
  auto make = [&](std::vector<rclcpp::Parameter> overrides, const char * drop = nullptr) {
      auto p = params(pty, std::move(overrides));
      p.erase(
        std::remove_if(
          p.begin(), p.end(), [drop](const auto & q) {return drop && q.get_name() == drop;}),
        p.end());
      rclcpp::NodeOptions options;
      options.parameter_overrides(std::move(p));
      VehicleLinkNode node(options);
    };
  EXPECT_NO_THROW(make({}));
  // Nothing about feedback timing or the bridge has a default.
  EXPECT_THROW(make({}, "motion_feedback_stale_report_period_ms"), std::invalid_argument);
  EXPECT_THROW(make({}, "wheel_m_per_count"), std::invalid_argument);
  EXPECT_THROW(make({}, "gyro_scale"), std::invalid_argument);
  EXPECT_THROW(
    make({rclcpp::Parameter("motion_feedback_stale_report_period_ms", 0)}), std::invalid_argument);
  EXPECT_THROW(
    make({rclcpp::Parameter("motion_feedback_stale_report_period_ms", 60000)}),
    std::invalid_argument);
  // The adapter's own checks still apply.
  EXPECT_THROW(make({rclcpp::Parameter("session_id", "")}), std::invalid_argument);
  EXPECT_THROW(make({rclcpp::Parameter("calibration_file", "")}), std::invalid_argument);
  EXPECT_THROW(
    make({rclcpp::Parameter("calibration_file", "/tmp/uamc-no-such-cal.yaml")}),
    std::invalid_argument);
  EXPECT_THROW(make({rclcpp::Parameter("max_speed", 0.0)}), std::invalid_argument);
  // And the bridge's.
  EXPECT_THROW(make({rclcpp::Parameter("wheel_forward_sign", 0)}), std::invalid_argument);
  std::string line;
  EXPECT_FALSE(pty.read_line(line, 50ms));
}

}  // namespace
