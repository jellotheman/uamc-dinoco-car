// End-to-end tests: a real PTY stands in for the ESP32, the real node runs in
// process and the test subscribes to its topics.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "uamc_interfaces/msg/wheel_encoder.hpp"

#include "esp32_protocol.hpp"
#include "pty_pair.hpp"
#include "sensor_bridge_node.hpp"

using namespace std::chrono_literals;
using diagnostic_msgs::msg::DiagnosticStatus;
using uamc::sensor_bridge::SensorBridgeNode;
using uamc::test::PtyPair;
using Encoder = uamc_interfaces::msg::WheelEncoder;

namespace
{

std::string frame(const std::string & payload)
{
  char crc[8];
  std::snprintf(crc, sizeof(crc), ",%04X\n", uamc::physical_adapter::crc16_ccitt_false(payload));
  return payload + crc;
}

class SensorBridgeNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void start(std::vector<rclcpp::Parameter> overrides, bool sim_time = false)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(profile_params(std::move(overrides)));
    if (sim_time) {
      options.append_parameter_override("use_sim_time", true);
    }
    node_ = std::make_shared<SensorBridgeNode>(options);
    probe_ = std::make_shared<rclcpp::Node>("sensor_bridge_probe");
    imu_sub_ = probe_->create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data_raw", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        std::lock_guard<std::mutex> l(mutex_);
        imu_.push_back(*m);
        imu_receipt_.push_back(probe_->now());
      });
    twist_sub_ = probe_->create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
      "/wheel/twist", rclcpp::SensorDataQoS(),
      [this](geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr m) {
        std::lock_guard<std::mutex> l(mutex_);
        twist_.push_back(*m);
      });
    encoder_sub_ = probe_->create_subscription<uamc_interfaces::msg::WheelEncoder>(
      "/wheel/encoder", rclcpp::SensorDataQoS(),
      [this](uamc_interfaces::msg::WheelEncoder::ConstSharedPtr m) {
        std::lock_guard<std::mutex> l(mutex_);
        encoder_.push_back(*m);
      });
    diag_sub_ = probe_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", rclcpp::QoS(10),
      [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr m) {
        std::lock_guard<std::mutex> l(mutex_);
        for (const auto & status : m->status) {
          if (status.name.rfind("sensor_bridge: ", 0) == 0) {
            diag_[status.name.substr(15)] = status;
            have_diag_ = true;
            if (status.name.find("imu") != std::string::npos &&
              status.level == DiagnosticStatus::OK &&
              status.message.find("starting up") == std::string::npos)
            {
              saw_imu_ok_ = true;
            }
          }
        }
      });
    executor_.add_node(node_);
    executor_.add_node(probe_);
    spinner_ = std::thread([this]() {executor_.spin();});
  }

  void TearDown() override
  {
    executor_.cancel();
    if (spinner_.joinable()) {
      spinner_.join();
    }
    if (node_) {
      node_->shutdown();
    }
  }

  std::vector<rclcpp::Parameter> base_params(const PtyPair & pty)
  {
    return {
      rclcpp::Parameter("serial_device", pty.slave_path()),
      rclcpp::Parameter("stale_timeout_ms", 300),
      rclcpp::Parameter("reopen_interval_ms", 100),
      rclcpp::Parameter("settle_ms", 1),
    };
  }

  // Every value the physical profile supplies; the node has no calibration defaults.
  static std::vector<rclcpp::Parameter> profile_params(
    std::vector<rclcpp::Parameter> overrides = {})
  {
    std::vector<rclcpp::Parameter> params = {
      rclcpp::Parameter("serial_baud", 115200),
      rclcpp::Parameter("wheel_forward_sign", -1),
      rclcpp::Parameter("wheel_m_per_count", 1.4551e-5),
      rclcpp::Parameter("wheel_speed_sigma_mps", 0.01),
      rclcpp::Parameter("wheel_speed_relative_sigma", 0.03),
      rclcpp::Parameter("wheel_lateral_sigma_mps", 0.05),
      rclcpp::Parameter("gyro_noise_sigma_rad_s", std::vector<double>{0.0013, 0.0015, 0.0011}),
      rclcpp::Parameter("gyro_scale", std::vector<double>{1.0, 1.0, 1.0}),
      rclcpp::Parameter("accel_noise_sigma_m_s2", std::vector<double>{0.014, 0.020, 0.023}),
      rclcpp::Parameter("stale_timeout_ms", 500),
      rclcpp::Parameter("max_line_bytes", 128),
      rclcpp::Parameter("reopen_interval_ms", 1000),
      rclcpp::Parameter("settle_ms", 200),
      rclcpp::Parameter("gyro_bias_enabled", true),
      rclcpp::Parameter("gyro_bias_dwell_s", 1.0),
      rclcpp::Parameter("gyro_bias_window_s", 2.0),
      rclcpp::Parameter("gyro_bias_rotation_guard_rad_s", 0.02),
      rclcpp::Parameter("gyro_bias_blend", 0.2),
      rclcpp::Parameter("gyro_bias_standstill_max_delta_counts", 1),
      rclcpp::Parameter("gyro_bias_standstill_max_net_counts", 2),
      rclcpp::Parameter("gyro_bias_max_wheel_gap_s", 0.05),
    };
    for (auto & override : overrides) {
      bool replaced = false;
      for (auto & p : params) {
        if (p.get_name() == override.get_name()) {
          p = override;
          replaced = true;
        }
      }
      if (!replaced) {
        params.push_back(override);
      }
    }
    return params;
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

  using DiagMap = std::map<std::string, DiagnosticStatus>;

  // Wait for a diagnostics update published after this call whose statuses satisfy `pred`.
  bool wait_diag(std::function<bool(const DiagMap &)> pred)
  {
    {
      std::lock_guard<std::mutex> l(mutex_);
      have_diag_ = false;
    }
    const auto deadline = std::chrono::steady_clock::now() + 6000ms;
    while (std::chrono::steady_clock::now() < deadline) {
      {
        std::lock_guard<std::mutex> l(mutex_);
        if (have_diag_ && pred(diag_)) {
          return true;
        }
        have_diag_ = false;
      }
      std::this_thread::sleep_for(50ms);
    }
    return false;
  }

  // Status whose task name contains `part` ("link", "imu", "wheel").
  static const DiagnosticStatus & status(const DiagMap & diag, const std::string & part)
  {
    static const DiagnosticStatus none;
    for (const auto & [name, s] : diag) {
      if (name.find(part) != std::string::npos) {
        return s;
      }
    }
    return none;
  }

  // Value of `key` in whichever status carries it.
  static std::string value(const DiagMap & diag, const std::string & key)
  {
    for (const auto & [name, s] : diag) {
      for (const auto & kv : s.values) {
        if (kv.key == key) {
          return kv.value;
        }
      }
    }
    return "<missing>";
  }

  // Real-time paced IMU stream at 20 ms cadence from `first_seq`.
  void send_imu(PtyPair & pty, int count, int first_seq, int64_t first_us)
  {
    for (int i = 0; i < count; ++i) {
      pty.write_all(
        frame(
          "I1," + std::to_string(first_seq + i) + "," + std::to_string(first_us + 20000 * i) +
          ",1,981,-50,200,900,-1800,45"));
      std::this_thread::sleep_for(20ms);
    }
  }

  // A car standing still: a wheel frame every 10 ms (zero delta) and an IMU frame every 20 ms
  // carrying the raw gyro `gyro_lsb` (1/900 rad/s), paced in real time.
  void stand_still(PtyPair & pty, int ms, std::array<int, 3> gyro_lsb, int first_tick = 0)
  {
    for (int i = first_tick; i < first_tick + ms / 10; ++i) {
      const int64_t us = 1'000'000 + 10'000 * static_cast<int64_t>(i);
      pty.write_all(
        frame(
          "W1," + std::to_string(i) + "," + std::to_string(us) + (i == 0 ? ",B,32," : ",V,32,") +
          "1000,0"));
      if (i % 2 == 0) {
        pty.write_all(
          frame(
            "I1," + std::to_string(i / 2) + "," + std::to_string(us) + ",1,0,0,981," +
            std::to_string(gyro_lsb[0]) + "," + std::to_string(gyro_lsb[1]) + "," +
            std::to_string(gyro_lsb[2])));
      }
      std::this_thread::sleep_for(10ms);
    }
  }

  std::shared_ptr<SensorBridgeNode> node_;
  std::shared_ptr<rclcpp::Node> probe_;
  rclcpp::executors::MultiThreadedExecutor executor_{rclcpp::ExecutorOptions(), 2};
  std::thread spinner_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr twist_sub_;
  rclcpp::Subscription<uamc_interfaces::msg::WheelEncoder>::SharedPtr encoder_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_sub_;
  std::mutex mutex_;
  std::vector<sensor_msgs::msg::Imu> imu_;
  std::vector<rclcpp::Time> imu_receipt_;
  std::vector<geometry_msgs::msg::TwistWithCovarianceStamped> twist_;
  std::vector<uamc_interfaces::msg::WheelEncoder> encoder_;
  DiagMap diag_;
  bool have_diag_{false};
  bool saw_imu_ok_{false};
};

TEST_F(SensorBridgeNodeTest, RejectsBadOrMissingParametersAtConstruction)
{
  auto make = [](std::vector<rclcpp::Parameter> overrides, const char * drop = nullptr) {
      auto params = profile_params(std::move(overrides));
      params.erase(
        std::remove_if(
          params.begin(), params.end(),
          [drop](const rclcpp::Parameter & p) {return drop && p.get_name() == drop;}),
        params.end());
      rclcpp::NodeOptions options;
      options.parameter_overrides(std::move(params));
      SensorBridgeNode node(options);
    };
  const rclcpp::Parameter device("serial_device", "/dev/null");
  EXPECT_THROW(make({}), std::invalid_argument);  // no serial_device
  EXPECT_THROW(make({device, rclcpp::Parameter("wheel_forward_sign", 0)}), std::invalid_argument);
  EXPECT_THROW(
    make({device, rclcpp::Parameter("gyro_noise_sigma_rad_s", std::vector<double>{0.1, 0.1})}),
    std::invalid_argument);
  // The profile is the only source of calibration: no parameter, no default.
  for (const char * required :
    {"serial_baud", "wheel_forward_sign", "wheel_m_per_count", "wheel_speed_sigma_mps",
      "wheel_speed_relative_sigma", "wheel_lateral_sigma_mps", "gyro_noise_sigma_rad_s",
      "accel_noise_sigma_m_s2", "gyro_scale",
      "stale_timeout_ms", "max_line_bytes", "reopen_interval_ms", "settle_ms",
      "gyro_bias_enabled", "gyro_bias_dwell_s", "gyro_bias_window_s",
      "gyro_bias_rotation_guard_rad_s", "gyro_bias_blend", "gyro_bias_standstill_max_delta_counts",
      "gyro_bias_standstill_max_net_counts", "gyro_bias_max_wheel_gap_s"})
  {
    EXPECT_THROW(make({device}, required), std::invalid_argument) << required;
  }
  EXPECT_THROW(
    make({device, rclcpp::Parameter("gyro_scale", std::vector<double>{1.0, 1.0})}),
    std::invalid_argument);
  EXPECT_THROW(
    make({device, rclcpp::Parameter("gyro_scale", std::vector<double>{1.0, 1.0, 1.3})}),
    std::invalid_argument);
  EXPECT_THROW(make({device, rclcpp::Parameter("reopen_interval_ms", 0)}), std::invalid_argument);
  EXPECT_THROW(make({device, rclcpp::Parameter("gyro_bias_blend", 0.0)}), std::invalid_argument);
  EXPECT_THROW(
    make({device, rclcpp::Parameter("wheel_lateral_sigma_mps", 0.0)}), std::invalid_argument);
  EXPECT_THROW(
    make({device, rclcpp::Parameter("gyro_bias_standstill_max_delta_counts", -1)}),
    std::invalid_argument);
  EXPECT_THROW(
    make({device, rclcpp::Parameter("gyro_bias_max_wheel_gap_s", 0.0)}), std::invalid_argument);
  EXPECT_THROW(make({device, rclcpp::Parameter("gyro_bias_window_s", 0.0)}), std::invalid_argument);
  EXPECT_THROW(
    make({device, rclcpp::Parameter("gyro_bias_rotation_guard_rad_s", -0.1)}),
    std::invalid_argument);
  // wheel_counts_per_turn no longer exists (only 4096 was ever legal).
  rclcpp::NodeOptions options;
  options.parameter_overrides(profile_params({device}));
  SensorBridgeNode ok(options);
  EXPECT_FALSE(ok.has_parameter("wheel_counts_per_turn"));
}

TEST_F(SensorBridgeNodeTest, BytesQueuedBeforeOpeningAreFlushed)
{
  PtyPair pty;
  // A stale burst long enough to ready the clock, queued before the node opens the port.
  for (int i = 0; i < 15; ++i) {
    pty.write_all(frame("I1," + std::to_string(i) + "," + std::to_string(100000 + i * 20000) +
      ",1,981,0,0,0,0,0"));
  }
  start(base_params(pty));
  std::this_thread::sleep_for(500ms);
  pty.write_all(frame("I1,271740,5400000000,1,981,0,0,0,0,0"));
  std::this_thread::sleep_for(300ms);
  EXPECT_TRUE(imu_.empty());
  ASSERT_TRUE(wait_diag([&](const DiagMap & d) {
    const auto & link = status(d, "link");
    for (const auto & kv : link.values) {
      if (kv.key == "settle_discarded") {
        EXPECT_EQ(kv.value, "0");
      }
      if (kv.key == "resyncs") {
        EXPECT_EQ(kv.value, "0");
      }
    }
    return !link.values.empty();
  }));
}

TEST_F(SensorBridgeNodeTest, FramesInProduceCorrectlyStampedMessages)
{
  PtyPair pty;
  start(base_params(pty));
  std::this_thread::sleep_for(300ms);  // let discovery settle

  pty.write_all("READY,UAMC,1,SENSORS\n");
  // The clock mapper needs several frames before anything is stamped and published.
  send_imu(pty, 16, 1, 1'000'000);
  pty.write_all(frame("W1,10,1320000,B,32,1000,0"));
  std::this_thread::sleep_for(10ms);
  pty.write_all(frame("W1,11,1330000,V,32,990,-10"));  // -10 counts in 10 ms
  std::this_thread::sleep_for(10ms);
  send_imu(pty, 6, 17, 1'340'000);

  ASSERT_TRUE(wait_for([&] {return imu_.size() >= 13 && twist_.size() >= 1 && encoder_.size() >= 2;}));
  std::lock_guard<std::mutex> l(mutex_);
  // Frames seen before the mapper was ready (the first 9 of 16) were not published.
  ASSERT_EQ(imu_.size(), 13u);

  const auto & imu = imu_[0];
  EXPECT_EQ(imu.header.frame_id, "imu_link");
  EXPECT_DOUBLE_EQ(imu.orientation_covariance[0], -1.0);
  EXPECT_NEAR(imu.linear_acceleration.x, 9.81, 1e-12);
  EXPECT_NEAR(imu.angular_velocity.y, -2.0, 1e-12);
  EXPECT_NEAR(imu.angular_velocity_covariance[0], 0.0013 * 0.0013, 1e-12);
  EXPECT_NEAR(imu.angular_velocity_covariance[4], 0.0015 * 0.0015, 1e-12);
  EXPECT_NEAR(imu.angular_velocity_covariance[8], 0.0011 * 0.0011, 1e-12);
  EXPECT_NEAR(imu.linear_acceleration_covariance[0], 0.014 * 0.014, 1e-12);
  EXPECT_NEAR(imu.linear_acceleration_covariance[4], 0.020 * 0.020, 1e-12);
  EXPECT_NEAR(imu.linear_acceleration_covariance[8], 0.023 * 0.023, 1e-12);
  EXPECT_DOUBLE_EQ(imu.angular_velocity_covariance[1], 0.0);

  // Stamps follow ESP32 sample spacing (20 ms) and are never later than
  // the moment the message was received.
  for (size_t i = 1; i < imu_.size(); ++i) {
    if (i == 7) {
      continue;  // wheel frames sit between the two IMU bursts
    }
    const auto dt = (rclcpp::Time(imu_[i].header.stamp) - rclcpp::Time(imu_[i - 1].header.stamp));
    // The offset estimate may move by receipt jitter, never by whole periods.
    EXPECT_NEAR(static_cast<double>(dt.nanoseconds()), 20e6, 5e6) << i;
  }
  for (size_t i = 0; i < imu_.size(); ++i) {
    const auto lead = imu_receipt_[i] - rclcpp::Time(imu_[i].header.stamp);
    EXPECT_GE(lead.nanoseconds(), 0) << i;
    EXPECT_LT(lead.nanoseconds(), 1'000'000'000) << i;
  }

  const auto & twist = twist_[0];
  EXPECT_EQ(twist.header.frame_id, "base_link");
  // sign -1: -10 counts / 10 ms * 1.4551e-5 m/count becomes +0.014551 m/s
  EXPECT_NEAR(twist.twist.twist.linear.x, 0.014551, 1e-9);
  EXPECT_DOUBLE_EQ(twist.twist.twist.linear.y, 0.0);
  const double sigma = 0.01 + 0.03 * 0.014551;
  EXPECT_NEAR(twist.twist.covariance[0], sigma * sigma, 1e-9);
  // Sideways speed is measured as zero with the lateral sigma; the other axes are unused.
  EXPECT_DOUBLE_EQ(twist.twist.covariance[7], 0.05 * 0.05);
  for (const size_t unused : {14u, 21u, 28u, 35u}) {
    EXPECT_DOUBLE_EQ(twist.twist.covariance[unused], 1.0e6) << unused;
  }

  EXPECT_EQ(encoder_[0].state, Encoder::STATE_BASELINE);
  EXPECT_FALSE(encoder_[0].rate_valid);
  EXPECT_FALSE(encoder_[0].delta_valid);
  EXPECT_TRUE(encoder_[0].raw_counts_valid);
  EXPECT_EQ(encoder_[0].raw_counts, 1000);
  EXPECT_EQ(encoder_[1].state, Encoder::STATE_VALID);
  EXPECT_EQ(encoder_[1].delta_counts, -10);
  EXPECT_TRUE(encoder_[1].delta_valid);
  EXPECT_TRUE(encoder_[1].rate_valid);
  EXPECT_NEAR(
    static_cast<double>(
      (rclcpp::Time(encoder_[1].header.stamp) - rclcpp::Time(encoder_[0].header.stamp))
      .nanoseconds()),
    10e6, 5e6);

  // The bridge never publishes motion feedback.
  EXPECT_EQ(probe_->count_publishers("/feedback/motion"), 0u);
}

TEST_F(SensorBridgeNodeTest, StandstillBiasIsLearnedPublishedCorrectedAndReported)
{
  PtyPair pty;
  auto params = base_params(pty);
  params.emplace_back("gyro_bias_dwell_s", 0.2);
  params.emplace_back("gyro_bias_window_s", 0.4);
  start(params);
  std::this_thread::sleep_for(300ms);
  pty.write_all("READY,UAMC,1,SENSORS\n");

  // Before any estimate the bridge says so, and publishes the raw rate.
  stand_still(pty, 150, {2, -3, 1});
  ASSERT_TRUE(wait_diag([&](const DiagMap & d) {
      return value(d, "gyro_bias_learned") == "false" &&
      status(d, "gyro bias").level == DiagnosticStatus::WARN;
    }));
  {
    std::lock_guard<std::mutex> l(mutex_);
    EXPECT_NE(status(diag_, "gyro bias").message.find("not learned"), std::string::npos);
    EXPECT_EQ(value(diag_, "gyro_bias_enabled"), "true");
    ASSERT_FALSE(imu_.empty());
    EXPECT_NEAR(imu_.front().angular_velocity.x, 2.0 / 900.0, 1e-12);
    EXPECT_NEAR(imu_.front().angular_velocity.y, -3.0 / 900.0, 1e-12);
    EXPECT_NEAR(imu_.front().angular_velocity.z, 1.0 / 900.0, 1e-12);
  }

  // dwell 0.2 s + window 0.4 s of standstill, then corrected samples. The stream keeps running
  // while the diagnostics are read: "standstill" is only reported while the IMU is fresh.
  std::thread feeder([&]() {stand_still(pty, 3'000, {2, -3, 1}, 15);});
  const bool reported = wait_diag([&](const DiagMap & d) {
      return value(d, "gyro_bias_learned") == "true" && value(d, "standstill") == "true";
    });
  struct Join
  {
    std::thread & t;
    ~Join() {t.join();}
  } join{feeder};
  std::lock_guard<std::mutex> l(mutex_);
  ASSERT_TRUE(reported);
  const auto & gyro_status = status(diag_, "gyro bias");
  EXPECT_EQ(gyro_status.level, DiagnosticStatus::OK);
  EXPECT_NEAR(std::stod(value(diag_, "gyro_bias_x_rad_s")), 2.0 / 900.0, 1e-6);
  EXPECT_NEAR(std::stod(value(diag_, "gyro_bias_y_rad_s")), -3.0 / 900.0, 1e-6);
  EXPECT_NEAR(std::stod(value(diag_, "gyro_bias_z_rad_s")), 1.0 / 900.0, 1e-6);
  EXPECT_EQ(value(diag_, "standstill"), "true");
  EXPECT_NE(value(diag_, "gyro_bias_windows_learned"), "0");
  EXPECT_EQ(value(diag_, "gyro_bias_guard_rejections"), "0");
  const auto & last = imu_.back();
  EXPECT_NEAR(last.angular_velocity.x, 0.0, 1e-9);
  EXPECT_NEAR(last.angular_velocity.y, 0.0, 1e-9);
  EXPECT_NEAR(last.angular_velocity.z, 0.0, 1e-9);
  // Only the rate is corrected: covariance and accelerometer are as measured.
  EXPECT_NEAR(last.angular_velocity_covariance[0], 0.0013 * 0.0013, 1e-12);
  EXPECT_NEAR(last.linear_acceleration.z, 9.81, 1e-12);
}

TEST_F(SensorBridgeNodeTest, GyroScaleIsAppliedAfterBiasAndScalesTheCovariance)
{
  PtyPair pty;
  auto params = base_params(pty);
  params.emplace_back("gyro_bias_dwell_s", 0.2);
  params.emplace_back("gyro_bias_window_s", 0.4);
  params.emplace_back("gyro_scale", std::vector<double>{1.05, 0.9, 1.07});
  start(params);
  std::this_thread::sleep_for(300ms);
  pty.write_all("READY,UAMC,1,SENSORS\n");

  // Before any bias is learned the rate is scale * raw.
  stand_still(pty, 150, {2, -3, 1});
  ASSERT_TRUE(wait_diag([&](const DiagMap & d) {return value(d, "gyro_bias_learned") == "false";}));
  {
    std::lock_guard<std::mutex> l(mutex_);
    ASSERT_FALSE(imu_.empty());
    EXPECT_NEAR(imu_.front().angular_velocity.x, 1.05 * 2.0 / 900.0, 1e-12);
    EXPECT_NEAR(imu_.front().angular_velocity.y, 0.9 * -3.0 / 900.0, 1e-12);
    EXPECT_NEAR(imu_.front().angular_velocity.z, 1.07 * 1.0 / 900.0, 1e-12);
  }
  // Once learned, a rate of raw 2, -3, 1 LSB is pure bias: zero stays zero whatever the scale,
  // and the diagnostics keep the bias in raw sensor units.
  std::thread feeder([&]() {stand_still(pty, 3'000, {2, -3, 1}, 15);});
  const bool reported = wait_diag([&](const DiagMap & d) {
      return value(d, "gyro_bias_learned") == "true" && value(d, "standstill") == "true";
    });
  struct Join
  {
    std::thread & t;
    ~Join() {t.join();}
  } join{feeder};
  std::lock_guard<std::mutex> l(mutex_);
  ASSERT_TRUE(reported);
  EXPECT_NEAR(std::stod(value(diag_, "gyro_bias_z_rad_s")), 1.0 / 900.0, 1e-6);
  EXPECT_NEAR(std::stod(value(diag_, "gyro_bias_x_rad_s")), 2.0 / 900.0, 1e-6);
  const auto & last = imu_.back();
  EXPECT_NEAR(last.angular_velocity.x, 0.0, 1e-9);
  EXPECT_NEAR(last.angular_velocity.z, 0.0, 1e-9);
  EXPECT_NEAR(last.angular_velocity_covariance[0], std::pow(1.05 * 0.0013, 2), 1e-12);
  EXPECT_NEAR(last.angular_velocity_covariance[4], std::pow(0.9 * 0.0015, 2), 1e-12);
  EXPECT_NEAR(last.angular_velocity_covariance[8], std::pow(1.07 * 0.0011, 2), 1e-12);
  EXPECT_NEAR(last.linear_acceleration_covariance[0], 0.014 * 0.014, 1e-12);
}

TEST_F(SensorBridgeNodeTest, StandstillIsNotReportedOnceTheImuGoesQuiet)
{
  PtyPair pty;
  auto params = base_params(pty);
  params.emplace_back("gyro_bias_dwell_s", 0.2);
  params.emplace_back("gyro_bias_window_s", 0.4);
  start(params);
  std::this_thread::sleep_for(300ms);
  pty.write_all("READY,UAMC,1,SENSORS\n");
  stand_still(pty, 1'200, {2, -3, 1});
  ASSERT_TRUE(wait_diag([&](const DiagMap & d) {
      return value(d, "gyro_bias_learned") == "true";
    }));
  // The port goes silent (stale timeout 300 ms): the last "standing still" is no longer news.
  ASSERT_TRUE(wait_diag([&](const DiagMap & d) {
      return value(d, "imu_stale") == "true" && value(d, "standstill") == "false";
    }));
  std::lock_guard<std::mutex> l(mutex_);
  EXPECT_EQ(value(diag_, "gyro_bias_learned"), "true");
}

TEST_F(SensorBridgeNodeTest, RotationAboveTheGuardIsReportedAndNeverLearned)
{
  PtyPair pty;
  auto params = base_params(pty);
  params.emplace_back("gyro_bias_dwell_s", 0.2);
  params.emplace_back("gyro_bias_window_s", 0.4);
  start(params);
  std::this_thread::sleep_for(300ms);
  pty.write_all("READY,UAMC,1,SENSORS\n");
  stand_still(pty, 1'200, {1, 0, 30});  // 0.033 rad/s about z with the encoder at zero
  ASSERT_TRUE(wait_diag([&](const DiagMap & d) {
      return value(d, "gyro_bias_guard_rejections") != "0" &&
      value(d, "gyro_bias_guard_rejections") != "<missing>";
    }));
  std::lock_guard<std::mutex> l(mutex_);
  EXPECT_EQ(value(diag_, "gyro_bias_learned"), "false");
  EXPECT_EQ(value(diag_, "gyro_bias_windows_learned"), "0");
  EXPECT_NEAR(imu_.back().angular_velocity.z, 30.0 / 900.0, 1e-12);
}

TEST_F(SensorBridgeNodeTest, DisabledLearningPublishesRawAndReportsOk)
{
  PtyPair pty;
  auto params = base_params(pty);
  params.emplace_back("gyro_bias_enabled", false);
  params.emplace_back("gyro_bias_dwell_s", 0.2);
  params.emplace_back("gyro_bias_window_s", 0.4);
  start(params);
  std::this_thread::sleep_for(300ms);
  pty.write_all("READY,UAMC,1,SENSORS\n");
  stand_still(pty, 1'500, {2, -3, 1});
  ASSERT_TRUE(wait_diag([&](const DiagMap & d) {
      return value(d, "gyro_bias_enabled") == "false";
    }));
  std::lock_guard<std::mutex> l(mutex_);
  EXPECT_EQ(status(diag_, "gyro bias").level, DiagnosticStatus::OK);
  EXPECT_NE(status(diag_, "gyro bias").message.find("disabled"), std::string::npos);
  EXPECT_EQ(value(diag_, "gyro_bias_learned"), "false");
  ASSERT_FALSE(imu_.empty());
  EXPECT_NEAR(imu_.back().angular_velocity.x, 2.0 / 900.0, 1e-12);
  EXPECT_NEAR(imu_.back().angular_velocity.y, -3.0 / 900.0, 1e-12);
}

// The car runs the DRIVE firmware, and this node only reads: it must publish its telemetry, with
// a banner or without one, and never write a byte (the firmware then holds neutral through its
// 300 ms watchdog, since nothing ever commands it).
TEST_F(SensorBridgeNodeTest, ReadsDriveFirmwareAfterItsBannerAndNeverWrites)
{
  PtyPair pty;
  start(base_params(pty));
  std::this_thread::sleep_for(300ms);
  pty.write_all("READY,UAMC,2,DRIVE\n");
  send_imu(pty, 16, 1, 1'000'000);
  ASSERT_TRUE(wait_for([&] {return imu_.size() >= 5;}));
  ASSERT_TRUE(wait_diag([&](const auto & d) {return value(d, "firmware") == "DRIVE";}));
  {
    std::lock_guard<std::mutex> l(mutex_);
    EXPECT_EQ(value(diag_, "refused"), "false");
    EXPECT_EQ(value(diag_, "refused_frames"), "0");
  }
  std::this_thread::sleep_for(300ms);
  char byte = 0;
  EXPECT_EQ(::read(pty.master_fd(), &byte, 1), -1) << "the bridge wrote to the port";
  EXPECT_EQ(errno, EAGAIN);
}

TEST_F(SensorBridgeNodeTest, ReadsDriveFirmwareWithoutAnyBannerAndNeverWrites)
{
  // Opening the port does not reset the board, so the banner may never come. The bridge sends
  // no query, so it does not get one either.
  PtyPair pty;
  start(base_params(pty));
  std::this_thread::sleep_for(300ms);
  send_imu(pty, 20, 1, 1'000'000);
  ASSERT_TRUE(wait_for([&] {return imu_.size() >= 5;}));
  std::this_thread::sleep_for(300ms);
  char byte = 0;
  EXPECT_EQ(::read(pty.master_fd(), &byte, 1), -1) << "the bridge wrote to the port";
  EXPECT_EQ(errno, EAGAIN);
  std::lock_guard<std::mutex> l(mutex_);
  EXPECT_FALSE(imu_.empty());
}

TEST_F(SensorBridgeNodeTest, MidStreamSensorsBannerRebaselinesClock)
{
  PtyPair pty;
  start(base_params(pty));
  std::this_thread::sleep_for(300ms);
  pty.write_all("READY,UAMC,1,SENSORS\n");
  send_imu(pty, 16, 1, 90'000'000);
  ASSERT_TRUE(wait_for([&] {return imu_.size() >= 7;}));
  size_t before = 0;
  {
    std::lock_guard<std::mutex> l(mutex_);
    before = imu_.size();
  }

  // The banner restarts the clock estimate. The ESP32 time keeps counting upwards (no
  // backwards clock to trigger a mapper reset on its own), but 500 ms of host time pass for
  // 20 ms of ESP32 time. Without the banner reset the old, smaller offset would stay the
  // window minimum and stamps would lag the receipt time by about 500 ms.
  pty.write_all("READY,UAMC,1,SENSORS\n");
  std::this_thread::sleep_for(500ms);
  send_imu(pty, 16, 0, 90'000'000 + 16 * 20'000 + 20'000);
  ASSERT_TRUE(wait_for([&] {return imu_.size() >= before + 7;}));
  std::lock_guard<std::mutex> l(mutex_);
  for (size_t i = before; i < imu_.size(); ++i) {
    const auto lead = imu_receipt_[i] - rclcpp::Time(imu_[i].header.stamp);
    EXPECT_GE(lead.nanoseconds(), 0) << i;
    EXPECT_LT(lead.nanoseconds(), 200'000'000) << i;
  }
}

TEST_F(SensorBridgeNodeTest, SilentPortIsReportedStaleThenRecovers)
{
  PtyPair pty;
  start(base_params(pty));
  ASSERT_TRUE(
    wait_diag(
      [&](const auto & d) {
        return status(d, "link").level == DiagnosticStatus::ERROR &&
        value(d, "serial_connected") == "true" && value(d, "imu_receipt_age_s") == "never";
      }));
  {
    std::lock_guard<std::mutex> l(mutex_);
    EXPECT_NE(status(diag_, "link").message.find("No telemetry"), std::string::npos);
    EXPECT_EQ(value(diag_, "imu_stale"), "true");
  }

  // Keep streaming through at least one diagnostics tick.
  send_imu(pty, 100, 1, 1'000'000);
  std::lock_guard<std::mutex> l(mutex_);
  EXPECT_TRUE(saw_imu_ok_);
}

TEST_F(SensorBridgeNodeTest, InvalidImuFramesDoNotKeepTheStreamFresh)
{
  PtyPair pty;
  start(base_params(pty));
  std::this_thread::sleep_for(300ms);
  pty.write_all("READY,UAMC,1,SENSORS\n");
  // The BNO055 left sensor mode: frames keep arriving at 50 Hz with valid=0, so nothing is
  // published to /imu/data_raw and the diagnostics must say so.
  for (int i = 0; i < 100; ++i) {
    pty.write_all(
      frame("I1," + std::to_string(i) + "," + std::to_string(1'000'000 + 20'000 * i) +
      ",0,0,0,0,0,0,0"));
    std::this_thread::sleep_for(20ms);
  }
  ASSERT_TRUE(
    wait_diag(
      [&](const auto & d) {
        return status(d, "imu").level == DiagnosticStatus::ERROR &&
        value(d, "imu_stale") == "true" && value(d, "imu_accepted") != "0";
      }));
  std::lock_guard<std::mutex> l(mutex_);
  EXPECT_TRUE(imu_.empty());
  EXPECT_EQ(value(diag_, "imu_published"), "0");
  EXPECT_FALSE(saw_imu_ok_);
}

TEST_F(SensorBridgeNodeTest, UnstampableSamplesAreSkippedAndCountedWithoutCrashing)
{
  PtyPair pty;
  // Simulated time with no /clock: now() is 0, so "now - age" would precede the ROS epoch.
  start(base_params(pty), true);
  std::this_thread::sleep_for(300ms);
  pty.write_all("READY,UAMC,1,SENSORS\n");
  send_imu(pty, 16, 1, 1'000'000);
  ASSERT_TRUE(wait_for([&] {return node_->unstamped_samples() >= 7;}));
  std::lock_guard<std::mutex> l(mutex_);
  EXPECT_TRUE(imu_.empty());  // skipped, not clamped to a fake stamp
}

TEST_F(SensorBridgeNodeTest, MissingDeviceIsReportedWithoutCrashing)
{
  start({rclcpp::Parameter("serial_device", "/nonexistent/ttyUSB-uamc"),
      rclcpp::Parameter("reopen_interval_ms", 100)});
  ASSERT_TRUE(
    wait_diag(
      [&](const auto & d) {
        return value(d, "serial_connected") == "false" &&
        status(d, "link").level == DiagnosticStatus::ERROR && value(d, "serial_error") != "";
      }));
}

}  // namespace
