// End-to-end tests: a real PTY stands in for the ESP32, the real node runs in
// process and the test subscribes to its topics.
#include <gtest/gtest.h>

#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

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
#include "sensor_bridge_node.hpp"

using namespace std::chrono_literals;
using uamc::sensor_bridge::SensorBridgeNode;

namespace
{

std::string frame(const std::string & payload)
{
  char crc[8];
  std::snprintf(crc, sizeof(crc), ",%04X\n", uamc::physical_adapter::crc16_ccitt_false(payload));
  return payload + crc;
}

class PtyPair
{
public:
  PtyPair()
  {
    char name[256] = {};
    int slave = -1;
    if (::openpty(&master_, &slave, name, nullptr, nullptr) != 0) {
      throw std::runtime_error("openpty failed");
    }
    struct termios tio {};
    if (::tcgetattr(slave, &tio) == 0) {
      ::cfmakeraw(&tio);
      ::tcsetattr(slave, TCSANOW, &tio);
    }
    ::close(slave);
    path_ = name;
  }
  ~PtyPair() {::close(master_);}
  PtyPair(const PtyPair &) = delete;
  PtyPair & operator=(const PtyPair &) = delete;

  const std::string & path() const {return path_;}

  void write(const std::string & text)
  {
    size_t off = 0;
    while (off < text.size()) {
      const ssize_t n = ::write(master_, text.data() + off, text.size() - off);
      if (n > 0) {
        off += static_cast<size_t>(n);
      } else {
        std::this_thread::sleep_for(1ms);
      }
    }
  }

private:
  int master_{-1};
  std::string path_;
};

class SensorBridgeNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void start(std::vector<rclcpp::Parameter> params)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(std::move(params));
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
        if (!m->status.empty()) {
          last_diag_ = m->status[0];
          have_diag_ = true;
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
      rclcpp::Parameter("serial_device", pty.path()),
      rclcpp::Parameter("stale_timeout_ms", 300),
      rclcpp::Parameter("reopen_interval_ms", 100),
    };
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

  // Wait for a diagnostic published after this call whose level/value match.
  bool wait_diag(std::function<bool(const diagnostic_msgs::msg::DiagnosticStatus &)> pred)
  {
    {
      std::lock_guard<std::mutex> l(mutex_);
      have_diag_ = false;
    }
    const auto deadline = std::chrono::steady_clock::now() + 6000ms;
    while (std::chrono::steady_clock::now() < deadline) {
      {
        std::lock_guard<std::mutex> l(mutex_);
        if (have_diag_ && pred(last_diag_)) {
          return true;
        }
        have_diag_ = false;
      }
      std::this_thread::sleep_for(50ms);
    }
    return false;
  }

  static std::string value(const diagnostic_msgs::msg::DiagnosticStatus & s, const std::string & key)
  {
    for (const auto & kv : s.values) {
      if (kv.key == key) {
        return kv.value;
      }
    }
    return "<missing>";
  }

  // Real-time paced IMU stream at 20 ms cadence from `first_seq`.
  void send_imu(PtyPair & pty, int count, int first_seq, int64_t first_us)
  {
    for (int i = 0; i < count; ++i) {
      pty.write(
        frame(
          "I1," + std::to_string(first_seq + i) + "," + std::to_string(first_us + 20000 * i) +
          ",1,981,-50,200,900,-1800,45"));
      std::this_thread::sleep_for(20ms);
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
  diagnostic_msgs::msg::DiagnosticStatus last_diag_;
  bool have_diag_{false};
};

TEST_F(SensorBridgeNodeTest, RejectsBadParametersAtConstruction)
{
  auto make = [](std::vector<rclcpp::Parameter> params) {
      rclcpp::NodeOptions options;
      options.parameter_overrides(std::move(params));
      SensorBridgeNode node(options);
    };
  EXPECT_THROW(make({}), std::invalid_argument);  // no serial_device
  EXPECT_THROW(
    make({rclcpp::Parameter("serial_device", "/dev/null"),
      rclcpp::Parameter("wheel_forward_sign", 0)}),
    std::invalid_argument);
  EXPECT_THROW(
    make({rclcpp::Parameter("serial_device", "/dev/null"),
      rclcpp::Parameter("gyro_noise_sigma_rad_s", std::vector<double>{0.1, 0.1})}),
    std::invalid_argument);
}

TEST_F(SensorBridgeNodeTest, FramesInProduceCorrectlyStampedMessages)
{
  PtyPair pty;
  start(base_params(pty));
  std::this_thread::sleep_for(300ms);  // let discovery settle

  pty.write("READY,UAMC,1,SENSORS\n");
  pty.write(frame("W1,10,50000,B,32,1000,0"));
  std::this_thread::sleep_for(10ms);
  pty.write(frame("W1,11,60000,V,32,990,-10"));  // -10 counts in 10 ms
  send_imu(pty, 6, 1, 1'000'000);

  ASSERT_TRUE(wait_for([&] {return imu_.size() >= 6 && twist_.size() >= 1 && encoder_.size() >= 2;}));
  std::lock_guard<std::mutex> l(mutex_);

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
  for (size_t i = 1; i < 6; ++i) {
    const auto dt = (rclcpp::Time(imu_[i].header.stamp) - rclcpp::Time(imu_[i - 1].header.stamp));
    // The offset estimate may move by receipt jitter, never by whole periods.
    EXPECT_NEAR(static_cast<double>(dt.nanoseconds()), 20e6, 5e6) << i;
  }
  for (size_t i = 0; i < 6; ++i) {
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
  EXPECT_DOUBLE_EQ(twist.twist.covariance[7], 1.0e6);
  EXPECT_DOUBLE_EQ(twist.twist.covariance[35], 1.0e6);

  EXPECT_EQ(encoder_[0].state, "B");
  EXPECT_FALSE(encoder_[0].rate_valid);
  EXPECT_EQ(encoder_[1].state, "V");
  EXPECT_EQ(encoder_[1].delta_counts, -10);
  EXPECT_TRUE(encoder_[1].rate_valid);
  EXPECT_EQ(encoder_[1].sequence_gaps, 0u);
  EXPECT_NEAR(
    static_cast<double>(
      (rclcpp::Time(encoder_[1].header.stamp) - rclcpp::Time(encoder_[0].header.stamp))
      .nanoseconds()),
    10e6, 5e6);

  // The bridge never publishes motion feedback.
  EXPECT_EQ(probe_->count_publishers("/feedback/motion"), 0u);
}

TEST_F(SensorBridgeNodeTest, LegacyPwmBannerIsRefusedAndReported)
{
  PtyPair pty;
  start(base_params(pty));
  std::this_thread::sleep_for(300ms);
  pty.write("READY,UAMC,1,LEGACY_PWM\n");
  send_imu(pty, 5, 1, 1'000'000);
  std::this_thread::sleep_for(200ms);
  {
    std::lock_guard<std::mutex> l(mutex_);
    EXPECT_TRUE(imu_.empty());
    EXPECT_TRUE(encoder_.empty());
  }
  ASSERT_TRUE(wait_diag([&](const auto & s) {return value(s, "refused") == "true";}));
  EXPECT_EQ(last_diag_.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(value(last_diag_, "firmware"), "LEGACY_PWM");
  EXPECT_EQ(value(last_diag_, "refused_frames"), "5");
}

TEST_F(SensorBridgeNodeTest, MidStreamSensorsBannerRebaselinesClock)
{
  PtyPair pty;
  start(base_params(pty));
  std::this_thread::sleep_for(300ms);
  pty.write("READY,UAMC,1,SENSORS\n");
  send_imu(pty, 3, 1, 90'000'000);  // ESP32 has been up 90 s
  ASSERT_TRUE(wait_for([&] {return imu_.size() >= 3;}));

  // ESP32 resets: new banner, clock and sequence restart at zero.
  pty.write("READY,UAMC,1,SENSORS\n");
  send_imu(pty, 3, 0, 20'000);
  ASSERT_TRUE(wait_for([&] {return imu_.size() >= 6;}));
  std::lock_guard<std::mutex> l(mutex_);
  for (size_t i = 3; i < 6; ++i) {
    const auto lead = imu_receipt_[i] - rclcpp::Time(imu_[i].header.stamp);
    EXPECT_GE(lead.nanoseconds(), 0) << i;
    EXPECT_LT(lead.nanoseconds(), 1'000'000'000) << i;
  }
}

TEST_F(SensorBridgeNodeTest, SilentPortIsReportedStaleThenRecovers)
{
  PtyPair pty;
  start(base_params(pty));
  ASSERT_TRUE(
    wait_diag(
      [&](const auto & s) {
        return s.level == diagnostic_msgs::msg::DiagnosticStatus::ERROR &&
        value(s, "serial_connected") == "true" && value(s, "imu_age_s") == "never";
      }));
  EXPECT_NE(last_diag_.message.find("Stale"), std::string::npos);

  send_imu(pty, 40, 1, 1'000'000);  // keep streaming through one diagnostics tick
  ASSERT_TRUE(wait_diag([&](const auto & s) {
      return s.level == diagnostic_msgs::msg::DiagnosticStatus::WARN ||
      s.level == diagnostic_msgs::msg::DiagnosticStatus::OK;
    }));
}

TEST_F(SensorBridgeNodeTest, MissingDeviceIsReportedWithoutCrashing)
{
  start({rclcpp::Parameter("serial_device", "/nonexistent/ttyUSB-uamc"),
      rclcpp::Parameter("reopen_interval_ms", 100)});
  ASSERT_TRUE(
    wait_diag(
      [&](const auto & s) {
        return value(s, "serial_connected") == "false" &&
        s.level == diagnostic_msgs::msg::DiagnosticStatus::ERROR &&
        value(s, "serial_error") != "";
      }));
}

}  // namespace
