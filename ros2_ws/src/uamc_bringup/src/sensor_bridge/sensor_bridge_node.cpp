#include "sensor_bridge_node.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"

#include "serial_transport.hpp"

namespace uamc::sensor_bridge
{
namespace
{

using namespace std::chrono_literals;
using diagnostic_msgs::msg::DiagnosticStatus;
using diagnostic_msgs::msg::KeyValue;
using physical_adapter::PosixSerialPort;
using physical_adapter::ReadStatus;
using physical_adapter::SerialPort;

// Axes the wheel odometer cannot observe get a variance this large so a
// fusion filter ignores them.
constexpr double kUnusedVariance = 1.0e6;

int64_t steady_now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::array<double, 3> triple(const std::vector<double> & values, const char * name)
{
  if (values.size() != 3) {
    throw std::invalid_argument(std::string(name) + " must have exactly 3 values");
  }
  return {values[0], values[1], values[2]};
}

const char * firmware_name(FirmwareKind kind)
{
  switch (kind) {
    case FirmwareKind::Sensors: return "SENSORS";
    case FirmwareKind::LegacyPwm: return "LEGACY_PWM";
    case FirmwareKind::PwmAttachFault: return "PWM_ATTACH_FAULT";
    case FirmwareKind::Unknown: break;
  }
  return "unknown";
}

}  // namespace

SensorBridgeNode::SensorBridgeNode(const rclcpp::NodeOptions & options)
: Node("sensor_bridge", options)
{
  config_.serial_device = declare_parameter<std::string>("serial_device", "");
  config_.serial_baud = static_cast<int>(declare_parameter<int64_t>("serial_baud", 115200));
  config_.imu_frame_id = declare_parameter<std::string>("imu_frame_id", "imu_link");
  config_.base_frame_id = declare_parameter<std::string>("base_frame_id", "base_link");
  config_.wheel_forward_sign =
    static_cast<int>(declare_parameter<int64_t>("wheel_forward_sign", -1));
  config_.wheel_m_per_count = declare_parameter<double>("wheel_m_per_count", 1.4551e-5);
  config_.wheel_counts_per_turn =
    static_cast<int>(declare_parameter<int64_t>("wheel_counts_per_turn", 4096));
  config_.gyro_noise_sigma_rad_s = triple(
    declare_parameter<std::vector<double>>(
      "gyro_noise_sigma_rad_s", {0.0013, 0.0015, 0.0011}), "gyro_noise_sigma_rad_s");
  config_.accel_noise_sigma_m_s2 = triple(
    declare_parameter<std::vector<double>>(
      "accel_noise_sigma_m_s2", {0.014, 0.020, 0.023}), "accel_noise_sigma_m_s2");
  config_.wheel_speed_sigma_mps = declare_parameter<double>("wheel_speed_sigma_mps", 0.01);
  config_.wheel_speed_relative_sigma =
    declare_parameter<double>("wheel_speed_relative_sigma", 0.03);
  config_.stale_timeout_ms = declare_parameter<int64_t>("stale_timeout_ms", 500);
  config_.max_line_bytes = declare_parameter<int64_t>("max_line_bytes", 128);
  const int64_t reopen_ms = declare_parameter<int64_t>("reopen_interval_ms", 1000);
  if (reopen_ms <= 0 || reopen_ms > 60000) {
    throw std::invalid_argument("reopen_interval_ms must be in (0, 60000]");
  }
  reopen_interval_ = std::chrono::milliseconds(reopen_ms);
  // Range-checks every value (throws std::invalid_argument).
  core_ = std::make_unique<SensorBridgeCore>(config_);

  imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data_raw", rclcpp::SensorDataQoS());
  twist_pub_ = create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
    "/wheel/twist", rclcpp::SensorDataQoS());
  encoder_pub_ = create_publisher<uamc_interfaces::msg::WheelEncoder>(
    "/wheel/encoder", rclcpp::SensorDataQoS());
  diagnostics_pub_ =
    create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", rclcpp::QoS(10));
  previous_diag_ns_ = steady_now_ns();
  diagnostics_timer_ = create_wall_timer(1s, [this]() {publish_diagnostics();});

  reader_ = std::thread([this]() {reader_loop();});
}

SensorBridgeNode::~SensorBridgeNode()
{
  shutdown();
}

void SensorBridgeNode::shutdown()
{
  stop_ = true;
  if (diagnostics_timer_) {
    diagnostics_timer_->cancel();
  }
  if (reader_.joinable()) {
    reader_.join();
  }
}

void SensorBridgeNode::sleep_unless_stopped(std::chrono::milliseconds duration)
{
  const auto deadline = std::chrono::steady_clock::now() + duration;
  while (!stop_ && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(20ms);
  }
}

void SensorBridgeNode::reader_loop()
{
  while (!stop_) {
    std::string error;
    auto port = PosixSerialPort::open(config_.serial_device, config_.serial_baud, error);
    if (!port) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        last_error_ = error;
      }
      sleep_unless_stopped(reopen_interval_);
      continue;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      core_->on_link_up();
      last_error_.clear();
    }
    RCLCPP_INFO(get_logger(), "Opened %s", config_.serial_device.c_str());
    error = read_port(*port);
    port.reset();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      core_->on_link_down();
      last_error_ = error;
    }
    if (!stop_) {
      RCLCPP_WARN(
        get_logger(), "Serial link to %s lost (%s); retrying in %ld ms",
        config_.serial_device.c_str(), error.c_str(), static_cast<long>(reopen_interval_.count()));
      sleep_unless_stopped(reopen_interval_);
    }
  }
}

std::string SensorBridgeNode::read_port(SerialPort & port)
{
  std::string chunk;
  while (!stop_) {
    const auto result = port.read_byte(100ms);
    switch (result.status) {
      case ReadStatus::Timeout:
        continue;
      case ReadStatus::Eof:
        return "end of file (device disconnected)";
      case ReadStatus::Error:
        return result.error.empty() ? "read error" : result.error;
      case ReadStatus::Ok:
        break;
    }
    chunk.push_back(static_cast<char>(result.byte));
    // Receipt time is taken when the line's last byte arrives.
    if (result.byte == '\n' || chunk.size() >= 4096) {
      process(chunk, steady_now_ns());
      chunk.clear();
    }
  }
  return "stopped";
}

void SensorBridgeNode::process(const std::string & bytes, int64_t receipt_ns)
{
  BridgeOutput out;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    out = core_->feed(bytes, receipt_ns);
  }
  for (const auto & message : out.errors) {
    RCLCPP_ERROR(get_logger(), "%s", message.c_str());
  }
  publish(out);
}

rclcpp::Time SensorBridgeNode::to_ros_time(int64_t mapped_steady_ns) const
{
  // ROS stamp = now - (host steady now - mapped sample time on the steady clock).
  const int64_t ros_now = now().nanoseconds();
  const int64_t age = steady_now_ns() - mapped_steady_ns;
  return rclcpp::Time(ros_now - age, RCL_ROS_TIME);
}

void SensorBridgeNode::publish(const BridgeOutput & out)
{
  for (const auto & s : out.imu) {
    sensor_msgs::msg::Imu msg;
    msg.header.stamp = to_ros_time(s.stamp_steady_ns);
    msg.header.frame_id = config_.imu_frame_id;
    // The BNO055 stream carries no orientation: -1 marks it as unused.
    msg.orientation_covariance[0] = -1.0;
    msg.angular_velocity.x = s.gyro_rad_s[0];
    msg.angular_velocity.y = s.gyro_rad_s[1];
    msg.angular_velocity.z = s.gyro_rad_s[2];
    msg.linear_acceleration.x = s.accel_m_s2[0];
    msg.linear_acceleration.y = s.accel_m_s2[1];
    msg.linear_acceleration.z = s.accel_m_s2[2];
    for (size_t i = 0; i < 3; ++i) {
      msg.angular_velocity_covariance[i * 4] =
        config_.gyro_noise_sigma_rad_s[i] * config_.gyro_noise_sigma_rad_s[i];
      msg.linear_acceleration_covariance[i * 4] =
        config_.accel_noise_sigma_m_s2[i] * config_.accel_noise_sigma_m_s2[i];
    }
    imu_pub_->publish(msg);
  }
  for (const auto & s : out.encoder) {
    uamc_interfaces::msg::WheelEncoder msg;
    msg.header.stamp = to_ros_time(s.stamp_steady_ns);
    msg.header.frame_id = config_.base_frame_id;
    msg.sequence = s.sequence;
    msg.state = std::string(1, s.state);
    msg.magnet_status = s.magnet_status;
    msg.raw_counts = s.raw_counts;
    msg.delta_counts = s.delta_counts;
    msg.delta_valid = s.delta_valid;
    msg.rate_valid = s.rate_valid;
    msg.shaft_rad_s = s.shaft_rad_s;
    msg.sequence_gaps = s.sequence_gaps;
    encoder_pub_->publish(msg);
  }
  for (const auto & s : out.twist) {
    geometry_msgs::msg::TwistWithCovarianceStamped msg;
    msg.header.stamp = to_ros_time(s.stamp_steady_ns);
    msg.header.frame_id = config_.base_frame_id;
    msg.twist.twist.linear.x = s.linear_x_mps;
    for (size_t i = 0; i < 6; ++i) {
      msg.twist.covariance[i * 7] = kUnusedVariance;
    }
    msg.twist.covariance[0] = s.variance_x;
    twist_pub_->publish(msg);
  }
}

void SensorBridgeNode::publish_diagnostics()
{
  BridgeSnapshot snap;
  std::string error;
  bool imu_stale = true;
  bool wheel_stale = true;
  const int64_t now_ns = steady_now_ns();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    snap = core_->snapshot();
    error = last_error_;
    imu_stale = core_->stream_stale(snap.imu, now_ns);
    wheel_stale = core_->stream_stale(snap.wheel, now_ns);
  }
  const double dt = std::max(1e-3, static_cast<double>(now_ns - previous_diag_ns_) * 1e-9);
  const double imu_rate = static_cast<double>(snap.imu.accepted - previous_imu_accepted_) / dt;
  const double wheel_rate =
    static_cast<double>(snap.wheel.accepted - previous_wheel_accepted_) / dt;
  previous_diag_ns_ = now_ns;
  previous_imu_accepted_ = snap.imu.accepted;
  previous_wheel_accepted_ = snap.wheel.accepted;

  DiagnosticStatus status;
  status.name = "sensor_bridge";
  status.hardware_id = config_.serial_device;
  if (snap.refused) {
    status.level = DiagnosticStatus::ERROR;
    status.message = std::string("Refused: ESP32 firmware is ") + firmware_name(snap.firmware) +
      ", sensors-only firmware required";
  } else if (!snap.link_up) {
    status.level = DiagnosticStatus::ERROR;
    status.message = "Serial port not connected";
  } else if (imu_stale && wheel_stale) {
    status.level = DiagnosticStatus::ERROR;
    status.message = "Stale: no telemetry";
  } else if (imu_stale || wheel_stale) {
    status.level = DiagnosticStatus::WARN;
    status.message = imu_stale ? "IMU stream stale" : "Wheel stream stale";
  } else {
    status.level = DiagnosticStatus::OK;
    status.message = "OK";
  }

  auto add = [&status](const std::string & key, const std::string & value) {
      KeyValue kv;
      kv.key = key;
      kv.value = value;
      status.values.push_back(kv);
    };
  auto age = [now_ns](const StreamStats & s) {
      return s.last_receipt_ns < 0 ?
             std::string("never") :
             std::to_string(static_cast<double>(now_ns - s.last_receipt_ns) * 1e-9);
    };
  add("serial_connected", snap.link_up ? "true" : "false");
  add("serial_error", error);
  add("firmware", firmware_name(snap.firmware));
  add("refused", snap.refused ? "true" : "false");
  add("clock_mapper_ready", snap.mapper_ready ? "true" : "false");
  add("imu_age_s", age(snap.imu));
  add("wheel_age_s", age(snap.wheel));
  add("imu_stale", imu_stale ? "true" : "false");
  add("wheel_stale", wheel_stale ? "true" : "false");
  add("imu_rate_hz", std::to_string(imu_rate));
  add("wheel_rate_hz", std::to_string(wheel_rate));
  add("imu_published", std::to_string(snap.imu.published));
  add("wheel_published", std::to_string(snap.wheel.published));
  add("imu_sequence_gaps", std::to_string(snap.imu.sequence_gaps));
  add("wheel_sequence_gaps", std::to_string(snap.wheel.sequence_gaps));
  add("imu_missing_frames", std::to_string(snap.imu.missing_frames));
  add("wheel_missing_frames", std::to_string(snap.wheel.missing_frames));
  add("crc_rejects", std::to_string(snap.crc_rejects));
  add("other_rejects", std::to_string(snap.other_rejects));
  add("overlong_lines", std::to_string(snap.overlong_lines));
  add("banners", std::to_string(snap.banners));
  add("refused_frames", std::to_string(snap.refused_frames));

  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = now();
  array.status.push_back(status);
  diagnostics_pub_->publish(array);
}

}  // namespace uamc::sensor_bridge
