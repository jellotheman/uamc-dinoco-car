#include "sensor_bridge_node.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"

#include "serial_transport.hpp"

namespace uamc::sensor_bridge
{
namespace
{

using namespace std::chrono_literals;
using diagnostic_msgs::msg::DiagnosticStatus;
using physical_adapter::PosixSerialPort;
using physical_adapter::ReadStatus;
using physical_adapter::SerialPort;

// Axes the wheel odometer cannot observe (everything but forward and sideways speed) get a
// variance this large so a fusion filter ignores them.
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

template<typename T>
T SensorBridgeNode::require(const std::string & name)
{
  try {
    return declare_parameter<T>(name);
  } catch (const std::exception & error) {
    throw std::invalid_argument(
            "required parameter '" + name + "' is missing or has the wrong type (" +
            error.what() + ")");
  }
}

SensorBridgeNode::SensorBridgeNode(const rclcpp::NodeOptions & options)
: Node("sensor_bridge", options),
  updater_(this),
  link_task_("link", [this](diagnostic_updater::DiagnosticStatusWrapper & stat) {report_link(stat);}),
  imu_task_("imu", [this](diagnostic_updater::DiagnosticStatusWrapper & stat) {
      report_stream(stat, true);
    }),
  wheel_task_("wheel", [this](diagnostic_updater::DiagnosticStatusWrapper & stat) {
      report_stream(stat, false);
    }),
  gyro_bias_task_(
    "gyro bias", [this](diagnostic_updater::DiagnosticStatusWrapper & stat) {
      report_gyro_bias(stat);
    })
{
  // The physical profile (through the launch's session snapshot) is the single source of
  // every value below: only the frame ids have defaults.
  config_.serial_device = require<std::string>("serial_device");
  config_.serial_baud = static_cast<int>(require<int64_t>("serial_baud"));
  config_.imu_frame_id = declare_parameter<std::string>("imu_frame_id", "imu_link");
  config_.base_frame_id = declare_parameter<std::string>("base_frame_id", "base_link");
  config_.wheel_forward_sign = static_cast<int>(require<int64_t>("wheel_forward_sign"));
  config_.wheel_m_per_count = require<double>("wheel_m_per_count");
  config_.gyro_noise_sigma_rad_s =
    triple(require<std::vector<double>>("gyro_noise_sigma_rad_s"), "gyro_noise_sigma_rad_s");
  config_.gyro_scale = triple(require<std::vector<double>>("gyro_scale"), "gyro_scale");
  config_.accel_noise_sigma_m_s2 =
    triple(require<std::vector<double>>("accel_noise_sigma_m_s2"), "accel_noise_sigma_m_s2");
  config_.wheel_speed_sigma_mps = require<double>("wheel_speed_sigma_mps");
  config_.wheel_speed_relative_sigma = require<double>("wheel_speed_relative_sigma");
  config_.wheel_lateral_sigma_mps = require<double>("wheel_lateral_sigma_mps");
  config_.stale_timeout_ms = require<int64_t>("stale_timeout_ms");
  config_.max_line_bytes = require<int64_t>("max_line_bytes");
  config_.settle_ms = require<int64_t>("settle_ms");
  config_.gyro_bias_enabled = require<bool>("gyro_bias_enabled");
  config_.gyro_bias_dwell_s = require<double>("gyro_bias_dwell_s");
  config_.gyro_bias_window_s = require<double>("gyro_bias_window_s");
  config_.gyro_bias_rotation_guard_rad_s = require<double>("gyro_bias_rotation_guard_rad_s");
  config_.gyro_bias_blend = require<double>("gyro_bias_blend");
  config_.gyro_bias_standstill_max_delta_counts =
    require<int64_t>("gyro_bias_standstill_max_delta_counts");
  config_.gyro_bias_standstill_max_net_counts =
    require<int64_t>("gyro_bias_standstill_max_net_counts");
  config_.gyro_bias_max_wheel_gap_s = require<double>("gyro_bias_max_wheel_gap_s");
  const int64_t reopen_ms = require<int64_t>("reopen_interval_ms");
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

  // A stream publishing slower than one sample per stale timeout is as good as stale.
  min_rate_hz_ = 1000.0 / static_cast<double>(config_.stale_timeout_ms);
  const diagnostic_updater::FrequencyStatusParam rate(&min_rate_hz_, &max_rate_hz_);
  updater_.setHardwareID(config_.serial_device);
  updater_.add(link_task_);
  imu_topic_ = std::make_unique<diagnostic_updater::HeaderlessTopicDiagnostic>(
    "imu", updater_, rate);
  imu_topic_->addTask(&imu_task_);
  wheel_topic_ = std::make_unique<diagnostic_updater::HeaderlessTopicDiagnostic>(
    "wheel", updater_, rate);
  wheel_topic_->addTask(&wheel_task_);
  updater_.add(gyro_bias_task_);

  reader_ = std::thread([this]() {reader_loop();});
}

SensorBridgeNode::~SensorBridgeNode()
{
  shutdown();
}

void SensorBridgeNode::shutdown()
{
  stop_ = true;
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
  // Nothing may escape this thread: an exception here would std::terminate the node.
  while (!stop_) {
    try {
      run_link();
    } catch (const std::exception & error) {
      report_reader_failure(error.what());
    } catch (...) {
      report_reader_failure("unknown exception");
    }
  }
}

void SensorBridgeNode::report_reader_failure(const std::string & what)
{
  try {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      core_->on_link_down();
      last_error_ = "reader thread error: " + what;
    }
    RCLCPP_ERROR(get_logger(), "Reader thread error: %s; reopening the port", what.c_str());
  } catch (...) {
    // Reporting must not escape either; the retry sleep below still applies.
  }
  sleep_unless_stopped(reopen_interval_);
}

void SensorBridgeNode::run_link()
{
  std::string error;
  auto port = PosixSerialPort::open(config_.serial_device, config_.serial_baud, error);
  if (!port) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      last_error_ = error;
    }
    sleep_unless_stopped(reopen_interval_);
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    port->discard_input();
    core_->on_link_up(steady_now_ns());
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

std::optional<rclcpp::Time> SensorBridgeNode::to_ros_time(int64_t mapped_steady_ns) const
{
  // ROS stamp = now - (host steady now - mapped sample time on the steady clock).
  const int64_t ros_now = now().nanoseconds();
  const int64_t age = steady_now_ns() - mapped_steady_ns;
  if (age < 0 || age > ros_now) {
    return std::nullopt;  // never invent a stamp: skip the sample instead
  }
  return rclcpp::Time(ros_now - age, RCL_ROS_TIME);
}

void SensorBridgeNode::publish(const BridgeOutput & out)
{
  for (const auto & s : out.imu) {
    const auto stamp = to_ros_time(s.stamp_steady_ns);
    if (!stamp) {
      ++unstamped_samples_;
      continue;
    }
    sensor_msgs::msg::Imu msg;
    msg.header.stamp = *stamp;
    msg.header.frame_id = config_.imu_frame_id;
    // The BNO055 stream carries no orientation: -1 marks it as unused.
    msg.orientation_covariance[0] = -1.0;
    // Already bias-corrected by the core once a bias has been learned.
    msg.angular_velocity.x = s.gyro_rad_s[0];
    msg.angular_velocity.y = s.gyro_rad_s[1];
    msg.angular_velocity.z = s.gyro_rad_s[2];
    msg.linear_acceleration.x = s.accel_m_s2[0];
    msg.linear_acceleration.y = s.accel_m_s2[1];
    msg.linear_acceleration.z = s.accel_m_s2[2];
    for (size_t i = 0; i < 3; ++i) {
      msg.angular_velocity_covariance[i * 4] =
        std::pow(config_.gyro_scale[i] * config_.gyro_noise_sigma_rad_s[i], 2);
      msg.linear_acceleration_covariance[i * 4] =
        config_.accel_noise_sigma_m_s2[i] * config_.accel_noise_sigma_m_s2[i];
    }
    imu_pub_->publish(msg);
    imu_topic_->tick();
  }
  for (const auto & s : out.encoder) {
    const auto stamp = to_ros_time(s.stamp_steady_ns);
    if (!stamp) {
      ++unstamped_samples_;
      continue;
    }
    uamc_interfaces::msg::WheelEncoder msg;
    msg.header.stamp = *stamp;
    msg.header.frame_id = config_.base_frame_id;
    msg.sequence = s.sequence;
    msg.state = static_cast<uint8_t>(s.state);
    msg.magnet_status_valid = s.magnet_status_valid;
    msg.magnet_status = static_cast<uint8_t>(s.magnet_status);
    msg.raw_counts_valid = s.raw_counts_valid;
    msg.raw_counts = static_cast<uint16_t>(s.raw_counts);
    msg.delta_valid = s.delta_valid;
    msg.delta_counts = s.delta_counts;
    msg.rate_valid = s.rate_valid;
    msg.shaft_rad_s = s.shaft_rad_s;
    encoder_pub_->publish(msg);
    wheel_topic_->tick();
  }
  for (const auto & s : out.twist) {
    const auto stamp = to_ros_time(s.stamp_steady_ns);
    if (!stamp) {
      ++unstamped_samples_;
      continue;
    }
    geometry_msgs::msg::TwistWithCovarianceStamped msg;
    msg.header.stamp = *stamp;
    msg.header.frame_id = config_.base_frame_id;
    msg.twist.twist.linear.x = s.linear_x_mps;
    for (size_t i = 0; i < 6; ++i) {
      msg.twist.covariance[i * 7] = kUnusedVariance;
    }
    msg.twist.covariance[0] = s.variance_x;
    // Rolling wheels have no sideways speed: vy = 0, the non-holonomic measurement that keeps
    // the filter's sideways state (and with it pose y) from diffusing.
    msg.twist.twist.linear.y = 0.0;
    msg.twist.covariance[7] = s.variance_y;
    twist_pub_->publish(msg);
  }
}

void SensorBridgeNode::report_link(diagnostic_updater::DiagnosticStatusWrapper & stat)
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
  if (snap.refused) {
    stat.summary(
      DiagnosticStatus::ERROR,
      std::string("Refused: ESP32 firmware is ") + firmware_name(snap.firmware) +
      ", sensors-only firmware required");
  } else if (!snap.link_up) {
    stat.summary(DiagnosticStatus::ERROR, "Serial port not connected");
  } else if (imu_stale && wheel_stale) {
    stat.summary(DiagnosticStatus::ERROR, "No telemetry published");
  } else {
    stat.summary(DiagnosticStatus::OK, "Link up");
  }
  stat.add("serial_connected", snap.link_up ? "true" : "false");
  stat.add("serial_error", error);
  stat.add("firmware", firmware_name(snap.firmware));
  stat.add("refused", snap.refused ? "true" : "false");
  stat.add("clock_mapper_ready", snap.mapper_ready ? "true" : "false");
  stat.add("crc_rejects", snap.crc_rejects);
  stat.add("other_rejects", snap.other_rejects);
  stat.add("overlong_lines", snap.overlong_lines);
  stat.add("banners", snap.banners);
  stat.add("refused_frames", snap.refused_frames);
  stat.add("settle_discarded", snap.settle_discarded);
  stat.add("resyncs", snap.resyncs);
  stat.add("unstamped_samples", unstamped_samples_.load());
}

void SensorBridgeNode::report_gyro_bias(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  GyroBiasStatus bias;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const BridgeSnapshot snap = core_->snapshot();
    bias = snap.gyro_bias;
    // The core updates standstill on IMU samples only: with the IMU silent it would keep its
    // last value, so report it only while that stream is fresh.
    if (core_->stream_stale(snap.imu, steady_now_ns())) {
      bias.standstill = false;
    }
  }
  if (!bias.enabled) {
    stat.summary(DiagnosticStatus::OK, "gyro bias learning disabled; angular velocity is raw");
  } else if (!bias.learned) {
    stat.summary(
      DiagnosticStatus::WARN, "gyro bias not learned; angular velocity is uncorrected");
  } else {
    stat.summary(DiagnosticStatus::OK, "gyro bias learned and subtracted");
  }
  // Sensor axes, raw sensor units (before the gyro scale):
  // raw = published angular velocity / gyro_scale + bias.
  const auto fixed = [](double v) {
      char text[32];
      std::snprintf(text, sizeof(text), "%.7f", v);
      return std::string(text);
    };
  stat.add("gyro_bias_enabled", bias.enabled ? "true" : "false");
  stat.add("gyro_bias_learned", bias.learned ? "true" : "false");
  stat.add("gyro_bias_x_rad_s", fixed(bias.bias_rad_s[0]));
  stat.add("gyro_bias_y_rad_s", fixed(bias.bias_rad_s[1]));
  stat.add("gyro_bias_z_rad_s", fixed(bias.bias_rad_s[2]));
  stat.add("standstill", bias.standstill ? "true" : "false");
  stat.add("gyro_bias_windows_learned", bias.windows_learned);
  stat.add("gyro_bias_guard_rejections", bias.guard_rejections);
}

void SensorBridgeNode::report_stream(diagnostic_updater::DiagnosticStatusWrapper & stat, bool imu)
{
  StreamStats stream;
  bool stale = true;
  const int64_t now_ns = steady_now_ns();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const BridgeSnapshot snap = core_->snapshot();
    stream = imu ? snap.imu : snap.wheel;
    stale = core_->stream_stale(stream, now_ns);
  }
  const std::string prefix = imu ? "imu" : "wheel";
  if (stale) {
    stat.summary(DiagnosticStatus::ERROR, prefix + " stream stale (no sample published)");
  } else {
    stat.summary(DiagnosticStatus::OK, prefix + " stream fresh");
  }
  // Receipt age is host-side (steady clock when the frame arrived), not the sample's own age.
  stat.add(
    prefix + "_receipt_age_s",
    stream.last_published_receipt_ns < 0 ?
    std::string("never") :
    std::to_string(static_cast<double>(now_ns - stream.last_published_receipt_ns) * 1e-9));
  stat.add(prefix + "_stale", stale ? "true" : "false");
  stat.add(prefix + "_accepted", stream.accepted);
  stat.add(prefix + "_published", stream.published);
  stat.add(prefix + "_sequence_gaps", stream.sequence_gaps);
  stat.add(prefix + "_missing_frames", stream.missing_frames);
}

}  // namespace uamc::sensor_bridge
