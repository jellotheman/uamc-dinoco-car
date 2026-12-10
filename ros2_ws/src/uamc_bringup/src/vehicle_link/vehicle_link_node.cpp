#include "vehicle_link_node.hpp"

#include <chrono>
#include <stdexcept>
#include <utility>

#include "motion_feedback.hpp"
#include "physical_adapter_settings.hpp"

namespace uamc::vehicle_link
{
namespace
{

using namespace std::chrono_literals;
using physical_adapter::SteadyClock;
using uamc_interfaces::msg::AuthorizedDriveV2;
using uamc_interfaces::msg::BackendStatus;
using uamc_interfaces::msg::MotionFeedback;

// At the stream's 150 lines/s this is about seven seconds of backlog: far more than a healthy
// consumer ever holds, small enough that a stuck one cannot grow without bound.
constexpr size_t kMaxQueuedLines = 1024;
constexpr int64_t kMaxStaleReportPeriodMs = 10000;

int64_t to_ns(SteadyClock::time_point t)
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
}

}  // namespace

TelemetryRelay::TelemetryRelay(sensor_bridge::SensorBridgeEngine & engine, size_t max_queued_lines)
: engine_(engine), max_queued_lines_(max_queued_lines)
{
}

TelemetryRelay::~TelemetryRelay()
{
  stop();
}

void TelemetryRelay::start()
{
  consumer_ = std::thread([this]() {run();});
}

void TelemetryRelay::stop()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  cv_.notify_all();
  if (consumer_.joinable()) {
    consumer_.join();
  }
}

uint64_t TelemetryRelay::dropped_lines() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return dropped_lines_;
}

void TelemetryRelay::on_link_up(SteadyClock::time_point now)
{
  push({Kind::Up, to_ns(now), {}}, false);
}

void TelemetryRelay::on_line(std::string_view line, SteadyClock::time_point receipt)
{
  std::string text(line);
  text.push_back('\n');
  push({Kind::Line, to_ns(receipt), std::move(text)}, true);
}

void TelemetryRelay::on_link_down(const std::string & reason)
{
  push({Kind::Down, 0, reason}, false);
}

void TelemetryRelay::push(Event event, bool droppable)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (droppable) {
      if (queued_lines_ >= max_queued_lines_) {
        ++dropped_lines_;
        return;
      }
      ++queued_lines_;
    }
    queue_.push_back(std::move(event));
  }
  cv_.notify_one();
}

void TelemetryRelay::run()
{
  while (true) {
    Event event;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait(lock, [this]() {return stopping_ || !queue_.empty();});
      if (queue_.empty()) {
        return;  // stopping, and everything queued has been handled
      }
      event = std::move(queue_.front());
      queue_.pop_front();
      if (event.kind == Kind::Line) {
        --queued_lines_;
      }
    }
    try {
      switch (event.kind) {
        case Kind::Up:
          engine_.on_link_up(event.ns);
          break;
        case Kind::Line:
          engine_.feed(event.text, event.ns);
          break;
        case Kind::Down:
          engine_.on_link_down(event.text);
          break;
      }
    } catch (const std::exception & error) {
      // The drive path must not depend on telemetry publishing; the bridge reports itself.
      RCLCPP_ERROR(rclcpp::get_logger("vehicle_link"), "Telemetry relay: %s", error.what());
    }
  }
}

VehicleLinkNode::VehicleLinkNode(const rclcpp::NodeOptions & options)
: Node("vehicle_link", options)
{
  // Declare and validate everything first: a bad value throws before a thread or a port exists.
  sensor_bridge::SensorBridgeConfig bridge = sensor_bridge::declare_sensor_bridge_config(*this);
  // The drive firmware is the expected one here; a SENSORS banner is the wrong firmware.
  bridge.expected_firmware = sensor_bridge::ExpectedFirmware::Drive;
  physical_adapter::PhysicalAdapterSettings adapter = physical_adapter::declare_adapter_settings(
    *this, bridge.serial_device, bridge.serial_baud);
  const int64_t stale_report_period_ms =
    sensor_bridge::require_parameter<int64_t>(*this, "motion_feedback_stale_report_period_ms");
  if (stale_report_period_ms <= 0 || stale_report_period_ms > kMaxStaleReportPeriodMs) {
    throw std::invalid_argument("motion_feedback_stale_report_period_ms must be in (0, 10000]");
  }
  backend_session_id_ = adapter.core.backend_session_id;

  // Range-checks the bridge configuration (throws std::invalid_argument).
  engine_ = std::make_unique<sensor_bridge::SensorBridgeEngine>(*this, std::move(bridge));
  feedback_ = create_publisher<MotionFeedback>("/feedback/motion", rclcpp::QoS(5));
  engine_->set_wheel_observer(
    [this](
      const sensor_bridge::WheelEncoderOutput & wheel, const sensor_bridge::WheelTwistOutput * twist,
      const rclcpp::Time & stamp) {
      const MotionFeedbackSample sample = motion_feedback_from_wheel(wheel, twist);
      publish_feedback(stamp, sample.valid, sample.speed_mps, sample.reason);
    });

  relay_ = std::make_unique<TelemetryRelay>(*engine_, kMaxQueuedLines);
  transport_ = std::make_unique<physical_adapter::SerialTransport>(
    std::move(adapter.transport), nullptr, nullptr, relay_.get());
  try {
    relay_->start();
    core_ = std::make_unique<physical_adapter::PhysicalAdapterCore>(
      std::move(adapter.core), std::move(adapter.calibration), *transport_);

    status_ = create_publisher<BackendStatus>(adapter.status_topic, rclcpp::QoS(5));
    commands_ = create_subscription<AuthorizedDriveV2>(
      "/drive/authorized", rclcpp::QoS(1),
      [this](AuthorizedDriveV2::ConstSharedPtr message) {receive(*message);});
    status_timer_ = create_wall_timer(20ms, [this]() {publish_status();});
    stale_timer_ = create_wall_timer(
      std::chrono::milliseconds(stale_report_period_ms), [this]() {report_stale_wheel_stream();});
  } catch (...) {
    // The destructor does not run for a constructor that throws, and the transport's worker and
    // the relay's consumer are already running: end them here, with every member still alive
    // (neutral first, then the port), and let the failure go on.
    shutdown();
    throw;
  }
}

VehicleLinkNode::~VehicleLinkNode()
{
  shutdown();
}

void VehicleLinkNode::shutdown()
{
  if (shut_down_) {
    return;
  }
  shut_down_ = true;
  if (status_timer_) {
    status_timer_->cancel();
  }
  if (stale_timer_) {
    stale_timer_->cancel();
  }
  {
    std::lock_guard<std::mutex> lock(adapter_mutex_);
    if (transport_) {
      transport_->close();  // writes calibrated neutral first
    }
  }
  if (relay_) {
    relay_->stop();
  }
}

int run_until_stopped(const std::shared_ptr<VehicleLinkNode> & node, rclcpp::Executor & executor)
{
  const auto logger = rclcpp::get_logger("vehicle_link");
  int code = 0;
  try {
    executor.spin();
  } catch (const std::exception & error) {
    RCLCPP_FATAL(logger, "Stopping on an unexpected error: %s", error.what());
    code = 1;
  } catch (...) {
    RCLCPP_FATAL(logger, "Stopping on an unexpected error");
    code = 1;
  }
  // Neutral first (the transport writes calibrated neutral as it closes), whatever ended the spin.
  try {
    node->shutdown();
  } catch (...) {
    code = 1;
  }
  return code;
}

void VehicleLinkNode::receive(const AuthorizedDriveV2 & message)
{
  physical_adapter::AuthorizedDriveInput input;
  input.session_id = message.identity.session_id;
  input.arm_id = message.identity.arm_id;
  input.run_id = message.identity.run_id;
  input.backend_session_id = message.backend_session_id;
  input.sequence = message.sequence;
  input.frame_id = message.command.header.frame_id;
  input.stamp_sec = message.command.header.stamp.sec;
  input.stamp_nanosec = message.command.header.stamp.nanosec;
  input.speed_mps = message.command.drive.speed;
  input.steering_angle_rad = message.command.drive.steering_angle;

  std::lock_guard<std::mutex> lock(adapter_mutex_);
  core_->on_authorized_drive(input, now().nanoseconds(), SteadyClock::now());
}

void VehicleLinkNode::publish_status()
{
  const auto ros_now = now();
  physical_adapter::AdapterBackendStatus adapter_status;
  {
    std::lock_guard<std::mutex> lock(adapter_mutex_);
    adapter_status = core_->tick(ros_now.nanoseconds(), SteadyClock::now());
  }

  BackendStatus status;
  status.header.stamp = ros_now;
  status.backend_session_id = adapter_status.backend_session_id;
  status.ready = adapter_status.ready;
  status.reason = adapter_status.reason;
  status_->publish(status);
}

void VehicleLinkNode::publish_feedback(
  const rclcpp::Time & stamp, bool valid, double speed_mps, const std::string & reason)
{
  MotionFeedback message;
  message.header.stamp = stamp;
  message.header.frame_id = "base_link";
  message.backend_session_id = backend_session_id_;
  message.valid = valid;
  message.speed_mps = valid ? speed_mps : 0.0;
  message.reason = reason;
  std::lock_guard<std::mutex> lock(feedback_mutex_);
  feedback_->publish(message);
}

void VehicleLinkNode::report_stale_wheel_stream()
{
  // Samples report themselves; this reports their absence. Stamped now, so the authority can
  // tell the dwell broke at this moment.
  const std::string reason = engine_->wheel_unavailable_reason();
  if (!reason.empty()) {
    publish_feedback(now(), false, 0.0, reason);
  }
}

}  // namespace uamc::vehicle_link
