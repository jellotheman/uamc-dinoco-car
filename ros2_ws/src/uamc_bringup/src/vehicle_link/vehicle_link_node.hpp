#pragma once

#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "uamc_interfaces/msg/authorized_drive_v2.hpp"
#include "uamc_interfaces/msg/backend_status.hpp"
#include "uamc_interfaces/msg/motion_feedback.hpp"

#include "physical_adapter_core.hpp"
#include "sensor_bridge_engine.hpp"
#include "serial_transport.hpp"

namespace uamc::vehicle_link
{

/// Hands the transport's telemetry lines to a consumer thread, so publishing to DDS can never
/// delay a drive write on the transport's worker thread. The queue is bounded: when the
/// consumer falls behind, new lines are dropped and counted (the bridge then sees sequence
/// gaps), but link events are never dropped.
class TelemetryRelay : public physical_adapter::LineSink
{
public:
  using EventHandler = std::function<void()>;

  TelemetryRelay(sensor_bridge::SensorBridgeEngine & engine, size_t max_queued_lines);
  ~TelemetryRelay() override;

  /// Starts the consumer thread. `link_error` is asked for the reason when the link ends.
  void start(std::function<std::string()> link_error);
  /// Drains what is queued, then stops the consumer. Idempotent.
  void stop();
  uint64_t dropped_lines() const;

  void on_link_up(physical_adapter::SteadyClock::time_point now) override;
  void on_line(std::string_view line, physical_adapter::SteadyClock::time_point receipt) override;
  void on_link_down() override;

private:
  enum class Kind {Up, Line, Down};
  struct Event
  {
    Kind kind;
    int64_t ns;
    std::string text;
  };

  void push(Event event, bool droppable);
  void run();

  sensor_bridge::SensorBridgeEngine & engine_;
  const size_t max_queued_lines_;
  std::function<std::string()> link_error_;

  mutable std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<Event> queue_;
  size_t queued_lines_{0};
  uint64_t dropped_lines_{0};
  bool stopping_{false};
  std::thread consumer_;
};

/// The one owner of the ESP32 serial port when the car may drive (A6-phys D1). The A2
/// transport owns the port and the A2 adapter core drives from /drive/authorized exactly as
/// `physical_adapter` does; every line the transport reads is also handed to the A3 bridge
/// engine, which publishes /imu/data_raw, /wheel/twist, /wheel/encoder and /diagnostics exactly
/// as `sensor_bridge` does. It needs the drive firmware (UAMC_ENABLE_LEGACY_PWM=1). It also
/// publishes /feedback/motion from the encoder alone (D2).
///
/// Parameters: the bridge's (all required, see declare_sensor_bridge_config), the adapter's
/// (see declare_adapter_settings) and `motion_feedback_stale_report_period_ms` (required).
class VehicleLinkNode : public rclcpp::Node
{
public:
  explicit VehicleLinkNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~VehicleLinkNode() override;

  /// Cancels the timers, writes calibrated neutral and closes the port, then stops the
  /// telemetry consumer. Idempotent.
  void shutdown();

private:
  void receive(const uamc_interfaces::msg::AuthorizedDriveV2 & message);
  void publish_status();
  void publish_feedback(
    const rclcpp::Time & stamp, bool valid, double speed_mps, const std::string & reason);
  void report_stale_wheel_stream();

  std::string backend_session_id_;

  std::mutex adapter_mutex_;
  std::unique_ptr<sensor_bridge::SensorBridgeEngine> engine_;
  std::unique_ptr<TelemetryRelay> relay_;
  // Declared after the relay: the transport (and its worker) is destroyed first.
  std::unique_ptr<physical_adapter::SerialTransport> transport_;
  std::unique_ptr<physical_adapter::PhysicalAdapterCore> core_;

  std::mutex feedback_mutex_;
  rclcpp::Publisher<uamc_interfaces::msg::MotionFeedback>::SharedPtr feedback_;
  rclcpp::Publisher<uamc_interfaces::msg::BackendStatus>::SharedPtr status_;
  rclcpp::Subscription<uamc_interfaces::msg::AuthorizedDriveV2>::SharedPtr commands_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::TimerBase::SharedPtr stale_timer_;
  bool shut_down_{false};
};

}  // namespace uamc::vehicle_link
