#include "sensor_bridge_node.hpp"

#include <stdexcept>
#include <utility>

#include "serial_transport.hpp"

namespace uamc::sensor_bridge
{
namespace
{

using namespace std::chrono_literals;
using physical_adapter::PosixSerialPort;
using physical_adapter::ReadStatus;
using physical_adapter::SerialPort;

}  // namespace

SensorBridgeNode::SensorBridgeNode(const rclcpp::NodeOptions & options)
: Node("sensor_bridge", options)
{
  // The physical profile (through the launch's session snapshot) is the single source of
  // every value below: only the frame ids have defaults.
  config_ = declare_sensor_bridge_config(*this);
  const int64_t reopen_ms = require_parameter<int64_t>(*this, "reopen_interval_ms");
  if (reopen_ms <= 0 || reopen_ms > 60000) {
    throw std::invalid_argument("reopen_interval_ms must be in (0, 60000]");
  }
  reopen_interval_ = std::chrono::milliseconds(reopen_ms);
  // Range-checks every value (throws std::invalid_argument).
  engine_ = std::make_unique<SensorBridgeEngine>(*this, config_);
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
    engine_->on_link_down("reader thread error: " + what);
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
    engine_->note_error(error);
    sleep_unless_stopped(reopen_interval_);
    return;
  }
  port->discard_input();
  engine_->on_link_up(steady_now_ns());
  RCLCPP_INFO(get_logger(), "Opened %s", config_.serial_device.c_str());
  error = read_port(*port);
  port.reset();
  engine_->on_link_down(error);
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
      engine_->feed(chunk, steady_now_ns());
      chunk.clear();
    }
  }
  return "stopped";
}

}  // namespace uamc::sensor_bridge
