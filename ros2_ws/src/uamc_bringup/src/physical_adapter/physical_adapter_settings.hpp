#pragma once

#include <string>

#include "rclcpp/rclcpp.hpp"

#include "actuator_calibration.hpp"
#include "physical_adapter_core.hpp"
#include "serial_transport.hpp"

namespace uamc::physical_adapter
{

/// Everything the A2 adapter needs from node parameters, validated. Shared by `physical_adapter`
/// and `vehicle_link` so the two read and check the drive parameters identically.
struct PhysicalAdapterSettings
{
  PhysicalAdapterConfig core;
  ActuatorCalibration calibration;
  SerialTransportConfig transport;
  std::string status_topic;
};

/// Declares and validates the adapter parameters on `node` (everything except the serial
/// device and baud, which the caller already read) and loads the calibration file. Throws
/// std::invalid_argument on any bad value, before a serial port is opened.
PhysicalAdapterSettings declare_adapter_settings(
  rclcpp::Node & node, const std::string & serial_device, int64_t serial_baud);

}  // namespace uamc::physical_adapter
