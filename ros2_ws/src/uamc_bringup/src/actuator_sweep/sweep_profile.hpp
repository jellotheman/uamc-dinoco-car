#pragma once

#include <array>
#include <string>

#include "sensor_bridge_core.hpp"

namespace uamc::actuator_sweep
{

/// What the sweep takes from the physical profile (config/physical_vehicle.yaml): the telemetry
/// decoding the car already uses (so the recorded speeds and yaw rates are the ones the EKF
/// sees), the IMU mount that turns gyro axes into base_link axes, and the steering geometry.
struct SweepProfile
{
  std::string revision;
  sensor_bridge::SensorBridgeConfig bridge;  // expected_firmware is LegacyPwm
  /// Roll, pitch, yaw of the IMU frame in base_link (URDF fixed-axis XYZ order).
  std::array<double, 3> imu_rpy{};
  double wheelbase_m{0.0};
  double max_steering_rad{0.0};
};

/// Reads and checks the groups the sweep needs; throws std::invalid_argument naming the problem.
/// Rejects duplicate keys, a wrong type, a missing key and anything SensorBridgeConfig::validate
/// refuses. The Python loader (uamc_bringup.physical_profile) stays the full validator; a test
/// checks that both agree on the shipped file.
SweepProfile load_sweep_profile_from_string(const std::string & yaml_text);
SweepProfile load_sweep_profile(const std::string & path);

/// base_link components of a vector given in the IMU frame: R(rpy) * v with R = Rz(yaw) Ry(pitch) Rx(roll).
std::array<double, 3> rotate_rpy(const std::array<double, 3> & rpy, const std::array<double, 3> & v);

}  // namespace uamc::actuator_sweep
