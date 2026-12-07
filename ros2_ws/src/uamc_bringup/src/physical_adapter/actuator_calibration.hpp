#pragma once

#include <string>
#include <vector>

namespace uamc::physical_adapter
{

struct CalibrationPoint
{
  double input{};
  double output{};
};

struct ActuatorProvenance
{
  std::string board;
  std::string firmware;
  std::string esc;
  std::string servo;
  std::string measured_on;
  std::string method;
  std::string conditions;
  std::string reference;
};

struct ActuatorCurve
{
  double deadband{};
  std::vector<CalibrationPoint> samples;
};

struct MappedActuatorCommand
{
  double steering{};
  double throttle{};
  bool sub_minimum_speed{false};
};

struct ActuatorCalibration
{
  int version{};
  ActuatorProvenance provenance;
  ActuatorCurve steering;
  ActuatorCurve throttle;

  double min_moving_speed() const;
  double max_measured_speed() const;
  double min_measured_steering() const;
  double max_measured_steering() const;

  void validate_caps(double max_speed, double max_steering) const;
  MappedActuatorCommand map_command(double speed_mps, double steering_rad) const;
  MappedActuatorCommand neutral_command() const;
};

ActuatorCalibration load_calibration_from_string(const std::string & yaml_text);
ActuatorCalibration load_calibration_file(const std::string & path);

}  // namespace uamc::physical_adapter
