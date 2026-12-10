#include "sweep_profile.hpp"

#include <cmath>
#include <fstream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <vector>

#include "yaml-cpp/eventhandler.h"
#include "yaml-cpp/exceptions.h"
#include "yaml-cpp/parser.h"
#include "yaml-cpp/yaml.h"

namespace uamc::actuator_sweep
{
namespace
{

// yaml-cpp keeps the last of two equal keys; the profile loaders refuse them, so this does too.
class DuplicateKeyFinder : public YAML::EventHandler
{
public:
  void OnDocumentStart(const YAML::Mark &) override {}
  void OnDocumentEnd() override {}
  void OnNull(const YAML::Mark &, YAML::anchor_t) override {value_done();}
  void OnAlias(const YAML::Mark &, YAML::anchor_t) override {value_done();}
  void OnScalar(const YAML::Mark &, const std::string &, YAML::anchor_t, const std::string & value) override
  {
    if (!stack_.empty() && stack_.back().is_map && stack_.back().expecting_key) {
      if (!stack_.back().keys.insert(value).second) {
        throw std::invalid_argument("profile has a duplicate key: " + value);
      }
      stack_.back().expecting_key = false;
      return;
    }
    value_done();
  }
  void OnSequenceStart(
    const YAML::Mark &, const std::string &, YAML::anchor_t, YAML::EmitterStyle::value) override
  {
    stack_.push_back({false, false, {}});
  }
  void OnSequenceEnd() override
  {
    stack_.pop_back();
    value_done();
  }
  void OnMapStart(
    const YAML::Mark &, const std::string &, YAML::anchor_t, YAML::EmitterStyle::value) override
  {
    stack_.push_back({true, true, {}});
  }
  void OnMapEnd() override
  {
    stack_.pop_back();
    value_done();
  }

private:
  struct Frame
  {
    bool is_map;
    bool expecting_key;
    std::set<std::string> keys;
  };
  void value_done()
  {
    if (!stack_.empty() && stack_.back().is_map) {
      stack_.back().expecting_key = true;
    }
  }
  std::vector<Frame> stack_;
};

[[noreturn]] void fail(const std::string & what)
{
  throw std::invalid_argument("physical profile: " + what);
}

YAML::Node child(const YAML::Node & node, const std::string & path, const char * key)
{
  const YAML::Node value = node[key];
  if (!value || !value.IsDefined()) {
    fail("missing " + path + "." + key);
  }
  return value;
}

double number(const YAML::Node & node, const std::string & path, const char * key)
{
  const YAML::Node value = child(node, path, key);
  if (!value.IsScalar()) {
    fail(path + "." + key + " must be a number");
  }
  try {
    const std::string text = value.Scalar();
    size_t used = 0;
    const double parsed = std::stod(text, &used);
    if (used != text.size() || !std::isfinite(parsed)) {
      fail(path + "." + key + " must be a finite number");
    }
    return parsed;
  } catch (const std::logic_error &) {
    fail(path + "." + key + " must be a number");
  }
}

int64_t integer(const YAML::Node & node, const std::string & path, const char * key)
{
  const double value = number(node, path, key);
  if (value != std::floor(value)) {
    fail(path + "." + key + " must be an integer");
  }
  return static_cast<int64_t>(value);
}

bool flag(const YAML::Node & node, const std::string & path, const char * key)
{
  const YAML::Node value = child(node, path, key);
  const std::string text = value.IsScalar() ? value.Scalar() : "";
  if (text != "true" && text != "false") {
    fail(path + "." + key + " must be true or false");
  }
  return text == "true";
}

std::string text(const YAML::Node & node, const std::string & path, const char * key)
{
  const YAML::Node value = child(node, path, key);
  if (!value.IsScalar() || value.Scalar().empty()) {
    fail(path + "." + key + " must be a nonempty string");
  }
  return value.Scalar();
}

std::array<double, 3> triple(const YAML::Node & node, const std::string & path, const char * key)
{
  const YAML::Node value = child(node, path, key);
  if (!value.IsSequence() || value.size() != 3) {
    fail(path + "." + key + " must be three numbers");
  }
  std::array<double, 3> out{};
  for (size_t i = 0; i < 3; ++i) {
    try {
      const std::string item = value[i].Scalar();
      size_t used = 0;
      out[i] = std::stod(item, &used);
      if (used != item.size() || !std::isfinite(out[i])) {
        fail(path + "." + key + " must hold finite numbers");
      }
    } catch (const std::logic_error &) {
      fail(path + "." + key + " must hold numbers");
    }
  }
  return out;
}

}  // namespace

SweepProfile load_sweep_profile_from_string(const std::string & yaml_text)
{
  YAML::Node root;
  try {
    std::istringstream stream(yaml_text);
    YAML::Parser parser(stream);
    DuplicateKeyFinder finder;
    parser.HandleNextDocument(finder);
    root = YAML::Load(yaml_text);
  } catch (const YAML::Exception & error) {
    fail(std::string("invalid YAML: ") + error.what());
  }
  if (!root.IsMap()) {
    fail("expected a mapping");
  }

  SweepProfile profile;
  profile.revision = text(root, "", "profile_revision");

  const YAML::Node vehicle = child(root, "", "vehicle");
  profile.wheelbase_m = number(vehicle, "vehicle", "wheelbase_m");
  profile.max_steering_rad = number(vehicle, "vehicle", "max_steering_rad");
  if (!(profile.wheelbase_m > 0.0 && profile.wheelbase_m <= 1.0)) {
    fail("vehicle.wheelbase_m must be in (0, 1]");
  }
  if (!(profile.max_steering_rad > 0.0 && profile.max_steering_rad < 1.4)) {
    fail("vehicle.max_steering_rad must be in (0, 1.4)");
  }

  const YAML::Node mounts = child(root, "", "mounts");
  const YAML::Node imu = child(mounts, "mounts", "imu_link");
  profile.imu_rpy = triple(imu, "mounts.imu_link", "rpy");

  auto & bridge = profile.bridge;
  const YAML::Node serial = child(root, "", "serial");
  bridge.serial_device = text(serial, "serial", "esp32");
  bridge.serial_baud = static_cast<int>(integer(serial, "serial", "esp32_baud"));
  bridge.expected_firmware = sensor_bridge::ExpectedFirmware::LegacyPwm;

  const YAML::Node wheel = child(root, "", "wheel");
  bridge.wheel_forward_sign = static_cast<int>(integer(wheel, "wheel", "forward_sign"));
  bridge.wheel_m_per_count = number(wheel, "wheel", "m_per_count");
  bridge.wheel_speed_sigma_mps = number(wheel, "wheel", "speed_sigma_mps");
  bridge.wheel_speed_relative_sigma = number(wheel, "wheel", "speed_relative_sigma");
  bridge.wheel_lateral_sigma_mps = number(wheel, "wheel", "lateral_sigma_mps");

  const YAML::Node noise = child(root, "", "imu_noise");
  bridge.gyro_noise_sigma_rad_s = triple(noise, "imu_noise", "gyro_sigma_rad_s");
  bridge.accel_noise_sigma_m_s2 = triple(noise, "imu_noise", "accel_sigma_m_s2");

  bridge.gyro_scale = triple(child(root, "", "imu_calibration"), "imu_calibration", "gyro_scale");

  const YAML::Node bias = child(root, "", "imu_bias");
  bridge.gyro_bias_enabled = flag(bias, "imu_bias", "enabled");
  bridge.gyro_bias_dwell_s = number(bias, "imu_bias", "dwell_s");
  bridge.gyro_bias_window_s = number(bias, "imu_bias", "window_s");
  bridge.gyro_bias_rotation_guard_rad_s = number(bias, "imu_bias", "rotation_guard_rad_s");
  bridge.gyro_bias_blend = number(bias, "imu_bias", "blend");
  bridge.gyro_bias_standstill_max_delta_counts =
    integer(bias, "imu_bias", "standstill_max_delta_counts");
  bridge.gyro_bias_standstill_max_net_counts =
    integer(bias, "imu_bias", "standstill_max_net_counts");
  bridge.gyro_bias_max_wheel_gap_s = number(bias, "imu_bias", "max_wheel_gap_s");

  const YAML::Node link = child(root, "", "bridge");
  bridge.stale_timeout_ms = integer(link, "bridge", "stale_timeout_ms");
  bridge.max_line_bytes = integer(link, "bridge", "max_line_bytes");
  bridge.settle_ms = integer(link, "bridge", "settle_ms");

  try {
    bridge.validate();
  } catch (const std::invalid_argument & error) {
    fail(error.what());
  }
  return profile;
}

SweepProfile load_sweep_profile(const std::string & path)
{
  std::ifstream input(path);
  if (!input.is_open()) {
    fail("unable to open " + path);
  }
  std::ostringstream buffer;
  buffer << input.rdbuf();
  return load_sweep_profile_from_string(buffer.str());
}

std::array<double, 3> rotate_rpy(const std::array<double, 3> & rpy, const std::array<double, 3> & v)
{
  const double cr = std::cos(rpy[0]), sr = std::sin(rpy[0]);
  const double cp = std::cos(rpy[1]), sp = std::sin(rpy[1]);
  const double cy = std::cos(rpy[2]), sy = std::sin(rpy[2]);
  // R = Rz(yaw) * Ry(pitch) * Rx(roll)
  const double r[3][3] = {
    {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr},
    {sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr},
    {-sp, cp * sr, cp * cr}};
  std::array<double, 3> out{};
  for (int i = 0; i < 3; ++i) {
    out[i] = r[i][0] * v[0] + r[i][1] * v[1] + r[i][2] * v[2];
  }
  return out;
}

}  // namespace uamc::actuator_sweep
