#include "actuator_calibration.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "yaml-cpp/eventhandler.h"
#include "yaml-cpp/exceptions.h"
#include "yaml-cpp/parser.h"

namespace uamc::physical_adapter
{
namespace
{

struct YamlValue
{
  enum class Kind
  {
    Scalar,
    Sequence,
    Map,
  };

  Kind kind{Kind::Scalar};
  std::string scalar;
  std::string tag;
  std::vector<YamlValue> sequence;
  std::unordered_map<std::string, YamlValue> map;
};

class StrictYamlEventHandler : public YAML::EventHandler
{
public:
  void OnDocumentStart(const YAML::Mark &) override
  {
    if (document_count_ > 0) {
      throw std::invalid_argument("calibration file must contain a single YAML document");
    }
    ++document_count_;
  }

  void OnDocumentEnd() override {}

  void OnNull(const YAML::Mark &, YAML::anchor_t) override
  {
    throw std::invalid_argument("null values are not allowed in calibration");
  }

  void OnAlias(const YAML::Mark &, YAML::anchor_t) override
  {
    throw std::invalid_argument("YAML aliases are not allowed in calibration");
  }

  void OnScalar(
    const YAML::Mark &, const std::string & tag, YAML::anchor_t,
    const std::string & value) override
  {
    if (!stack_.empty() && stack_.back().is_map && stack_.back().expecting_key) {
      if (tag != "?" && tag != "!" && tag != "tag:yaml.org,2002:str") {
        throw std::invalid_argument("calibration map keys must be strings");
      }
      if (!stack_.back().seen_keys.insert(value).second) {
        throw std::invalid_argument("duplicate calibration key: " + value);
      }
      stack_.back().current_key = value;
      stack_.back().expecting_key = false;
      return;
    }

    YamlValue node;
    node.kind = YamlValue::Kind::Scalar;
    node.scalar = value;
    node.tag = tag;
    attach_value(std::move(node));
  }

  void OnSequenceStart(
    const YAML::Mark &, const std::string &, YAML::anchor_t,
    YAML::EmitterStyle::value) override
  {
    if (!stack_.empty() && stack_.back().is_map && stack_.back().expecting_key) {
      throw std::invalid_argument("calibration map keys must be strings");
    }
    Frame frame;
    frame.is_map = false;
    frame.value.kind = YamlValue::Kind::Sequence;
    stack_.push_back(std::move(frame));
  }

  void OnSequenceEnd() override
  {
    if (stack_.empty() || stack_.back().is_map) {
      throw std::invalid_argument("malformed YAML sequence");
    }
    YamlValue completed = std::move(stack_.back().value);
    stack_.pop_back();
    attach_value(std::move(completed));
  }

  void OnMapStart(
    const YAML::Mark &, const std::string &, YAML::anchor_t,
    YAML::EmitterStyle::value) override
  {
    if (!stack_.empty() && stack_.back().is_map && stack_.back().expecting_key) {
      throw std::invalid_argument("calibration map keys must be strings");
    }
    Frame frame;
    frame.is_map = true;
    frame.expecting_key = true;
    frame.value.kind = YamlValue::Kind::Map;
    stack_.push_back(std::move(frame));
  }

  void OnMapEnd() override
  {
    if (stack_.empty() || !stack_.back().is_map || !stack_.back().expecting_key) {
      throw std::invalid_argument("malformed YAML mapping");
    }
    YamlValue completed = std::move(stack_.back().value);
    stack_.pop_back();
    attach_value(std::move(completed));
  }

  const YamlValue & root() const
  {
    if (!has_root_) {
      throw std::invalid_argument("calibration YAML is empty");
    }
    return root_;
  }

private:
  struct Frame
  {
    bool is_map{false};
    bool expecting_key{false};
    std::string current_key;
    std::unordered_set<std::string> seen_keys;
    YamlValue value;
  };

  void attach_value(YamlValue value)
  {
    if (stack_.empty()) {
      if (has_root_) {
        throw std::invalid_argument("unexpected extra root YAML node");
      }
      root_ = std::move(value);
      has_root_ = true;
      return;
    }

    auto & parent = stack_.back();
    if (parent.is_map) {
      parent.value.map.emplace(std::move(parent.current_key), std::move(value));
      parent.current_key.clear();
      parent.expecting_key = true;
    } else {
      parent.value.sequence.push_back(std::move(value));
    }
  }

  int document_count_{0};
  bool has_root_{false};
  YamlValue root_;
  std::vector<Frame> stack_;
};

std::string trim(const std::string & text)
{
  size_t begin = 0;
  while (begin < text.size() && std::isspace(static_cast<unsigned char>(text[begin]))) {
    ++begin;
  }
  size_t end = text.size();
  while (end > begin && std::isspace(static_cast<unsigned char>(text[end - 1]))) {
    --end;
  }
  return text.substr(begin, end - begin);
}

std::string to_lower(std::string text)
{
  std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return text;
}

bool is_yaml_bool_literal(const std::string & value)
{
  static const std::unordered_set<std::string> kBools = {
    "true", "false", "yes", "no", "on", "off", "y", "n"
  };
  return kBools.count(to_lower(value)) > 0;
}

bool is_yaml_null_literal(const std::string & value)
{
  const std::string lower = to_lower(value);
  return lower.empty() || lower == "~" || lower == "null";
}

bool looks_like_yaml_number(const std::string & value)
{
  if (value.empty()) {
    return false;
  }
  const std::string lower = to_lower(value);
  if (lower == ".nan" || lower == "nan" || lower == ".inf" || lower == "+.inf" ||
    lower == "-.inf" || lower == "inf" || lower == "+inf" || lower == "-inf")
  {
    return true;
  }
  char * end = nullptr;
  (void)std::strtod(value.c_str(), &end);
  return end == value.c_str() + value.size();
}

void require_exact_keys(const YamlValue & node, const std::set<std::string> & expected)
{
  if (node.kind != YamlValue::Kind::Map) {
    throw std::invalid_argument("calibration keys do not match schema");
  }
  if (node.map.size() != expected.size()) {
    throw std::invalid_argument("calibration keys do not match schema");
  }
  for (const auto & key : expected) {
    if (node.map.find(key) == node.map.end()) {
      throw std::invalid_argument("calibration keys do not match schema");
    }
  }
}

bool is_canonical_decimal_integer(const std::string & scalar)
{
  const size_t pos = (!scalar.empty() && (scalar[0] == '+' || scalar[0] == '-')) ? 1U : 0U;
  if (pos >= scalar.size()) {
    return false;
  }
  if (scalar[pos] == '0') {
    return pos + 1U == scalar.size();
  }
  if (scalar[pos] < '1' || scalar[pos] > '9') {
    return false;
  }
  return scalar.find_first_not_of("0123456789", pos + 1U) == std::string::npos;
}

bool is_canonical_decimal_float(const std::string & scalar)
{
  const size_t pos = (!scalar.empty() && (scalar[0] == '+' || scalar[0] == '-')) ? 1U : 0U;
  const size_t dot = scalar.find('.', pos);
  if (dot == std::string::npos || dot == pos) {
    return false;
  }
  if (!is_canonical_decimal_integer(scalar.substr(0, dot))) {
    return false;
  }
  size_t frac_end = scalar.find_first_of("eE", dot + 1U);
  if (frac_end == std::string::npos) {
    frac_end = scalar.size();
  }
  if (frac_end <= dot + 1U) {
    return false;
  }
  if (scalar.find_first_not_of("0123456789", dot + 1U) < frac_end) {
    return false;
  }
  if (frac_end == scalar.size()) {
    return true;
  }
  // PyYAML resolves only signed exponents; "1.0e3" stays a string in v1.
  size_t exp_sign = frac_end + 1U;
  if (exp_sign >= scalar.size() ||
    (scalar[exp_sign] != '+' && scalar[exp_sign] != '-'))
  {
    return false;
  }
  size_t exp_pos = exp_sign + 1U;
  return exp_pos < scalar.size() &&
         scalar.find_first_not_of("0123456789", exp_pos) == std::string::npos;
}

double parse_finite_number(const YamlValue & node)
{
  if (node.kind != YamlValue::Kind::Scalar) {
    throw std::invalid_argument("calibration values must be finite numbers");
  }
  if (node.tag != "?" && node.tag != "tag:yaml.org,2002:float" &&
    node.tag != "tag:yaml.org,2002:int")
  {
    throw std::invalid_argument("calibration values must be finite numbers");
  }
  if (node.scalar.empty() || is_yaml_bool_literal(node.scalar) ||
    is_yaml_null_literal(node.scalar))
  {
    throw std::invalid_argument("calibration values must be finite numbers");
  }
  if (node.tag == "tag:yaml.org,2002:int") {
    if (!is_canonical_decimal_integer(node.scalar)) {
      throw std::invalid_argument("calibration values must be finite numbers");
    }
  } else if (!is_canonical_decimal_integer(node.scalar) &&
    !is_canonical_decimal_float(node.scalar))
  {
    throw std::invalid_argument("calibration values must be finite numbers");
  }
  char * end = nullptr;
  const double value = std::strtod(node.scalar.c_str(), &end);
  if (end != node.scalar.c_str() + node.scalar.size() || !std::isfinite(value)) {
    throw std::invalid_argument("calibration values must be finite numbers");
  }
  return value;
}

int parse_version_int(const YamlValue & node)
{
  if (node.kind != YamlValue::Kind::Scalar) {
    throw std::invalid_argument("unsupported calibration version");
  }
  if (node.tag != "?" && node.tag != "tag:yaml.org,2002:int") {
    throw std::invalid_argument("unsupported calibration version");
  }
  if (!is_canonical_decimal_integer(node.scalar)) {
    throw std::invalid_argument("unsupported calibration version");
  }
  char * end = nullptr;
  const long value = std::strtol(node.scalar.c_str(), &end, 10);
  if (end != node.scalar.c_str() + node.scalar.size() || value != 1) {
    throw std::invalid_argument("unsupported calibration version");
  }
  return static_cast<int>(value);
}

std::string parse_provenance_string(const YamlValue & node)
{
  if (node.kind != YamlValue::Kind::Scalar) {
    throw std::invalid_argument("measured provenance is required");
  }
  const bool explicitly_string = (node.tag == "!" || node.tag == "tag:yaml.org,2002:str");
  if (!explicitly_string) {
    if (node.tag != "?" || is_yaml_null_literal(node.scalar) ||
      is_yaml_bool_literal(node.scalar) || looks_like_yaml_number(node.scalar))
    {
      throw std::invalid_argument("measured provenance is required");
    }
  }

  const std::string trimmed = trim(node.scalar);
  if (trimmed.empty()) {
    throw std::invalid_argument("measured provenance is required");
  }
  static const std::unordered_set<std::string> kPlaceholders = {
    "todo", "unknown", "placeholder", "tbd", "example", "unmeasured", "none"
  };
  if (kPlaceholders.count(to_lower(trimmed)) > 0) {
    throw std::invalid_argument("measured provenance is required");
  }
  return node.scalar;
}

ActuatorCurve parse_curve(
  const YamlValue & section, const std::string & name, const std::string & deadband_key)
{
  require_exact_keys(section, {"samples", deadband_key});
  const double deadband = parse_finite_number(section.map.at(deadband_key));
  if (deadband < 0.0) {
    throw std::invalid_argument("negative deadband");
  }

  const auto & samples_node = section.map.at("samples");
  const size_t min_samples = (name == "steering") ? 3U : 2U;
  if (samples_node.kind != YamlValue::Kind::Sequence || samples_node.sequence.size() < min_samples) {
    throw std::invalid_argument("insufficient samples");
  }

  std::vector<CalibrationPoint> values;
  values.reserve(samples_node.sequence.size());
  for (const auto & point : samples_node.sequence) {
    if (point.kind != YamlValue::Kind::Sequence || point.sequence.size() != 2U) {
      throw std::invalid_argument("sample must contain input and output");
    }
    const double x = parse_finite_number(point.sequence[0]);
    const double y = parse_finite_number(point.sequence[1]);
    if (y < -1.0 || y > 1.0) {
      throw std::invalid_argument("output outside normalized range");
    }
    values.push_back(CalibrationPoint{x, y});
  }

  bool all_increasing = true;
  bool all_decreasing = true;
  for (size_t i = 0; i + 1 < values.size(); ++i) {
    if (values[i].input >= values[i + 1].input) {
      throw std::invalid_argument("inputs must be strictly increasing");
    }
    const double diff = values[i + 1].output - values[i].output;
    if (!(diff > 0.0)) {
      all_increasing = false;
    }
    if (!(diff < 0.0)) {
      all_decreasing = false;
    }
  }
  if (!all_increasing && !all_decreasing) {
    throw std::invalid_argument("outputs must be strictly monotonic");
  }

  if (name == "steering") {
    size_t zero_count = 0;
    for (const auto & pt : values) {
      if (pt.input == 0.0) {
        ++zero_count;
      }
    }
    const double symmetric_min = std::min(-values.front().input, values.back().input);
    if (!(values.front().input < 0.0 && values.back().input > 0.0) ||
      zero_count != 1U || deadband >= symmetric_min)
    {
      throw std::invalid_argument("steering needs both directions and a zero center");
    }
  } else {
    if (values[0].input != 0.0 || values[1].input <= deadband || values.back().input <= 0.0) {
      throw std::invalid_argument("throttle needs neutral and a measured moving envelope");
    }
  }

  return ActuatorCurve{deadband, std::move(values)};
}

double interpolate_curve(const std::vector<CalibrationPoint> & samples, double x)
{
  if (x < samples.front().input || x > samples.back().input) {
    throw std::invalid_argument("target outside measured envelope");
  }
  for (size_t i = 0; i + 1 < samples.size(); ++i) {
    const auto & a = samples[i];
    const auto & b = samples[i + 1];
    if (x == a.input) {
      return a.output;
    }
    if (x == b.input) {
      return b.output;
    }
    if (x < b.input) {
      return a.output + (b.output - a.output) * (x - a.input) / (b.input - a.input);
    }
  }
  return samples.back().output;
}

}  // namespace

double ActuatorCalibration::min_moving_speed() const
{
  return throttle.samples.at(1).input;
}

double ActuatorCalibration::max_measured_speed() const
{
  return throttle.samples.back().input;
}

double ActuatorCalibration::min_measured_steering() const
{
  return steering.samples.front().input;
}

double ActuatorCalibration::max_measured_steering() const
{
  return steering.samples.back().input;
}

void ActuatorCalibration::validate_caps(double max_speed, double max_steering) const
{
  if (!std::isfinite(max_speed) || !std::isfinite(max_steering)) {
    throw std::invalid_argument("operating caps must be finite numbers");
  }
  if (max_speed < min_moving_speed() || max_steering <= 0.0 ||
    max_speed > max_measured_speed() || -max_steering < min_measured_steering() ||
    max_steering > max_measured_steering())
  {
    throw std::invalid_argument("operating caps exceed measured envelope");
  }
}

MappedActuatorCommand ActuatorCalibration::map_command(
  double speed_mps, double steering_rad) const
{
  if (!std::isfinite(speed_mps) || !std::isfinite(steering_rad)) {
    throw std::invalid_argument("command targets must be finite numbers");
  }
  if (speed_mps < 0.0) {
    throw std::invalid_argument("reverse unsupported");
  }

  MappedActuatorCommand result;
  double effective_speed = speed_mps;
  if (effective_speed > 0.0 && effective_speed < min_moving_speed()) {
    effective_speed = 0.0;
    result.sub_minimum_speed = true;
  }

  double effective_steering = steering_rad;
  if (std::abs(effective_steering) <= steering.deadband) {
    effective_steering = 0.0;
  }

  result.steering = interpolate_curve(steering.samples, effective_steering);
  result.throttle = interpolate_curve(throttle.samples, effective_speed);
  return result;
}

MappedActuatorCommand ActuatorCalibration::neutral_command() const
{
  return map_command(0.0, 0.0);
}

ActuatorCalibration load_calibration_from_string(const std::string & yaml_text)
{
  std::istringstream stream(yaml_text);
  YAML::Parser parser(stream);
  StrictYamlEventHandler handler;
  try {
    if (!parser.HandleNextDocument(handler)) {
      throw std::invalid_argument("calibration YAML is empty");
    }
    if (parser.HandleNextDocument(handler)) {
      throw std::invalid_argument("calibration file must contain a single YAML document");
    }
  } catch (const YAML::Exception & exc) {
    throw std::invalid_argument(std::string("invalid calibration YAML: ") + exc.what());
  }

  const YamlValue & root = handler.root();
  require_exact_keys(root, {"version", "provenance", "steering", "throttle"});

  ActuatorCalibration cal;
  cal.version = parse_version_int(root.map.at("version"));

  const YamlValue & prov = root.map.at("provenance");
  require_exact_keys(
    prov, {"board", "firmware", "esc", "servo", "measured_on", "method", "conditions",
      "reference"});
  cal.provenance.board = parse_provenance_string(prov.map.at("board"));
  cal.provenance.firmware = parse_provenance_string(prov.map.at("firmware"));
  cal.provenance.esc = parse_provenance_string(prov.map.at("esc"));
  cal.provenance.servo = parse_provenance_string(prov.map.at("servo"));
  cal.provenance.measured_on = parse_provenance_string(prov.map.at("measured_on"));
  cal.provenance.method = parse_provenance_string(prov.map.at("method"));
  cal.provenance.conditions = parse_provenance_string(prov.map.at("conditions"));
  cal.provenance.reference = parse_provenance_string(prov.map.at("reference"));

  cal.steering = parse_curve(root.map.at("steering"), "steering", "deadband_rad");
  cal.throttle = parse_curve(root.map.at("throttle"), "throttle", "deadband_mps");
  return cal;
}

ActuatorCalibration load_calibration_file(const std::string & path)
{
  std::ifstream input(path);
  if (!input.is_open()) {
    throw std::invalid_argument("unable to open calibration file: " + path);
  }
  std::ostringstream buffer;
  buffer << input.rdbuf();
  return load_calibration_from_string(buffer.str());
}

}  // namespace uamc::physical_adapter
