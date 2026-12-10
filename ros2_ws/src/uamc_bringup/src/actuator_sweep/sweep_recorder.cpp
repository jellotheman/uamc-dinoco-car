#include "sweep_recorder.hpp"

#include <cerrno>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace uamc::actuator_sweep
{

std::string json_string(const std::string & text)
{
  std::string out = "\"";
  for (const unsigned char c : text) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (c < 0x20) {
          char buffer[8];
          std::snprintf(buffer, sizeof(buffer), "\\u%04x", c);
          out += buffer;
        } else {
          out.push_back(static_cast<char>(c));
        }
    }
  }
  out.push_back('"');
  return out;
}

std::string json_number(double value)
{
  if (!std::isfinite(value)) {
    return "null";
  }
  char buffer[40];
  std::snprintf(buffer, sizeof(buffer), "%.9g", value);
  return buffer;
}

Recorder::Recorder(const std::string & path)
: path_(path)
{
  file_ = std::fopen(path.c_str(), "wx");
  if (file_ == nullptr) {
    throw std::runtime_error(
            "cannot create recording " + path + ": " + std::strerror(errno) +
            (errno == EEXIST ? " (a recording is never overwritten; choose another name)" : ""));
  }
}

Recorder::~Recorder()
{
  if (file_ != nullptr) {
    std::fclose(file_);
  }
}

void Recorder::line(const std::string & text)
{
  if (file_ != nullptr) {
    std::fputs(text.c_str(), file_);
    std::fputc('\n', file_);
  }
}

void Recorder::header(const std::string & body)
{
  line("{\"type\":\"header\"," + body + "}");
  flush();
}

void Recorder::command(
  int64_t t_ns, const char * phase, int step, double steer, double throttle, bool sent)
{
  line(
    "{\"type\":\"cmd\",\"t_ns\":" + std::to_string(t_ns) + ",\"phase\":\"" + phase +
    "\",\"step\":" + std::to_string(step) + ",\"steer\":" + json_number(steer) +
    ",\"throttle\":" + json_number(throttle) + ",\"sent\":" + (sent ? "true" : "false") + "}");
}

void Recorder::imu(int64_t t_ns, int64_t receipt_ns, const std::array<double, 3> & gyro_base)
{
  line(
    "{\"type\":\"imu\",\"t_ns\":" + std::to_string(t_ns) + ",\"rx_ns\":" +
    std::to_string(receipt_ns) + ",\"gyro_z\":" + json_number(gyro_base[2]) +
    ",\"gyro_base\":[" + json_number(gyro_base[0]) + "," + json_number(gyro_base[1]) + "," +
    json_number(gyro_base[2]) + "]}");
}

void Recorder::wheel(int64_t t_ns, int64_t receipt_ns, double speed_mps)
{
  line(
    "{\"type\":\"wheel\",\"t_ns\":" + std::to_string(t_ns) + ",\"rx_ns\":" +
    std::to_string(receipt_ns) + ",\"speed\":" + json_number(speed_mps) + "}");
}

void Recorder::event(int64_t t_ns, const char * name, const std::string & detail_json)
{
  line(
    "{\"type\":\"event\",\"t_ns\":" + std::to_string(t_ns) + ",\"event\":\"" + name + "\"" +
    (detail_json.empty() ? "" : "," + detail_json) + "}");
}

void Recorder::end(int64_t t_ns, const char * status, const std::string & reason)
{
  if (ended_) {
    return;
  }
  ended_ = true;
  line(
    "{\"type\":\"end\",\"t_ns\":" + std::to_string(t_ns) + ",\"status\":\"" + status +
    "\",\"reason\":" + json_string(reason) + "}");
  flush();
}

void Recorder::flush()
{
  if (file_ != nullptr) {
    std::fflush(file_);
  }
}

}  // namespace uamc::actuator_sweep
