#pragma once

#include <array>
#include <cstdint>
#include <cstdio>
#include <string>

namespace uamc::actuator_sweep
{

/// JSON text of a string value, with quotes (control characters and quotes escaped).
std::string json_string(const std::string & text);
/// A finite double as JSON; non-finite values become null.
std::string json_number(double value);

/// Writes the run as JSON lines: one header, then cmd / imu / wheel / event records and an
/// end record. Flushed on every flush() call and on close, so an aborted run keeps what it saw.
/// The file is created exclusively: an existing recording is never overwritten.
class Recorder
{
public:
  /// Throws std::runtime_error when the file exists or cannot be created.
  explicit Recorder(const std::string & path);
  ~Recorder();
  Recorder(const Recorder &) = delete;
  Recorder & operator=(const Recorder &) = delete;

  /// `body` is the contents of the header object without braces, e.g. "\"mode\":\"steer\",...";
  /// "type":"header" is added.
  void header(const std::string & body);
  void command(int64_t t_ns, const char * phase, int step, double steer, double throttle, bool sent);
  void imu(int64_t t_ns, int64_t receipt_ns, const std::array<double, 3> & gyro_base);
  void wheel(int64_t t_ns, int64_t receipt_ns, double speed_mps);
  /// `detail_json` is extra object members (may be empty).
  void event(int64_t t_ns, const char * name, const std::string & detail_json = "");
  void end(int64_t t_ns, const char * status, const std::string & reason);
  void flush();
  const std::string & path() const {return path_;}

private:
  void line(const std::string & text);

  std::string path_;
  std::FILE * file_{nullptr};
  bool ended_{false};
};

}  // namespace uamc::actuator_sweep
