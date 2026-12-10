#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>

#include "physical_adapter_core.hpp"

namespace uamc::physical_adapter
{

enum class ReadStatus {Ok, Timeout, Eof, Error};

struct ReadResult
{
  ReadStatus status{ReadStatus::Error};
  uint8_t byte{0};
  std::string error;
};

class SerialPort
{
public:
  virtual ~SerialPort() = default;
  virtual ReadResult read_byte(std::chrono::milliseconds timeout) = 0;
  // Exactly one nonblocking write attempt. Zero means retry; errors populate error.
  virtual size_t write_some(std::string_view data, std::string & error) = 0;
  virtual void wait_writable(std::chrono::milliseconds timeout, std::string & error) = 0;
  virtual void wake() = 0;
  /// Drops bytes the kernel queued before this call (stale data from an earlier session).
  virtual void discard_input() {}
};

class PosixSerialPort : public SerialPort
{
public:
  static std::unique_ptr<PosixSerialPort> open(
    const std::string & device, int baud, std::string & error);

  ~PosixSerialPort() override;
  PosixSerialPort(const PosixSerialPort &) = delete;
  PosixSerialPort & operator=(const PosixSerialPort &) = delete;

  ReadResult read_byte(std::chrono::milliseconds timeout) override;
  size_t write_some(std::string_view data, std::string & error) override;
  void wait_writable(std::chrono::milliseconds timeout, std::string & error) override;
  void wake() override;
  void discard_input() override;

private:
  PosixSerialPort(int fd, int wake_fd);
  void clear_wake();

  int fd_;
  int wake_fd_;
};

/// Receives what the transport reads from the port, for a second consumer of the same link
/// (the A3 sensor bridge core inside `vehicle_link`). The transport stays the only owner of
/// the port: it classifies and enforces its own rules first and then hands every complete line
/// on. Callbacks run on the transport's worker thread with no transport lock held, so they
/// must return quickly (the drive write deadlines are running) and must not call back into the
/// transport (the reason for the end of the link is passed in, see on_link_down). The sink must
/// outlive the transport.
class LineSink
{
public:
  virtual ~LineSink() = default;
  /// The port opened. Called once per link, before the first line.
  virtual void on_link_up(SteadyClock::time_point now) = 0;
  /// One complete line, without its '\n', including banners and lines the transport itself
  /// rejects. `receipt` is when its last byte was read.
  virtual void on_line(std::string_view line, SteadyClock::time_point receipt) = 0;
  /// The link ended for any reason (failure, EOF, close). Only after on_link_up. `reason` is the
  /// transport's final status error ("Serial link unavailable: ..." or "Serial link closed"),
  /// captured on the worker thread before this call, so a sink never has to ask the transport.
  virtual void on_link_down(const std::string & reason) = 0;
};

struct SerialTransportConfig
{
  std::string device;
  int baud{115200};
  std::chrono::milliseconds handshake_timeout{5000};
  /// While waiting for the banner, send the firmware a `Q` query this often (the first one at
  /// once). The firmware answers by holding neutral and sending its banner again.
  std::chrono::milliseconds handshake_query_period{250};
  /// Lines the handshake tolerates and counts that are neither the banner nor valid telemetry
  /// (ESP32 ROM boot text, a partial first line, a corrupted frame). ESP32 boot output is about
  /// 10 lines; this leaves several times that, while a stream of garbage (wrong baud rate, the
  /// wrong device) still fails within a fraction of a second.
  uint32_t max_handshake_noise_lines{32};
  std::chrono::milliseconds write_timeout{50};
  double neutral_steering{0.0};
  double neutral_throttle{0.0};
};

struct SerialTransportStatus
{
  bool ready{false};
  bool closed{false};
  bool failed{false};
  bool neutral_written{false};
  std::string error;
  /// Handshake diagnostics, kept after the handshake: `Q` queries sent, and lines tolerated.
  uint32_t handshake_queries{0};
  uint32_t handshake_noise_lines{0};
};

class SerialTransport : public ActuatorSink
{
public:
  using PortFactory = std::function<std::unique_ptr<SerialPort>(
        const std::string & device, int baud, std::string & error)>;
  using ClockFn = std::function<SteadyClock::time_point()>;

  explicit SerialTransport(
    SerialTransportConfig config,
    PortFactory port_factory = nullptr,
    ClockFn clock = nullptr,
    LineSink * line_sink = nullptr);
  ~SerialTransport() override;

  SerialTransport(const SerialTransport &) = delete;
  SerialTransport & operator=(const SerialTransport &) = delete;

  bool submit(double steering, double throttle, SteadyClock::time_point deadline) override;
  bool submit_neutral(SteadyClock::time_point deadline) override;
  void invalidate() override;

  SerialTransportStatus status() const;
  bool is_ready() const override;
  bool neutral_written() const override;
  uint64_t write_epoch() const override;
  std::string status_error() const override;
  void close();

private:
  struct PendingWrite
  {
    std::string packet;
    SteadyClock::time_point deadline;
    uint64_t generation;
    bool neutral;
  };

  void queue_neutral_locked(SteadyClock::time_point deadline);
  void wake_locked();
  void worker_loop();
  bool perform_handshake(SerialPort & port, std::string & error);
  // Returns true when no more RX is immediately available; error means link loss.
  bool drain_active_rx(SerialPort & port, std::string & rx_line, std::string & error);
  void write_frame(
    SerialPort & port, const PendingWrite & item, std::string & rx_line, std::string & error);
  void forward_line(std::string_view line);

  SerialTransportConfig config_;
  std::string neutral_packet_;
  PortFactory port_factory_;
  ClockFn clock_;
  LineSink * line_sink_;

  mutable std::mutex mutex_;
  std::condition_variable wake_cv_;
  bool ready_{false};
  bool closing_{false};
  bool closed_{false};
  bool failed_{false};
  bool neutral_required_{false};
  bool neutral_written_{false};
  uint64_t write_epoch_{0};
  uint64_t generation_{0};
  uint32_t handshake_queries_{0};
  uint32_t handshake_noise_lines_{0};
  std::optional<PendingWrite> pending_;
  std::string error_{"Serial link starting"};
  std::unique_ptr<SerialPort> port_;
  std::thread worker_;
};

}  // namespace uamc::physical_adapter
