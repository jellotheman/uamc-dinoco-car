#include "serial_transport.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <climits>
#include <cstring>
#include <stdexcept>
#include <utility>

#include "esp32_protocol.hpp"

namespace uamc::physical_adapter
{
namespace
{

constexpr size_t kMaxLineLength = 128U;

bool baud_to_speed(int baud, speed_t & speed)
{
  switch (baud) {
    case 9600: speed = B9600; return true;
    case 19200: speed = B19200; return true;
    case 38400: speed = B38400; return true;
    case 57600: speed = B57600; return true;
    case 115200: speed = B115200; return true;
    case 230400: speed = B230400; return true;
    case 460800: speed = B460800; return true;
    case 921600: speed = B921600; return true;
    default: return false;
  }
}

std::string errno_message(const char * context, int err)
{
  return std::string(context) + ": " + std::strerror(err);
}

int remaining_poll_ms(SteadyClock::time_point deadline)
{
  const auto now = SteadyClock::now();
  if (now >= deadline) {
    return 0;
  }
  const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now);
  return static_cast<int>(std::clamp<int64_t>(remaining.count(), 1, INT_MAX));
}

}  // namespace

PosixSerialPort::PosixSerialPort(int fd, int wake_fd)
: fd_(fd), wake_fd_(wake_fd)
{
}

PosixSerialPort::~PosixSerialPort()
{
  ::close(fd_);
  ::close(wake_fd_);
}

std::unique_ptr<PosixSerialPort> PosixSerialPort::open(
  const std::string & device, int baud, std::string & error)
{
  if (device.empty()) {
    error = "serial device path is empty";
    return nullptr;
  }
  speed_t speed = B115200;
  if (!baud_to_speed(baud, speed)) {
    error = "unsupported serial baud rate";
    return nullptr;
  }

  const int fd = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) {
    error = errno_message("open serial device", errno);
    return nullptr;
  }

  if (::isatty(fd) != 1) {
    ::close(fd);
    error = "device is not a TTY";
    return nullptr;
  }

  // TIOCEXCL does not stop root, so the device is also locked advisorily. The lock lives as long
  // as the descriptor, that is, as long as the link. Every program that opens the car's port
  // (vehicle_link, physical_adapter, actuator_sweep) takes it, so they exclude each other.
  if (::flock(fd, LOCK_EX | LOCK_NB) != 0) {
    const int err = errno;
    ::close(fd);
    error = (err == EWOULDBLOCK) ?
      "serial device is locked by another program (flock): stop vehicle_link, physical_adapter, "
      "actuator_sweep or any other program using " + device :
      errno_message("lock serial device (flock)", err);
    return nullptr;
  }

  if (::ioctl(fd, TIOCEXCL) != 0) {
    const int err = errno;
    ::close(fd);
    error = errno_message("exclusive lock (TIOCEXCL)", err);
    return nullptr;
  }

  struct termios tio {};
  if (::tcgetattr(fd, &tio) != 0) {
    const int err = errno;
    ::close(fd);
    error = errno_message("tcgetattr", err);
    return nullptr;
  }

  ::cfmakeraw(&tio);
  ::cfsetispeed(&tio, speed);
  ::cfsetospeed(&tio, speed);
  tio.c_cflag = (tio.c_cflag & ~static_cast<tcflag_t>(CSIZE | PARENB | CSTOPB | CRTSCTS)) |
    CS8 | CLOCAL | CREAD;
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;

  if (::tcsetattr(fd, TCSANOW, &tio) != 0) {
    const int err = errno;
    ::close(fd);
    error = errno_message("tcsetattr", err);
    return nullptr;
  }

  const int wake_fd = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
  if (wake_fd < 0) {
    const int err = errno;
    ::close(fd);
    error = errno_message("eventfd", err);
    return nullptr;
  }

  return std::unique_ptr<PosixSerialPort>(new PosixSerialPort(fd, wake_fd));
}

void PosixSerialPort::discard_input()
{
  ::tcflush(fd_, TCIFLUSH);
}

ReadResult PosixSerialPort::read_byte(std::chrono::milliseconds timeout)
{
  const auto deadline = SteadyClock::now() + std::max(timeout, std::chrono::milliseconds(0));

  while (true) {
    const int poll_ms = (timeout.count() <= 0) ? 0 : remaining_poll_ms(deadline);
    struct pollfd fds[2];
    fds[0].fd = fd_;
    fds[0].events = POLLIN;
    fds[0].revents = 0;
    fds[1].fd = wake_fd_;
    fds[1].events = POLLIN;
    fds[1].revents = 0;

    const int rc = ::poll(fds, 2, poll_ms);
    if (rc < 0) {
      if (errno == EINTR) {
        continue;
      }
      return {ReadStatus::Error, 0, errno_message("poll read", errno)};
    }
    if (rc == 0) {
      return {ReadStatus::Timeout, 0, {}};
    }
    if ((fds[1].revents & POLLIN) != 0) {
      clear_wake();
      if (timeout.count() > 0 && (fds[0].revents & POLLIN) == 0) {
        return {ReadStatus::Timeout, 0, {}};
      }
    }
    if ((fds[0].revents & POLLIN) != 0) {
      uint8_t byte = 0;
      const ssize_t n = ::read(fd_, &byte, 1);
      if (n == 1) {
        return {ReadStatus::Ok, byte, {}};
      }
      if (n == 0) {
        return {ReadStatus::Eof, 0, {}};
      }
      if (errno == EINTR) {
        continue;
      }
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        if (timeout.count() <= 0 || SteadyClock::now() >= deadline) {
          return {ReadStatus::Timeout, 0, {}};
        }
        continue;
      }
      if (errno == EIO) {
        return {ReadStatus::Eof, 0, {}};
      }
      return {ReadStatus::Error, 0, errno_message("serial read", errno)};
    }
    if ((fds[0].revents & POLLHUP) != 0) {
      return {ReadStatus::Eof, 0, {}};
    }
    if ((fds[0].revents & (POLLERR | POLLNVAL)) != 0) {
      return {ReadStatus::Error, 0, "serial port poll error"};
    }
    if (timeout.count() <= 0 || SteadyClock::now() >= deadline) {
      return {ReadStatus::Timeout, 0, {}};
    }
  }
}

size_t PosixSerialPort::write_some(std::string_view data, std::string & error)
{
  const ssize_t n = ::write(fd_, data.data(), data.size());
  if (n > 0) {
    return static_cast<size_t>(n);
  }
  if (n == 0 || errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
    return 0;
  }
  error = errno_message("serial write", errno);
  return 0;
}

void PosixSerialPort::wait_writable(std::chrono::milliseconds timeout, std::string & error)
{
  struct pollfd fds[] = {{fd_, POLLIN | POLLOUT, 0}, {wake_fd_, POLLIN, 0}};
  const int rc = ::poll(fds, 2, static_cast<int>(std::min<int64_t>(timeout.count(), INT_MAX)));
  if (rc < 0 && errno != EINTR) {
    error = errno_message("poll write", errno);
  } else if (rc > 0) {
    if ((fds[0].revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
      error = "serial port disconnected during write";
    }
    if ((fds[1].revents & POLLIN) != 0) {
      clear_wake();
    }
  }
}

void PosixSerialPort::wake()
{
  const uint64_t one = 1;
  ssize_t n;
  do {
    n = ::write(wake_fd_, &one, sizeof(one));
  } while (n < 0 && errno == EINTR);
}

void PosixSerialPort::clear_wake()
{
  uint64_t count;
  const ssize_t ignored = ::read(wake_fd_, &count, sizeof(count));
  (void)ignored;
}

SerialTransport::SerialTransport(
  SerialTransportConfig config, PortFactory port_factory, ClockFn clock, LineSink * line_sink)
: config_(std::move(config)),
  neutral_packet_(encode_drive_command(config_.neutral_steering, config_.neutral_throttle)),
  port_factory_(std::move(port_factory)),
  clock_(std::move(clock)),
  line_sink_(line_sink)
{
  if (config_.device.empty()) {
    throw std::invalid_argument("serial device must be non-empty");
  }
  if (config_.baud <= 0) {
    throw std::invalid_argument("serial baud must be positive");
  }
  if (config_.handshake_timeout.count() <= 0 || config_.write_timeout.count() <= 0 ||
    config_.handshake_query_period.count() <= 0)
  {
    throw std::invalid_argument("serial timeouts must be positive");
  }
  if (!port_factory_) {
    port_factory_ = [](const std::string & device, int baud, std::string & err)
      -> std::unique_ptr<SerialPort> {
      return PosixSerialPort::open(device, baud, err);
    };
  }
  if (!clock_) {
    clock_ = []() {return SteadyClock::now();};
  }

  worker_ = std::thread([this]() {worker_loop();});
}

SerialTransport::~SerialTransport()
{
  close();
}

bool SerialTransport::submit(
  double steering, double throttle, SteadyClock::time_point deadline)
{
  const std::string packet = encode_drive_command(steering, throttle);
  std::lock_guard<std::mutex> lock(mutex_);
  if (!ready_ || closing_ || neutral_required_) {
    return false;
  }
  neutral_written_ = false;
  pending_ = PendingWrite{packet, deadline, generation_, false};
  wake_cv_.notify_one();
  return true;
}

bool SerialTransport::submit_neutral(SteadyClock::time_point deadline)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!ready_ || closing_) {
    return false;
  }
  queue_neutral_locked(deadline);
  return true;
}

void SerialTransport::queue_neutral_locked(SteadyClock::time_point deadline)
{
  neutral_required_ = true;
  neutral_written_ = false;
  pending_ = PendingWrite{neutral_packet_, deadline, ++generation_, true};
  wake_locked();
}

void SerialTransport::wake_locked()
{
  if (port_) {
    port_->wake();
  }
  wake_cv_.notify_one();
}

void SerialTransport::invalidate()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (ready_ && !closing_) {
    queue_neutral_locked(clock_() + config_.write_timeout);
  }
}

SerialTransportStatus SerialTransport::status() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return {
    ready_ && !closing_, closed_, failed_, ready_ && !closing_ && neutral_written_, error_,
    handshake_queries_, handshake_noise_lines_};
}

bool SerialTransport::is_ready() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return ready_ && !closing_;
}

bool SerialTransport::neutral_written() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return ready_ && !closing_ && neutral_written_;
}

uint64_t SerialTransport::write_epoch() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return write_epoch_;
}

std::string SerialTransport::status_error() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return error_;
}

void SerialTransport::close()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    closing_ = true;
    if (ready_) {
      queue_neutral_locked(clock_() + config_.write_timeout);
    } else {
      wake_locked();
    }
  }
  if (worker_.joinable()) {
    worker_.join();
  }
  std::lock_guard<std::mutex> lock(mutex_);
  closed_ = true;
}

void SerialTransport::forward_line(std::string_view line)
{
  if (line_sink_ != nullptr) {
    line_sink_->on_line(line, clock_());
  }
}

bool SerialTransport::perform_handshake(SerialPort & port, std::string & error)
{
  // What the kernel queued before this open (an earlier session, or the board's output while no
  // one listened) is not this session's. The query below makes the board speak again.
  port.discard_input();

  const auto deadline = clock_() + config_.handshake_timeout;
  auto next_query = clock_();
  std::string query_tail;  // the unsent rest of the query in flight
  std::string line;
  line.reserve(kMaxLineLength);
  uint32_t noise_lines = 0;

  const auto timeout_error = [&]() {
      std::lock_guard<std::mutex> lock(mutex_);
      return "handshake timeout (" + std::to_string(handshake_queries_) + " queries, " +
             std::to_string(handshake_noise_lines_) + " noise lines)";
    };

  while (true) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (closing_) {
        return false;
      }
    }

    const auto now = clock_();
    if (now >= deadline) {
      error = timeout_error();
      return false;
    }

    // The query goes out whole and on its own line: it is retried until the kernel took it, and
    // the next one waits for its period.
    if (query_tail.empty() && now >= next_query) {
      query_tail = std::string(kHandshakeQuery);
      next_query = now + config_.handshake_query_period;
      std::lock_guard<std::mutex> lock(mutex_);
      ++handshake_queries_;
    }
    if (!query_tail.empty()) {
      std::string write_error;
      const size_t written = port.write_some(query_tail, write_error);
      if (!write_error.empty()) {
        error = write_error;
        return false;
      }
      query_tail.erase(0, written);
    }

    auto slice = std::min(
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now),
      std::chrono::milliseconds(50));
    if (query_tail.empty()) {
      slice = std::min(
        slice, std::chrono::duration_cast<std::chrono::milliseconds>(
          std::max(next_query - now, SteadyClock::duration::zero())));
    }
    const ReadResult res = port.read_byte(std::max(slice, std::chrono::milliseconds(1)));

    if (res.status == ReadStatus::Timeout) {
      continue;
    }
    if (res.status == ReadStatus::Eof) {
      error = "serial EOF during handshake";
      return false;
    }
    if (res.status == ReadStatus::Error) {
      error = res.error.empty() ? "serial read error during handshake" : res.error;
      return false;
    }

    line.push_back(static_cast<char>(res.byte));
    if (line.size() > kMaxLineLength) {
      error = "oversized handshake line";
      return false;
    }

    if (res.byte == '\n') {
      const auto classified = classify_esp32_line(line);
      forward_line(std::string_view(line).substr(0, line.size() - 1));
      line.clear();
      switch (classified.kind) {
        case Esp32LineKind::ReadyDrive:
          if (!query_tail.empty()) {
            // Half a query is on the wire: the next write would run into it.
            error = "handshake query left unfinished";
            return false;
          }
          return true;
        case Esp32LineKind::TelemetryValid:
          continue;
        case Esp32LineKind::ReadyOldDrive:
          error = "firmware is the old LEGACY_PWM build (READY,UAMC,1,LEGACY_PWM); reflash the "
            "DRIVE build (UAMC_ENABLE_DRIVE=1, banner READY,UAMC,2,DRIVE)";
          return false;
        case Esp32LineKind::ReadySensors:
          error = "firmware in SENSORS mode (DRIVE required)";
          return false;
        case Esp32LineKind::Fault:
          error = "firmware fault: " + classified.detail;
          return false;
        case Esp32LineKind::TelemetryInvalid:
        case Esp32LineKind::Unknown:
          // ESP32 boot text, a partial first line, a corrupted frame: tolerated up to a limit.
          ++noise_lines;
          {
            std::lock_guard<std::mutex> lock(mutex_);
            handshake_noise_lines_ = noise_lines;
          }
          if (noise_lines > config_.max_handshake_noise_lines) {
            error = "unexpected handshake lines (" + std::to_string(noise_lines) +
              " before any banner)";
            return false;
          }
          continue;
      }
    }
  }
}

bool SerialTransport::drain_active_rx(
  SerialPort & port, std::string & rx_line, std::string & error)
{
  // Bound each pass, but do not start TX with unread bytes already available.
  for (int i = 0; i < 256; ++i) {
    const ReadResult res = port.read_byte(std::chrono::milliseconds(0));
    if (res.status == ReadStatus::Timeout) {
      return true;
    }
    if (res.status == ReadStatus::Eof) {
      error = "serial link disconnected (EOF)";
      return false;
    }
    if (res.status == ReadStatus::Error) {
      error = res.error.empty() ? "serial read error" : res.error;
      return false;
    }

    if (res.byte == '\n') {
      const auto classified = classify_esp32_line(rx_line);
      forward_line(rx_line);
      rx_line.clear();
      if (classified.kind == Esp32LineKind::Fault) {
        error = "firmware fault: " + classified.detail;
        return false;
      }
      if (classified.kind == Esp32LineKind::ReadyDrive ||
        classified.kind == Esp32LineKind::ReadyOldDrive)
      {
        error = "ESP32 repeated READY; restart required";
        return false;
      }
      if (classified.kind == Esp32LineKind::ReadySensors) {
        error = "firmware switched to SENSORS mode";
        return false;
      }
    } else {
      rx_line.push_back(static_cast<char>(res.byte));
      if (rx_line.size() >= kMaxLineLength) {
        error = "oversized active serial line";
        return false;
      }
    }
  }
  return false;
}

void SerialTransport::write_frame(
  SerialPort & port, const PendingWrite & item, std::string & rx_line, std::string & error)
{
  const auto deadline = std::min(item.deadline, clock_() + config_.write_timeout);
  size_t offset = 0;
  const auto can_write = [&]() {
      const auto now = clock_();
      if (item.generation != generation_ || (closing_ && !ready_)) {
        if (offset != 0) {
          error = "partial serial frame invalidated";
        }
        return false;
      }
      if (now >= deadline) {
        if (offset != 0) {
          error = "partial serial frame expired";
        } else if (item.neutral || deadline < item.deadline) {
          error = "serial write timeout";
        }
        return false;
      }
      return true;
    };

  while (true) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!can_write()) {
        return;
      }
    }
    if (!drain_active_rx(port, rx_line, error)) {
      if (!error.empty()) {
        return;
      }
      continue;
    }
    // A firmware control record (READY/FAULT) split across RX reads inhibits
    // TX until the record completes, fails, or the write budget expires.
    while (is_incomplete_control_record(rx_line)) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!can_write()) {
          return;
        }
      }
      const auto wait_now = clock_();
      if (wait_now >= deadline) {
        error = "serial write timeout awaiting firmware control record";
        return;
      }
      const auto remaining =
        std::chrono::duration_cast<std::chrono::milliseconds>(deadline - wait_now);
      const ReadResult res = port.read_byte(std::min(remaining, std::chrono::milliseconds(50)));
      if (res.status == ReadStatus::Timeout) {
        continue;
      }
      if (res.status == ReadStatus::Eof) {
        error = "serial link disconnected (EOF)";
        return;
      }
      if (res.status == ReadStatus::Error) {
        error = res.error.empty() ? "serial read error" : res.error;
        return;
      }
      if (res.byte != '\n') {
        rx_line.push_back(static_cast<char>(res.byte));
        if (rx_line.size() > kMaxLineLength) {
          error = "oversized active serial line";
          return;
        }
      } else {
        // The line is complete: every path hands the sink and the classifier the line without
        // its '\n' (see LineSink::on_line).
        const auto classified = classify_esp32_line(rx_line);
        forward_line(rx_line);
        rx_line.clear();
        switch (classified.kind) {
          case Esp32LineKind::Fault:
            error = "firmware fault: " + classified.detail;
            return;
          case Esp32LineKind::ReadyDrive:
          case Esp32LineKind::ReadyOldDrive:
            error = "ESP32 repeated READY; restart required";
            return;
          case Esp32LineKind::ReadySensors:
            error = "firmware switched to SENSORS mode";
            return;
          default:
            break;
        }
      }
    }
    size_t n = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      // Invalidation and the nonblocking syscall share an ordering point.
      if (!can_write()) {
        return;
      }
      n = port.write_some(std::string_view(item.packet).substr(offset), error);
      offset += n;
      if (offset == item.packet.size()) {
        if (item.neutral) {
          neutral_required_ = false;
          neutral_written_ = true;
        }
        ++write_epoch_;
        return;
      }
    }
    if (!error.empty()) {
      return;
    }
    if (n == 0) {
      const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - clock_());
      if (remaining.count() > 0) {
        port.wait_writable(remaining, error);
        if (!error.empty()) {
          return;
        }
      }
    }
  }
}

void SerialTransport::worker_loop()
{
  std::string failure_reason;
  bool link_reported = false;
  try {
    auto opened = port_factory_(config_.device, config_.baud, failure_reason);
    if (!opened) {
      if (failure_reason.empty()) {
        failure_reason = "unable to open serial device";
      }
    } else {
      auto & port = *opened;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        port_ = std::move(opened);
      }
      if (line_sink_ != nullptr) {
        line_sink_->on_link_up(clock_());
        link_reported = true;
      }

      if (perform_handshake(port, failure_reason)) {
        std::string rx_line;
        rx_line.reserve(kMaxLineLength);
        write_frame(
          port, {neutral_packet_, clock_() + config_.write_timeout, 0, true},
          rx_line, failure_reason);
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (failure_reason.empty() && !closing_) {
            ready_ = true;
            error_.clear();
          }
        }

        // The idle read keeps going without the 10 ms pause while a pass left bytes behind, so
        // a telemetry stream near the line rate is never read slower than it arrives.
        bool more_rx = false;
        while (failure_reason.empty()) {
          std::optional<PendingWrite> item;
          {
            std::unique_lock<std::mutex> lock(mutex_);
            wake_cv_.wait_for(
              lock, more_rx ? std::chrono::milliseconds(0) : std::chrono::milliseconds(10),
              [this]() {return closing_ || pending_.has_value();});
            if (closing_ && !pending_) {
              break;
            }
            item = std::move(pending_);
            pending_.reset();
          }
          if (item) {
            write_frame(port, *item, rx_line, failure_reason);
            more_rx = false;
          } else {
            more_rx = !drain_active_rx(port, rx_line, failure_reason);
          }
        }
      }
    }
  } catch (const std::exception & exc) {
    failure_reason = exc.what();
  }

  std::string down_reason;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ready_ = false;
    pending_.reset();
    if (!failure_reason.empty()) {
      failed_ = true;
      error_ = "Serial link unavailable: " + failure_reason;
    } else {
      error_ = "Serial link closed";
    }
    down_reason = error_;
    // If any bytes of a stale frame were accepted, close without sending even a newline.
    port_.reset();
  }

  // Only after the state above is final, and with its outcome in hand: the sink is told why the
  // link ended and never has to call back into a transport that may be mid-destruction.
  if (link_reported) {
    try {
      line_sink_->on_link_down(down_reason);
    } catch (...) {
      // The sink must not hide the failure that ended the link.
    }
  }
}

}  // namespace uamc::physical_adapter
