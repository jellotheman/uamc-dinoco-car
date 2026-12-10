// A pseudo-terminal pair that stands in for a serial device in tests. The slave side is the
// device path the code under test opens; the test drives the master side.
#pragma once

#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <thread>

namespace uamc::test
{

class PtyPair
{
public:
  PtyPair()
  {
    char slave_name[256] = {};
    int slave_fd = -1;
    if (::openpty(&master_fd_, &slave_fd, slave_name, nullptr, nullptr) != 0) {
      throw std::runtime_error("openpty failed");
    }
    struct termios tio {};
    if (::tcgetattr(slave_fd, &tio) == 0) {
      ::cfmakeraw(&tio);
      ::tcsetattr(slave_fd, TCSANOW, &tio);
    }
    ::close(slave_fd);

    const int flags = ::fcntl(master_fd_, F_GETFL, 0);
    if (flags >= 0) {
      ::fcntl(master_fd_, F_SETFL, flags | O_NONBLOCK);
    }
    slave_path_ = slave_name;
  }

  ~PtyPair()
  {
    close_master();
  }

  PtyPair(const PtyPair &) = delete;
  PtyPair & operator=(const PtyPair &) = delete;

  const std::string & slave_path() const {return slave_path_;}
  int master_fd() const {return master_fd_;}

  void close_master()
  {
    if (master_fd_ >= 0) {
      ::close(master_fd_);
      master_fd_ = -1;
    }
  }

  bool write_all(const std::string & text, std::chrono::milliseconds timeout = std::chrono::milliseconds(500))
  {
    if (master_fd_ < 0) {
      return false;
    }
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    size_t offset = 0;
    while (offset < text.size()) {
      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline) {
        return false;
      }
      const int wait_ms = static_cast<int>(
        std::max<int64_t>(
          1, std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count()));
      struct pollfd pfd {};
      pfd.fd = master_fd_;
      pfd.events = POLLOUT;
      const int rc = ::poll(&pfd, 1, wait_ms);
      if (rc <= 0) {
        return false;
      }
      const ssize_t n = ::write(master_fd_, text.data() + offset, text.size() - offset);
      if (n > 0) {
        offset += static_cast<size_t>(n);
      }
    }
    return true;
  }

  bool read_line(std::string & out, std::chrono::milliseconds timeout = std::chrono::milliseconds(1000))
  {
    out.clear();
    if (master_fd_ < 0) {
      return false;
    }
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (true) {
      const auto newline_pos = rx_buffer_.find('\n');
      if (newline_pos != std::string::npos) {
        out = rx_buffer_.substr(0, newline_pos + 1);
        rx_buffer_.erase(0, newline_pos + 1);
        return true;
      }

      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline) {
        return false;
      }
      const int wait_ms = static_cast<int>(
        std::max<int64_t>(
          1, std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count()));
      struct pollfd pfd {};
      pfd.fd = master_fd_;
      pfd.events = POLLIN;
      const int rc = ::poll(&pfd, 1, wait_ms);
      if (rc < 0) {
        if (errno == EINTR) {
          continue;
        }
        return false;
      }
      if (rc == 0) {
        return false;
      }
      if ((pfd.revents & POLLIN) == 0) {
        // Before the transport worker opens the slave PTY, master reports POLLHUP.
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        continue;
      }
      char buf[128];
      const ssize_t n = ::read(master_fd_, buf, sizeof(buf));
      if (n > 0) {
        rx_buffer_.append(buf, static_cast<size_t>(n));
      } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR || errno == EIO)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      } else {
        return false;
      }
    }
  }

private:
  int master_fd_{-1};
  std::string slave_path_;
  std::string rx_buffer_;
};

}  // namespace uamc::test
