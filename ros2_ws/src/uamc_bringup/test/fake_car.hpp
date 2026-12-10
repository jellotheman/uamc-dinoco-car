// A fake drive firmware and car for the actuator_sweep tests: a PTY plays the ESP32 (LEGACY_PWM
// banner, I1/W1 telemetry in real time, the 300 ms watchdog) and a first-order model turns the
// last drive frame it received into wheel speed and yaw rate, so the tool sees what it would see
// on the car. Every received S frame is kept with its arrival time.
#pragma once

#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "esp32_protocol.hpp"
#include "pty_pair.hpp"

namespace uamc::test
{

struct ReceivedCommand
{
  int64_t ns;  // host steady clock
  double steer;
  double throttle;
  bool valid;  // false when the line was not a well-formed S frame
};

inline int64_t steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

class FakeCar
{
public:
  // Model constants. Speed follows throttle above 0.15 with a lag; steering is positive right
  // like the legacy firmware, so a positive command yaws the car clockwise (negative yaw rate).
  static constexpr double kWheelbase = 0.232;
  static constexpr double kMPerCount = 1.4551e-5;
  static constexpr double kGyroScale = 1.07;
  static constexpr double kSpeedPerThrottle = 2.5;
  static double speed_for_throttle(double throttle) {return std::max(0.0, throttle - 0.15) * kSpeedPerThrottle;}
  static double steer_angle(double steer) {return -0.5 * steer;}  // rad, positive left

  FakeCar() = default;
  ~FakeCar() {stop();}

  const std::string & path() const {return pty_.slave_path();}

  // Scenario switches, safe to flip while running.
  std::atomic<bool> send_banner{true};
  std::atomic<bool> sensors_banner{false};   // the wrong firmware
  std::atomic<bool> send_telemetry{true};
  std::atomic<bool> stall_wheel{false};
  std::atomic<bool> stall_imu{false};
  std::atomic<double> speed_override{-1.0};  // >= 0 replaces the modelled speed
  std::atomic<bool> repeat_banner{false};    // one more banner, as after a reset
  std::atomic<bool> hang_up{false};          // closes the master (the cable is pulled)

  void start()
  {
    running_ = true;
    thread_ = std::thread([this]() {loop();});
  }

  void stop()
  {
    running_ = false;
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  std::vector<ReceivedCommand> commands() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return commands_;
  }

  // Time of the first valid command with throttle above `min`, or -1.
  int64_t first_motion_ns(double min = 0.0) const
  {
    for (const auto & c : commands()) {
      if (c.valid && c.throttle > min) {
        return c.ns;
      }
    }
    return -1;
  }

  // The time of the first throttle frame after `after_ns`, or -1.
  int64_t first_motion_ns_after(int64_t after_ns) const
  {
    for (const auto & c : commands()) {
      if (c.valid && c.throttle > 0.0 && c.ns > after_ns) {
        return c.ns;
      }
    }
    return -1;
  }

  bool moved() const {return first_motion_ns() >= 0;}

  bool wait_for_motion(std::chrono::milliseconds timeout, double min = 0.0) const
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (first_motion_ns(min) >= 0) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
  }

  // The time of the first valid neutral frame (throttle 0) after `after_ns`, or -1.
  int64_t first_neutral_after(int64_t after_ns) const
  {
    for (const auto & c : commands()) {
      if (c.valid && c.ns > after_ns && c.throttle == 0.0) {
        return c.ns;
      }
    }
    return -1;
  }

private:
  static std::string frame(const std::string & payload)
  {
    char crc[8];
    std::snprintf(
      crc, sizeof(crc), ",%04X\n",
      static_cast<unsigned>(uamc::physical_adapter::crc16_ccitt_false(payload)));
    return payload + crc;
  }

  void write_text(const std::string & text) {pty_.write_all(text, std::chrono::milliseconds(50));}

  void read_commands()
  {
    char chunk[256];
    while (true) {
      const ssize_t n = ::read(pty_.master_fd(), chunk, sizeof(chunk));
      if (n <= 0) {
        break;
      }
      rx_.append(chunk, static_cast<size_t>(n));
    }
    size_t newline;
    while ((newline = rx_.find('\n')) != std::string::npos) {
      const std::string line = rx_.substr(0, newline);
      rx_.erase(0, newline + 1);
      ReceivedCommand command{steady_ns(), 0.0, 0.0, false};
      double steer = 0.0;
      double throttle = 0.0;
      char tail = 0;
      if (std::sscanf(line.c_str(), "S,%lf,%lf%c", &steer, &throttle, &tail) == 2) {
        command.steer = steer;
        command.throttle = throttle;
        command.valid = true;
        steer_ = steer;
        throttle_ = throttle;
        last_command_ns_ = command.ns;
      }
      std::lock_guard<std::mutex> lock(mutex_);
      commands_.push_back(command);
    }
  }

  bool slave_open() const
  {
    struct pollfd pfd {pty_.master_fd(), POLLIN, 0};
    return ::poll(&pfd, 1, 0) >= 0 && (pfd.revents & POLLHUP) == 0;
  }

  void loop()
  {
    while (running_ && !slave_open()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    if (!running_) {
      return;
    }
    const std::string ready = sensors_banner ? "READY,UAMC,1,SENSORS\n" : "READY,UAMC,1,LEGACY_PWM\n";
    if (send_banner) {
      write_text(ready);
    }
    const int64_t start = steady_ns();
    auto next = std::chrono::steady_clock::now();
    int tick = 0;
    int wheel_seq = 0;
    int imu_seq = 0;
    int raw = 2000;
    double speed = 0.0;
    while (running_) {
      if (hang_up) {
        pty_.close_master();
        return;
      }
      read_commands();
      const int64_t now = steady_ns();
      // The firmware's watchdog: 300 ms without a valid frame is neutral.
      if (last_command_ns_ == 0 || now - last_command_ns_ > 300'000'000) {
        steer_ = 0.0;
        throttle_ = 0.0;
      }
      speed += (speed_for_throttle(throttle_) - speed) * (0.01 / 0.3);
      const double reported = speed_override >= 0.0 ? speed_override.load() : speed;
      const double yaw_rate = reported * std::tan(steer_angle(steer_)) / kWheelbase;
      if (repeat_banner.exchange(false)) {
        write_text(ready);
      }
      if (send_telemetry) {
        const int64_t us = 1'000'000 + (now - start) / 1000;
        if (!stall_wheel) {
          // Forward_sign -1: the counts fall while the car rolls forward.
          const int delta = wheel_seq == 0 ? 0 : -static_cast<int>(std::lround(reported * 0.01 / kMPerCount));
          raw = ((raw + delta) % 4096 + 4096) % 4096;
          write_text(
            frame(
              "W1," + std::to_string(wheel_seq) + "," + std::to_string(us) + "," +
              (wheel_seq == 0 ? "B" : "V") + ",32," + std::to_string(raw) + "," +
              std::to_string(delta)));
          ++wheel_seq;
        }
        if (tick % 2 == 0 && !stall_imu) {
          // gyro LSB = 1/900 rad/s; the bridge multiplies z by the profile's 1.07
          const int gz = static_cast<int>(std::lround(yaw_rate / kGyroScale * 900.0)) + 1;
          write_text(
            frame(
              "I1," + std::to_string(imu_seq) + "," + std::to_string(us) + ",1,0,0,981,0,0," +
              std::to_string(gz)));
          ++imu_seq;
        }
      }
      ++tick;
      next += std::chrono::milliseconds(10);
      std::this_thread::sleep_until(next);
    }
  }

  PtyPair pty_;
  std::atomic<bool> running_{false};
  std::thread thread_;
  mutable std::mutex mutex_;
  std::vector<ReceivedCommand> commands_;
  std::string rx_;
  double steer_{0.0};
  double throttle_{0.0};
  int64_t last_command_ns_{0};
};

}  // namespace uamc::test
