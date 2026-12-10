#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <deque>
#include <string>
#include <utility>
#include <vector>

#include "Arduino.h"
#include "ESP32Servo.h"
#include "../dinoco_esp32/config.h"
#include "../dinoco_esp32/legacy_pwm.h"

namespace sim {

class SimPlatform {
 public:
  bool bus_begin_succeeds = true;
  int bus_begin_attempts = 0;
  bool bus_configured = false;

  bool wheel_present = true;
  uint8_t wheel_status = 0x20;
  uint16_t wheel_angle = 0;

  bool imu_present = true;
  bool imu_fail_next_write = false;
  bool imu_fail_status_read = false;
  bool imu_fail_data_read = false;
  bool imu_auto_status = true;
  std::array<uint8_t, 256> imu_regs{};
  std::vector<std::pair<uint8_t, uint8_t>> imu_writes;

  int64_t bus_begin_latency_us = 0;
  int64_t i2c_op_latency_us = 0;
  std::vector<int64_t> watchdog_checks;

  size_t tx_capacity = 256;
  std::string tx_pending;
  std::string tx_transcript;
  std::deque<uint8_t> rx_queue;

  SimPlatform() { reset(); }

  void reset() {
    mock_arduino::resetClock(0);
    mock_servo::registry().reset();
    bus_begin_succeeds = true;
    bus_begin_attempts = 0;
    bus_configured = false;

    wheel_present = true;
    wheel_status = 0x20;
    wheel_angle = 0;

    imu_present = true;
    imu_fail_next_write = false;
    imu_fail_status_read = false;
    imu_fail_data_read = false;
    imu_auto_status = true;
    imu_regs.fill(0);
    imu_regs[0x00] = 0xA0;  // CHIP_ID
    imu_writes.clear();

    bus_begin_latency_us = 0;
    i2c_op_latency_us = 0;
    watchdog_checks.clear();

    tx_capacity = 256;
    tx_pending.clear();
    tx_transcript.clear();
    rx_queue.clear();
  }

  void setImuSamples(int16_t ax, int16_t ay, int16_t az, int16_t gx,
                     int16_t gy, int16_t gz) {
    auto write16 = [&](size_t reg, int16_t val) {
      const uint16_t u = static_cast<uint16_t>(val);
      imu_regs[reg] = static_cast<uint8_t>(u & 0xFF);
      imu_regs[reg + 1] = static_cast<uint8_t>((u >> 8) & 0xFF);
    };
    write16(0x08, ax);
    write16(0x0A, ay);
    write16(0x0C, az);
    write16(0x14, gx);
    write16(0x16, gy);
    write16(0x18, gz);
  }

  void injectRx(const std::string& bytes) {
    for (unsigned char c : bytes) {
      rx_queue.push_back(c);
    }
  }

  void drainTx(size_t max_bytes = SIZE_MAX) {
    const size_t n = std::min(max_bytes, tx_pending.size());
    tx_pending.erase(0, n);
  }

  int64_t nowUs() const { return mock_arduino::clockUs(); }

  void checkWatchdog() {
    watchdog_checks.push_back(mock_arduino::clockUs());
#if UAMC_ENABLE_LEGACY_PWM
    pwm_.checkWatchdog();
#endif
  }

  bool beginPwm() {
#if UAMC_ENABLE_LEGACY_PWM
    return pwm_.begin();
#else
    return true;
#endif
  }

  bool pwmReady() const {
#if UAMC_ENABLE_LEGACY_PWM
    return pwm_.ready();
#else
    return false;
#endif
  }

  bool takePwmQuery() {
#if UAMC_ENABLE_LEGACY_PWM
    return pwm_.takeQuery();
#else
    return false;
#endif
  }

  void receivePwmByte(char byte) {
#if UAMC_ENABLE_LEGACY_PWM
    pwm_.receive(byte);
#else
    (void)byte;
#endif
  }

  bool beginBus() {
    bus_begin_attempts++;
    mock_arduino::advanceUs(bus_begin_latency_us);
    if (!bus_begin_succeeds) {
      return false;
    }
    bus_configured = true;
    return true;
  }

  bool readWheel(uint8_t reg, uint8_t* bytes, size_t length) {
    mock_arduino::advanceUs(i2c_op_latency_us);
    if (!bus_configured || !wheel_present || reg != 0x0B || length != 3) {
      return false;
    }
    bytes[0] = wheel_status;
    bytes[1] = static_cast<uint8_t>((wheel_angle >> 8) & 0x0F);
    bytes[2] = static_cast<uint8_t>(wheel_angle & 0xFF);
    return true;
  }

  bool readImu(uint8_t reg, uint8_t* bytes, size_t length) {
    mock_arduino::advanceUs(i2c_op_latency_us);
    if (!bus_configured || !imu_present ||
        static_cast<size_t>(reg) + length > imu_regs.size()) {
      return false;
    }
    if (reg == 0x39 && imu_fail_status_read) {
      imu_fail_status_read = false;
      return false;
    }
    if (reg == 0x08 && imu_fail_data_read) {
      imu_fail_data_read = false;
      return false;
    }
    std::memcpy(bytes, imu_regs.data() + reg, length);
    return true;
  }

  bool writeImu(uint8_t reg, uint8_t value) {
    mock_arduino::advanceUs(i2c_op_latency_us);
    if (!bus_configured || !imu_present) {
      return false;
    }
    if (imu_fail_next_write) {
      imu_fail_next_write = false;
      return false;
    }
    imu_writes.emplace_back(reg, value);
    imu_regs[reg] = value;
    if (imu_auto_status && reg == 0x3D) {
      imu_regs[0x39] = (value == 0x05) ? 6 : 0;
    }
    return true;
  }

  int serialAvailable() const { return static_cast<int>(rx_queue.size()); }

  int serialRead() {
    if (rx_queue.empty()) {
      return -1;
    }
    const uint8_t c = rx_queue.front();
    rx_queue.pop_front();
    return static_cast<int>(c);
  }

  int serialAvailableForWrite() const {
    if (tx_pending.size() >= tx_capacity) {
      return 0;
    }
    return static_cast<int>(tx_capacity - tx_pending.size());
  }

  size_t serialWrite(const uint8_t* data, size_t length) {
    const size_t space = static_cast<size_t>(serialAvailableForWrite());
    const size_t n = std::min(length, space);
    tx_pending.append(reinterpret_cast<const char*>(data), n);
    tx_transcript.append(reinterpret_cast<const char*>(data), n);
    return n;
  }

 private:
#if UAMC_ENABLE_LEGACY_PWM
  LegacyPwm pwm_;
#endif
};

}  // namespace sim
