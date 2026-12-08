#pragma once

#include <cstdint>

#include "telemetry.h"

namespace dinoco {

class ImuSensor {
 public:
  static constexpr int64_t kPeriodUs = 20000;
  // The BNO055 reports all-zero data for about 2 s after power-on (bench note).
  static constexpr int64_t kPowerOnDelayUs = 2000000;
  static constexpr int64_t kRetryDelayUs = 1000000;
  static constexpr int64_t kConfigDelayUs = 25000;
  static constexpr int64_t kStartDelayUs = 100000;

  static constexpr uint8_t kChipIdReg = 0x00;
  static constexpr uint8_t kChipIdValue = 0xA0;
  static constexpr uint8_t kPageIdReg = 0x07;
  static constexpr uint8_t kAccDataReg = 0x08;
  static constexpr uint8_t kSysStatusReg = 0x39;
  static constexpr uint8_t kUnitsReg = 0x3B;
  static constexpr uint8_t kModeReg = 0x3D;
  static constexpr uint8_t kUnitsValue = 0x02;  // m/s^2 and rad/s.
  static constexpr uint8_t kConfigMode = 0x00;
  static constexpr uint8_t kAccelGyroMode = 0x05;
  static constexpr uint8_t kRunningWithoutFusion = 6;

  enum class State { identify, configure, units, start, sample };

  State state() const { return state_; }
  int64_t stepDueUs() const { return step_due_us_; }

  void scheduleBootDelay(int64_t now_us) {
    boot_ready_us_ = now_us + kPowerOnDelayUs;
    state_ = State::identify;
    step_due_us_ = boot_ready_us_;
  }

  void onBusRecovered(int64_t now_us) {
    state_ = State::identify;
    step_due_us_ = (now_us < boot_ready_us_) ? boot_ready_us_ : now_us;
  }

  // Advances at most one configuration step per loop iteration.
  template <typename ReadFn, typename WriteFn, typename NowFn, typename WatchdogFn>
  void stepConfig(int64_t now_us, bool bus_ready, ReadFn&& read_reg,
                  WriteFn&& write_reg, NowFn&& now_fn,
                  WatchdogFn&& check_watchdog) {
    if (!bus_ready || state_ == State::sample || now_us < step_due_us_) {
      return;
    }

    auto bounded_write = [&](uint8_t reg, uint8_t value) {
      check_watchdog();
      const bool ok = write_reg(reg, value);
      check_watchdog();
      return ok;
    };

    auto bounded_read = [&](uint8_t reg, uint8_t* bytes, size_t length) {
      check_watchdog();
      const bool ok = read_reg(reg, bytes, length);
      check_watchdog();
      return ok;
    };

    switch (state_) {
      case State::identify: {
        uint8_t chip_id = 0;
        if (bounded_write(kPageIdReg, 0) &&
            bounded_read(kChipIdReg, &chip_id, 1) && chip_id == kChipIdValue) {
          state_ = State::configure;
          return;
        }
        break;
      }
      case State::configure:
        if (bounded_write(kModeReg, kConfigMode)) {
          state_ = State::units;
          step_due_us_ = now_fn() + kConfigDelayUs;
          return;
        }
        break;
      case State::units:
        if (bounded_write(kUnitsReg, kUnitsValue)) {
          state_ = State::start;
          return;
        }
        break;
      case State::start:
        if (bounded_write(kModeReg, kAccelGyroMode)) {
          state_ = State::sample;
          step_due_us_ = now_fn() + kStartDelayUs;
          return;
        }
        break;
      case State::sample:
        return;
    }
    scheduleRetry(now_fn());
  }

  template <typename ReadFn, typename NowFn, typename WatchdogFn>
  ImuSample poll(int64_t now_us, bool bus_ready, ReadFn&& read_reg,
                 NowFn&& now_fn, WatchdogFn&& check_watchdog) {
    ImuSample sample;
    sample.sample_us = now_us;
    sample.valid = false;

    if (!bus_ready || state_ != State::sample || now_us < step_due_us_) {
      return sample;
    }

    auto bounded_read = [&](uint8_t reg, uint8_t* bytes, size_t length) {
      check_watchdog();
      const bool ok = read_reg(reg, bytes, length);
      check_watchdog();
      return ok;
    };

    uint8_t status[5]{};
    // SYS_STATUS through OPR_MODE. Detect resets and wrong units even if the chip ACKs.
    if (bounded_read(kSysStatusReg, status, sizeof(status)) &&
        status[0] == kRunningWithoutFusion && status[1] == 0 &&
        status[2] == kUnitsValue && status[4] == kAccelGyroMode) {
      uint8_t raw[18]{};
      sample.sample_us = now_fn();
      if (bounded_read(kAccDataReg, raw, sizeof(raw))) {
        sample.valid = true;
        sample.ax = signedLittleEndian(raw);
        sample.ay = signedLittleEndian(raw + 2);
        sample.az = signedLittleEndian(raw + 4);
        sample.gx = signedLittleEndian(raw + 12);
        sample.gy = signedLittleEndian(raw + 14);
        sample.gz = signedLittleEndian(raw + 16);
        return sample;
      }
    }

    scheduleRetry(now_fn());
    return sample;
  }

 private:
  void scheduleRetry(int64_t now_us) {
    state_ = State::identify;
    step_due_us_ = now_us + kRetryDelayUs;
  }

  State state_ = State::identify;
  int64_t boot_ready_us_ = kPowerOnDelayUs;
  int64_t step_due_us_ = kPowerOnDelayUs;
};

}  // namespace dinoco
