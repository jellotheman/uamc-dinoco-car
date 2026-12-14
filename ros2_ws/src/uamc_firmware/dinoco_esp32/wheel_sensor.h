#pragma once

#include <cstdint>
#include <cstdlib>

#include "telemetry.h"

namespace dinoco {

class WheelSensor {
 public:
  static constexpr int64_t kPeriodUs = 10000;
  // Dinoco saw 30–42 ms loop gaps on 2026-12-14. Half a turn is
  // 2048 / 18432 = 0.111 m: 653 ms at 0.17 m/s, 111 ms at 1 m/s.
  static constexpr int64_t kMaxGapUs = 10 * kPeriodUs;
  static constexpr uint8_t kStatusAngleReg = 0x0B;

  enum class State { uninitialized, fault, tracking };

  State state() const { return state_; }
  bool hasBaseline() const { return has_baseline_; }

  void reset() {
    state_ = State::uninitialized;
    has_baseline_ = false;
    previous_angle_ = 0;
    previous_us_ = 0;
  }

  template <typename ReadFn, typename WatchdogFn>
  WheelSample poll(int64_t sample_us, bool bus_ready, ReadFn&& read_reg,
                   WatchdogFn&& check_watchdog) {
    WheelSample sample;
    sample.sample_us = sample_us;
    sample.state = 'E';
    sample.status = -1;
    sample.angle = -1;
    sample.delta = 0;

    uint8_t bytes[3]{};
    bool read_ok = false;
    if (bus_ready) {
      check_watchdog();
      read_ok = read_reg(kStatusAngleReg, bytes, sizeof(bytes));
      check_watchdog();
    }

    if (read_ok) {
      sample.status = bytes[0] & kMagnetMask;
      sample.angle = ((bytes[1] & 0x0F) << 8) | bytes[2];
      if (sample.status == kMagnetInRange) {
        sample.state = 'B';
        const int change = sample.angle - previous_angle_;
        if (has_baseline_ && sample_us > previous_us_ &&
            (sample_us - previous_us_) <= kMaxGapUs &&
            std::abs(change) != kWheelCounts / 2) {
          // Reconstruct the signed motion over the shortest arc.
          int delta = change;
          if (delta > kWheelCounts / 2) {
            delta -= kWheelCounts;
          } else if (delta < -kWheelCounts / 2) {
            delta += kWheelCounts;
          }
          sample.delta = delta;
          sample.state = 'V';
        }
        previous_angle_ = sample.angle;
        previous_us_ = sample_us;
        has_baseline_ = true;
        state_ = State::tracking;
        return sample;
      }
      sample.state = 'M';
    }

    has_baseline_ = false;
    previous_us_ = 0;
    state_ = State::fault;
    return sample;
  }

 private:
  State state_ = State::uninitialized;
  bool has_baseline_ = false;
  int previous_angle_ = 0;
  int64_t previous_us_ = 0;
};

}  // namespace dinoco
