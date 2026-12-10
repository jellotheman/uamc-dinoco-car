#pragma once

#include <cstddef>
#include <cstdint>

#include "bus_state.h"
#include "imu_sensor.h"
#include "telemetry.h"
#include "wheel_sensor.h"

namespace dinoco {

template <typename Platform>
class DinocoController {
 public:
  explicit DinocoController(Platform& platform) : platform_(platform) {}

  void setup(bool legacy_pwm_enabled) {
    legacy_pwm_enabled_ = legacy_pwm_enabled;
    announced_ready_ = false;
    banner_wanted_ = false;
    wheel_sequence_ = 0;
    imu_sequence_ = 0;
    next_wheel_us_ = 0;
    next_imu_us_ = 0;
    wheel_.reset();

    if (legacy_pwm_enabled_) {
      if (!platform_.beginPwm()) {
        constexpr char kFaultBanner[] = "FAULT,UAMC,1,PWM_ATTACH\n";
        sendFrame(kFaultBanner, static_cast<int>(sizeof(kFaultBanner) - 1));
      }
    } else {
      constexpr char kSensorsBanner[] = "READY,UAMC,1,SENSORS\n";
      sendFrame(kSensorsBanner, static_cast<int>(sizeof(kSensorsBanner) - 1));
    }

    const int64_t now_us = platform_.nowUs();
    bus_.update(
        now_us, [&]() { return platform_.beginBus(); },
        [&]() { platform_.checkWatchdog(); });
    // Allow the BNO055 time to power on before probing.
    imu_.scheduleBootDelay(now_us);
  }

  void step() {
    serviceSerial();

    const int64_t bus_us = platform_.nowUs();
    if (bus_.update(
            bus_us, [&]() { return platform_.beginBus(); },
            [&]() { platform_.checkWatchdog(); })) {
      wheel_.reset();
      imu_.onBusRecovered(bus_us);
    }

    const int64_t wheel_us = platform_.nowUs();
    if (wheel_us >= next_wheel_us_) {
      next_wheel_us_ = nextDeadline(next_wheel_us_, wheel_us, WheelSensor::kPeriodUs);
      const WheelSample sample = wheel_.poll(
          wheel_us, bus_.ready(),
          [&](uint8_t reg, uint8_t* bytes, size_t length) {
            return platform_.readWheel(reg, bytes, length);
          },
          [&]() { platform_.checkWatchdog(); });
      char frame[88];
      const int length =
          formatWheelFrame(frame, sizeof(frame), wheel_sequence_++, sample);
      sendFrame(frame, length);
    }

    const int64_t imu_us = platform_.nowUs();
    if (imu_us >= next_imu_us_) {
      next_imu_us_ = nextDeadline(next_imu_us_, imu_us, ImuSensor::kPeriodUs);
      const ImuSample sample = imu_.poll(
          imu_us, bus_.ready(),
          [&](uint8_t reg, uint8_t* bytes, size_t length) {
            return platform_.readImu(reg, bytes, length);
          },
          [&]() { return platform_.nowUs(); },
          [&]() { platform_.checkWatchdog(); });
      char frame[110];
      const int length =
          formatImuFrame(frame, sizeof(frame), imu_sequence_++, sample);
      sendFrame(frame, length);
    }

    imu_.stepConfig(
        platform_.nowUs(), bus_.ready(),
        [&](uint8_t reg, uint8_t* bytes, size_t length) {
          return platform_.readImu(reg, bytes, length);
        },
        [&](uint8_t reg, uint8_t value) {
          return platform_.writeImu(reg, value);
        },
        [&]() { return platform_.nowUs(); },
        [&]() { platform_.checkWatchdog(); });
  }

  const BusState& busState() const { return bus_; }
  const WheelSensor& wheelSensor() const { return wheel_; }
  const ImuSensor& imuSensor() const { return imu_; }
  uint32_t wheelSequence() const { return wheel_sequence_; }
  uint32_t imuSequence() const { return imu_sequence_; }

 private:
  // Keep the nominal rate despite loop overhead by advancing from the previous
  // deadline. After a stall longer than one period, restart from now instead of
  // emitting a burst of catch-up samples.
  static int64_t nextDeadline(int64_t deadline_us, int64_t now_us,
                              int64_t period_us) {
    const int64_t next_us = deadline_us + period_us;
    return next_us > now_us ? next_us : now_us + period_us;
  }

  bool sendFrame(const char* frame, int length) {
    // Keep the acquisition and control loop moving if the UART TX queue is full.
    if (length > 0 && platform_.serialAvailableForWrite() >= length) {
      return platform_.serialWrite(reinterpret_cast<const uint8_t*>(frame),
                                   static_cast<size_t>(length)) ==
             static_cast<size_t>(length);
    }
    return false;
  }

  void serviceSerial() {
    platform_.checkWatchdog();
    // A full RX queue should neither starve the sensor loop nor postpone neutral.
    for (int i = 0; i < 64 && platform_.serialAvailable() > 0; ++i) {
      const int value = platform_.serialRead();
      if (value < 0) {
        break;
      }
      if (legacy_pwm_enabled_) {
        platform_.receivePwmByte(static_cast<char>(value));
      }
    }
    if (legacy_pwm_enabled_ && platform_.takePwmQuery()) {
      // The query already forced neutral. Answer with the banner below, unless one went out
      // within the last 100 ms: the host that sent this query has not read it yet, and a second
      // banner would read as a firmware reset.
      if (!announced_ready_ || platform_.nowUs() - last_banner_us_ >= kBannerCoalesceUs) {
        banner_wanted_ = true;
      }
    }
    if (legacy_pwm_enabled_ && platform_.pwmReady() &&
        (!announced_ready_ || banner_wanted_)) {
      constexpr char kBanner[] = "READY,UAMC,1,LEGACY_PWM\n";
      if (sendFrame(kBanner, static_cast<int>(sizeof(kBanner) - 1))) {
        announced_ready_ = true;
        banner_wanted_ = false;
        last_banner_us_ = platform_.nowUs();
      }
    }
  }

  Platform& platform_;
  BusState bus_;
  WheelSensor wheel_;
  ImuSensor imu_;
  uint32_t wheel_sequence_ = 0;
  uint32_t imu_sequence_ = 0;
  int64_t next_wheel_us_ = 0;
  int64_t next_imu_us_ = 0;
  bool legacy_pwm_enabled_ = false;
  bool announced_ready_ = false;
  bool banner_wanted_ = false;
  int64_t last_banner_us_ = 0;
  static constexpr int64_t kBannerCoalesceUs = 100000;
};

}  // namespace dinoco
