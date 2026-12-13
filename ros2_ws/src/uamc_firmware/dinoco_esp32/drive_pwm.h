#pragma once

#include <Arduino.h>

#if UAMC_ENABLE_DRIVE
#include <ESP32Servo.h>
#include <cmath>
#include <cstdlib>

// These are the legacy Dinoco settings. Qualify them with drive power isolated.
class DrivePwm {
 public:
  bool begin() {
    steering_.setPeriodHertz(50);
    esc_.setPeriodHertz(50);
    steering_.attach(18, 500, 2500);
    esc_.attach(19, 500, 2500);
    if (!(steering_.attached() && esc_.attached())) {
      if (steering_.attached()) {
        steering_.detach();
      }
      if (esc_.attached()) {
        esc_.detach();
      }
      return false;
    }
    neutral();
    started_ms_ = millis();
    available_ = true;
    return true;
  }

  void checkWatchdog() {
    if (active_ && millis() - command_ms_ >= kWatchdogMs) {
      neutral();
      active_ = false;
    }
  }

  bool ready() const {
    return available_ && millis() - started_ms_ >= kStartupNeutralMs;
  }

  // True once per received query line; the caller answers with the banner.
  bool takeQuery() {
    const bool pending = query_pending_;
    query_pending_ = false;
    return pending;
  }

  void receive(char byte) {
    if (byte != '\n') {
      if (length_ < sizeof(line_) - 1 && byte >= ' ' && byte <= '~') {
        line_[length_++] = byte;
      } else if (byte == '\r' && !discard_ && !carriage_return_) {
        carriage_return_ = true;
        return;
      } else {
        discard_ = true;
      }
      discard_ = discard_ || carriage_return_ || !ready();
      return;
    }

    line_[length_] = '\0';
    float steering;
    float throttle;
    if (!discard_ && ready() && length_ == 1 && line_[0] == 'Q') {
      // Handshake query: end any motion at once. This neither moves an
      // actuator off neutral nor refreshes the watchdog's command time.
      neutral();
      active_ = false;
      query_pending_ = true;
    } else if (!discard_ && ready() && parse(line_, steering, throttle)) {
      checkWatchdog();
      steering_.writeMicroseconds(kNeutralUs + static_cast<int>(steering * kSteeringSpanUs));
      esc_.writeMicroseconds(kNeutralUs + static_cast<int>(throttle * 300));
      command_ms_ = millis();
      active_ = true;
    }
    length_ = 0;
    discard_ = false;
    carriage_return_ = false;
  }

 private:
  static constexpr unsigned long kWatchdogMs = 300;
  static constexpr unsigned long kStartupNeutralMs = 3000;
  static constexpr int kNeutralUs = 1500;
  // Steering command +-1 maps to 1500 +- 500 us, the standard 1000..2000 us servo range. It was
  // +-400 us until T10 (2026-12-13), when the sweep showed +-1 fell short of the mechanical lock
  // (full-lock radius 0.59 m). Widen only after listening for servo strain at both locks.
  static constexpr int kSteeringSpanUs = 500;

  static bool normalized(float value) {
    return std::isfinite(value) && value >= -1.0f && value <= 1.0f;
  }

  static bool parse(const char* line, float& steering, float& throttle) {
    if (line[0] != 'S' || line[1] != ',') {
      return false;
    }
    const char* field = line + 2;
    char* end;
    steering = std::strtof(field, &end);
    if (end == field || *end != ',' || !normalized(steering)) {
      return false;
    }
    field = end + 1;
    throttle = std::strtof(field, &end);
    return end != field && *end == '\0' && normalized(throttle);
  }

  void neutral() {
    esc_.writeMicroseconds(kNeutralUs);
    steering_.writeMicroseconds(kNeutralUs);
  }

  Servo steering_;
  Servo esc_;
  char line_[64]{};
  size_t length_ = 0;
  unsigned long started_ms_ = 0;
  unsigned long command_ms_ = 0;
  bool available_ = false;
  bool active_ = false;
  bool discard_ = false;
  bool carriage_return_ = false;
  bool query_pending_ = false;
};
#endif
