#pragma once

#include <map>
#include <vector>

#include "Arduino.h"

namespace mock_servo {

struct PulseEvent {
  unsigned long time_ms = 0;
  int us = 0;
};

struct PinRecord {
  bool attached = false;
  int period_hz = 0;
  int min_us = 0;
  int max_us = 0;
  int last_us = 0;
  int attach_calls = 0;
  int detach_calls = 0;
  std::vector<PulseEvent> history;
};

struct Registry {
  std::map<int, PinRecord> pins;
  int fail_pin = -1;

  void reset() {
    pins.clear();
    fail_pin = -1;
  }
};

inline Registry& registry() {
  static Registry reg;
  return reg;
}

}  // namespace mock_servo

class Servo {
 public:
  void setPeriodHertz(int hz) { period_hz_ = hz; }

  int attach(int pin, int min_us, int max_us) {
    pin_ = pin;
    auto& rec = mock_servo::registry().pins[pin_];
    rec.attach_calls++;
    rec.period_hz = period_hz_;
    rec.min_us = min_us;
    rec.max_us = max_us;
    if (mock_servo::registry().fail_pin == pin_) {
      attached_ = false;
      rec.attached = false;
      return 0;
    }
    attached_ = true;
    rec.attached = true;
    return 1;
  }

  void detach() {
    if (pin_ >= 0) {
      auto& rec = mock_servo::registry().pins[pin_];
      rec.attached = false;
      rec.detach_calls++;
    }
    attached_ = false;
  }

  bool attached() const { return attached_; }

  void writeMicroseconds(int us) {
    if (pin_ >= 0) {
      auto& rec = mock_servo::registry().pins[pin_];
      rec.last_us = us;
      rec.history.push_back({millis(), us});
    }
  }

 private:
  int pin_ = -1;
  int period_hz_ = 0;
  bool attached_ = false;
};
