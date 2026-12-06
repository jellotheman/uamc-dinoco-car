#pragma once

#include <cstddef>
#include <cstdint>

namespace mock_arduino {

inline int64_t& clockUs() {
  static int64_t now_us = 0;
  return now_us;
}

inline void resetClock(int64_t now_us = 0) { clockUs() = now_us; }
inline void advanceUs(int64_t delta_us) { clockUs() += delta_us; }

}  // namespace mock_arduino

inline unsigned long millis() {
  return static_cast<unsigned long>(mock_arduino::clockUs() / 1000);
}
