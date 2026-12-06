#pragma once

#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace dinoco {

constexpr int kWheelCounts = 4096;
constexpr int kMagnetMask = 0x38;
constexpr int kMagnetInRange = 0x20;

struct WheelSample {
  int64_t sample_us = 0;
  char state = 'E';
  int status = -1;
  int angle = -1;
  int delta = 0;
};

struct ImuSample {
  int64_t sample_us = 0;
  bool valid = false;
  int16_t ax = 0;
  int16_t ay = 0;
  int16_t az = 0;
  int16_t gx = 0;
  int16_t gy = 0;
  int16_t gz = 0;
};

inline int16_t signedLittleEndian(const uint8_t* bytes) {
  return static_cast<int16_t>((static_cast<uint16_t>(bytes[1]) << 8) | bytes[0]);
}

inline uint16_t crc16CcittFalse(const char* data, size_t length) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < length; ++i) {
    crc ^= static_cast<uint16_t>(static_cast<uint8_t>(data[i])) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                           : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

inline int appendCrcFrame(char* buffer, size_t capacity, int payload_length) {
  // ",XXXX\n" is 6 bytes plus NUL terminator.
  constexpr int kSuffixLength = 6;
  if (payload_length <= 0 ||
      static_cast<size_t>(payload_length) + static_cast<size_t>(kSuffixLength) >= capacity) {
    return -1;
  }
  const uint16_t crc = crc16CcittFalse(buffer, static_cast<size_t>(payload_length));
  const int suffix_written =
      std::snprintf(buffer + payload_length, capacity - static_cast<size_t>(payload_length),
                    ",%04X\n", static_cast<unsigned int>(crc));
  if (suffix_written != kSuffixLength) {
    return -1;
  }
  return payload_length + kSuffixLength;
}

inline int formatWheelFrame(char* buffer, size_t capacity, uint32_t sequence,
                            const WheelSample& sample) {
  const int length =
      std::snprintf(buffer, capacity, "W1,%" PRIu32 ",%" PRId64 ",%c,%d,%d,%d",
                    sequence, sample.sample_us, sample.state, sample.status,
                    sample.angle, sample.delta);
  return appendCrcFrame(buffer, capacity, length);
}

inline int formatImuFrame(char* buffer, size_t capacity, uint32_t sequence,
                          const ImuSample& sample) {
  const int length = std::snprintf(
      buffer, capacity, "I1,%" PRIu32 ",%" PRId64 ",%d,%d,%d,%d,%d,%d,%d",
      sequence, sample.sample_us, sample.valid ? 1 : 0,
      static_cast<int>(sample.ax), static_cast<int>(sample.ay),
      static_cast<int>(sample.az), static_cast<int>(sample.gx),
      static_cast<int>(sample.gy), static_cast<int>(sample.gz));
  return appendCrcFrame(buffer, capacity, length);
}

}  // namespace dinoco
