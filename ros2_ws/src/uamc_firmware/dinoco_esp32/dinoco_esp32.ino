#include <Adafruit_I2CDevice.h>
#include <Wire.h>
#include <esp_timer.h>
#include <inttypes.h>

#include "config.h"
#include "legacy_pwm.h"

namespace {

constexpr long kBaud = 115200;
constexpr int64_t kWheelPeriodUs = 10000;
constexpr int64_t kImuPeriodUs = 20000;
constexpr int64_t kMaxWheelGapUs = 3 * kWheelPeriodUs;
constexpr int kWheelCounts = 4096;
constexpr int kMagnetMask = 0x38;
constexpr int kMagnetInRange = 0x20;
constexpr uint8_t kImuModeRegister = 0x3D;
constexpr uint8_t kImuUnitsRegister = 0x3B;
constexpr uint8_t kImuUnits = 0x02;  // m/s^2 and rad/s.
constexpr uint8_t kAccelGyroMode = 0x05;
constexpr uint8_t kImuRunningWithoutFusion = 6;

Adafruit_I2CDevice wheel(0x36, &Wire);
Adafruit_I2CDevice imu(kImuAddress, &Wire);
bool bus_ready = false;
uint32_t wheel_sequence = 0;
uint32_t imu_sequence = 0;
int64_t next_wheel_us = 0;
int64_t next_imu_us = 0;
int previous_angle = 0;
int64_t previous_wheel_us = 0;

enum class ImuState { identify, configure, units, start, sample };
ImuState imu_state = ImuState::identify;
int64_t imu_step_us = 0;

#if UAMC_ENABLE_LEGACY_PWM
LegacyPwm pwm;
bool pwm_available = false;
bool announced_ready = false;
#endif

void checkWatchdog() {
#if UAMC_ENABLE_LEGACY_PWM
  pwm.checkWatchdog();
#endif
}

bool readRegisters(Adafruit_I2CDevice& device, uint8_t reg, uint8_t* bytes, size_t length) {
  checkWatchdog();
  return bus_ready && device.write_then_read(&reg, 1, bytes, length);
}

bool writeImuRegister(uint8_t reg, uint8_t value) {
  checkWatchdog();
  const uint8_t bytes[] = {reg, value};
  return bus_ready && imu.write(bytes, sizeof(bytes));
}

bool sendFrame(const char* frame, int length, size_t capacity) {
  // Keep the acquisition and control loop moving if the UART TX queue is full.
  if (length > 0 && static_cast<size_t>(length) < capacity &&
      Serial.availableForWrite() >= length) {
    return Serial.write(reinterpret_cast<const uint8_t*>(frame), length) ==
           static_cast<size_t>(length);
  }
  return false;
}

void sendSample(char* frame, int length, size_t capacity) {
  // CRC-16/CCITT-FALSE over the ASCII payload, before the checksum separator.
  constexpr size_t kSuffixSize = 6;
  if (length <= 0 || static_cast<size_t>(length) + kSuffixSize >= capacity) {
    return;
  }
  uint16_t crc = 0xFFFF;
  for (int i = 0; i < length; ++i) {
    crc ^= static_cast<uint16_t>(frame[i]) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
    }
  }
  snprintf(frame + length, capacity - length, ",%04X\n", static_cast<unsigned int>(crc));
  sendFrame(frame, length + kSuffixSize, capacity);
}

void pollWheel(int64_t sample_us) {
  uint8_t bytes[3]{};
  int status = -1;
  int angle = -1;
  int delta = 0;
  char state = 'E';
  if (readRegisters(wheel, 0x0B, bytes, sizeof(bytes))) {  // STATUS, RAW ANGLE
    status = bytes[0] & kMagnetMask;
    angle = ((bytes[1] & 0x0F) << 8) | bytes[2];
    state = 'M';
    if (status == kMagnetInRange) {
      state = 'B';
      const int change = angle - previous_angle;
      if (previous_wheel_us && sample_us - previous_wheel_us <= kMaxWheelGapUs &&
          abs(change) != kWheelCounts / 2) {
        // Reconstruct the signed motion over the shortest arc.
        delta = change;
        if (delta > kWheelCounts / 2) {
          delta -= kWheelCounts;
        } else if (delta < -kWheelCounts / 2) {
          delta += kWheelCounts;
        }
        state = 'V';
      }
      previous_angle = angle;
    }
  }
  previous_wheel_us = (state == 'B' || state == 'V') ? sample_us : 0;
  char frame[88];
  const int length = snprintf(frame, sizeof(frame), "W1,%" PRIu32 ",%" PRId64 ",%c,%d,%d,%d",
                             wheel_sequence++, sample_us, state, status, angle, delta);
  sendSample(frame, length, sizeof(frame));
}

void retryImu() {
  imu_state = ImuState::identify;
  imu_step_us = esp_timer_get_time() + 1000000;
}

void configureImu(int64_t now_us) {
  if (!bus_ready || now_us < imu_step_us) {
    return;
  }
  switch (imu_state) {
    case ImuState::identify: {
      uint8_t chip_id;
      if (writeImuRegister(0x07, 0) &&  // PAGE_ID
          readRegisters(imu, 0x00, &chip_id, 1) && chip_id == 0xA0) {
        imu_state = ImuState::configure;
        return;
      }
      break;
    }
    case ImuState::configure:
      if (writeImuRegister(kImuModeRegister, 0x00)) {  // CONFIG mode
        imu_state = ImuState::units;
        imu_step_us = esp_timer_get_time() + 25000;
        return;
      }
      break;
    case ImuState::units:
      if (writeImuRegister(kImuUnitsRegister, kImuUnits)) {
        imu_state = ImuState::start;
        return;
      }
      break;
    case ImuState::start:
      if (writeImuRegister(kImuModeRegister, kAccelGyroMode)) {
        imu_state = ImuState::sample;
        imu_step_us = esp_timer_get_time() + 100000;
        return;
      }
      break;
    case ImuState::sample:
      return;
  }
  retryImu();
}

int16_t signedLittleEndian(const uint8_t* bytes) {
  return static_cast<int16_t>((static_cast<uint16_t>(bytes[1]) << 8) | bytes[0]);
}

void pollImu(int64_t now_us) {
  uint8_t samples[18]{};
  int64_t sample_us = now_us;
  bool valid = false;
  if (imu_state == ImuState::sample && now_us >= imu_step_us) {
    uint8_t status[5]{};
    // SYS_STATUS through OPR_MODE. Detect resets and wrong units even if the chip ACKs.
    if (readRegisters(imu, 0x39, status, sizeof(status)) &&
        status[0] == kImuRunningWithoutFusion && status[1] == 0 &&
        status[2] == kImuUnits && status[4] == kAccelGyroMode) {
      sample_us = esp_timer_get_time();
      valid = readRegisters(imu, 0x08, samples, sizeof(samples));  // ACC, MAG, GYR.
    }
    if (!valid) {
      retryImu();
    }
  }
  if (!valid) {
    memset(samples, 0, sizeof(samples));
  }
  char frame[110];
  const int length = snprintf(
    frame, sizeof(frame), "I1,%" PRIu32 ",%" PRId64 ",%d,%d,%d,%d,%d,%d,%d",
    imu_sequence++, sample_us, valid ? 1 : 0, signedLittleEndian(samples),
    signedLittleEndian(samples + 2), signedLittleEndian(samples + 4),
    signedLittleEndian(samples + 12), signedLittleEndian(samples + 14),
    signedLittleEndian(samples + 16));
  sendSample(frame, length, sizeof(frame));
}

void serviceSerial() {
  checkWatchdog();
  // A full RX queue should neither starve the sensor loop nor postpone neutral.
  for (int i = 0; i < 64 && Serial.available(); ++i) {
    const char byte = Serial.read();
#if UAMC_ENABLE_LEGACY_PWM
    pwm.receive(byte);
#else
    (void)byte;
#endif
  }
#if UAMC_ENABLE_LEGACY_PWM
  if (pwm_available && !announced_ready && pwm.ready()) {
    constexpr char banner[] = "READY,UAMC,1,LEGACY_PWM\n";
    announced_ready = sendFrame(banner, sizeof(banner) - 1, sizeof(banner));
  }
#endif
}

}  // namespace

void setup() {
  Serial.setTxBufferSize(256);
  Serial.begin(kBaud);
#if UAMC_ENABLE_LEGACY_PWM
  pwm_available = pwm.begin();
  if (!pwm_available) {
    Serial.println("FAULT,UAMC,1,PWM_ATTACH");
  }
#else
  Serial.println("READY,UAMC,1,SENSORS");
#endif

  bus_ready = Wire.begin(kSdaPin, kSclPin, 100000);
  if (bus_ready) {
    Wire.setTimeOut(8);  // milliseconds per I2C operation
    wheel.begin(false);
    imu.begin(false);
  }
  // Allow the BNO055 time to power on before probing.
  imu_step_us = esp_timer_get_time() + 700000;
}

void loop() {
  serviceSerial();
  const int64_t wheel_us = esp_timer_get_time();
  if (wheel_us >= next_wheel_us) {
    next_wheel_us = wheel_us + kWheelPeriodUs;
    pollWheel(wheel_us);
  }
  const int64_t imu_us = esp_timer_get_time();
  if (imu_us >= next_imu_us) {
    next_imu_us = imu_us + kImuPeriodUs;
    pollImu(imu_us);
  }
  configureImu(esp_timer_get_time());
  delay(1);
}
