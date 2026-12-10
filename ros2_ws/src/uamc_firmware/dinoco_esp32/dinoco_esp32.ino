#include <Adafruit_I2CDevice.h>
#include <Wire.h>
#include <esp_timer.h>

#include "config.h"
#include "dinoco_controller.h"
#include "legacy_pwm.h"

namespace {

constexpr long kBaud = 115200;

class ArduinoPlatform {
 public:
  int64_t nowUs() const { return esp_timer_get_time(); }

  void checkWatchdog() {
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
    if (!Wire.begin(kSdaPin, kSclPin, 100000)) {
      return false;
    }
    Wire.setTimeOut(8);  // milliseconds per I2C operation
    wheel_.begin(false);
    imu_.begin(false);
    return true;
  }

  bool readWheel(uint8_t reg, uint8_t* bytes, size_t length) {
    return wheel_.write_then_read(&reg, 1, bytes, length);
  }

  bool readImu(uint8_t reg, uint8_t* bytes, size_t length) {
    return imu_.write_then_read(&reg, 1, bytes, length);
  }

  bool writeImu(uint8_t reg, uint8_t value) {
    const uint8_t bytes[] = {reg, value};
    return imu_.write(bytes, sizeof(bytes));
  }

  int serialAvailable() { return Serial.available(); }
  int serialRead() { return Serial.read(); }
  int serialAvailableForWrite() { return Serial.availableForWrite(); }
  size_t serialWrite(const uint8_t* data, size_t length) {
    return Serial.write(data, length);
  }

 private:
  Adafruit_I2CDevice wheel_{0x36, &Wire};
  Adafruit_I2CDevice imu_{kImuAddress, &Wire};
#if UAMC_ENABLE_LEGACY_PWM
  LegacyPwm pwm_;
#endif
};

ArduinoPlatform platform;
dinoco::DinocoController<ArduinoPlatform> controller(platform);

}  // namespace

void setup() {
  Serial.setTxBufferSize(256);
  Serial.begin(kBaud);
  controller.setup(UAMC_ENABLE_LEGACY_PWM != 0);
}

void loop() {
  controller.step();
  delay(1);
}
