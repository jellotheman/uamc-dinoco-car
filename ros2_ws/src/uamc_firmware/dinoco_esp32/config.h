#pragma once

// Confirm these GPIOs and the address against the actual board and jumper.
constexpr int kSdaPin = 21;
constexpr int kSclPin = 22;
constexpr int kImuAddress = 0x28;  // Use 0x29 if the BNO055 address pin is high.

// The upload for sensor commissioning leaves the servo and ESC pins untouched.
#ifndef UAMC_ENABLE_LEGACY_PWM
#define UAMC_ENABLE_LEGACY_PWM 0
#endif
