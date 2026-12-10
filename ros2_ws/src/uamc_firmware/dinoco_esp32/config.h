#pragma once

// Confirm these GPIOs and the address against the actual board and jumper.
constexpr int kSdaPin = 21;
constexpr int kSclPin = 22;
constexpr int kImuAddress = 0x28;  // Use 0x29 if the BNO055 address pin is high.

// The default upload is the DRIVE build the car runs: it drives the servo and ESC pins on a
// valid command and holds neutral otherwise. Set this to 0 for the sensors-only commissioning
// upload, which leaves the servo and ESC pins untouched.
#ifndef UAMC_ENABLE_DRIVE
#define UAMC_ENABLE_DRIVE 1
#endif
