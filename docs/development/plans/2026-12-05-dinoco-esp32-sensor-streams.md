# Dinoco ESP32 sensor-stream implementation plan

2026-12-05. Produce an Arduino IDE sketch for the BNO055 IMU and AS5600
encoder, plus a read-only Pi capture path. Start with the IMU while the
encoder is awaiting installation. Keep all work local on v2 until the
team chooses when to push. This plan covers the embedded and serial boundary
before [the navigation work](../handoffs/2026-12-04-pre-increment-03-physical-navigation.md).

| Step | Deliverable | Evidence |
| --- | --- | --- |
| Configure the controller | Arduino sketch under `ros2_ws/src/uamc_firmware`, with configurable I2C pins and IMU address. Default upload leaves the servo and ESC pins untouched. | Build the default and opt-in legacy PWM variants against pinned library versions. |
| Acquire BNO055 data | Report sensor-frame linear acceleration including gravity and angular velocity, with monotonic sample times and explicit invalid status. Retry detection and configuration after a device or bus failure. | Exercise failed reads, wrong mode and recovery offline. With the car stationary, verify chip detection, sample rate, gravity magnitude and gyro axes through the Pi reader. |
| Acquire AS5600 data | Report magnet status, raw shaft angle and signed deltas between continuous samples. Rebase after a fault or a sampling gap. | Exercise forward and reverse wraparound, magnet faults and gaps offline. After mounting, turn the wheel a known number of revolutions and measure wheel direction, scale, repeatability and standstill noise. |
| Capture telemetry on the Pi | Validate and record the two streams without sending commands. Retain ESP32 sample times and record Pi receipt times as a separate clock. | Exercise the reader with valid, corrupt and interrupted frames. Confirm live acquisition intervals and loss on the flashed controller. |
| Preserve the legacy bench path | An explicit compile-time option retains the team's normalized serial command format, neutral startup and 300 ms local watchdog. Leave output disabled for sensor commissioning. | Exercise parser, expiry and neutral with fake time. Verify PWM neutral, cutoff and calibrated response on a restrained bench before any powered motion. |

The Pi session found a usable arm64 Jazzy container and a legacy controller
that showed no IMU telemetry. The full Pi launch, board wiring, mounted sensor
measurements and USB timing still need physical evidence. A single AS5600
measures one shaft; later wheel speed conversion needs the installation's
shaft ratio, sign and effective rolling circumference. The downstream adapter,
EKF, transforms, Nav2 Controller Server and costmaps are follow-up work.

Open the [firmware README](../../../ros2_ws/src/uamc_firmware/README.md) for
the wire format, Arduino settings and the capture command.

## Verification on 2026-12-05

- Arduino CLI compiled both variants for ESP32 Dev Module, using Espressif
  Arduino core 3.3.7 and the dependency versions in the firmware README.
- A host harness ran the sketch against simulated I2C, UART and PWM. It
  exercised both wrap directions, missing or weak magnet, half-turn
  ambiguity, dropped telemetry, IMU detection/read failure and recovery,
  and the optional PWM watchdog with malformed or overlong commands.
- The Pi reader decoded frames emitted by the harness and passed a Linux
  pseudo-terminal capture. It rejected a bad CRC and suppressed the wheel
  rate after a gap, partial frame or timestamp reset.
- Board identification, upload, live IMU capture, encoder commissioning
  and physical cutout/neutral checks remain vehicle tests.

## Vehicle verification on 2026-12-08

- The default build was uploaded from Arduino IDE to the ESP32 Dev Module
  and read on the Pi through
  `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B15011164-if00`.
- Live IMU capture and encoder commissioning passed. The
  [sensor commissioning record](../../wiki/2026-12-08-sensor-commissioning.md)
  has the IMU mount, gyro bias, wheel forward sign and counts per metre.
- The BNO055 power-on wait is now 2 s (`f0ad88d`), and sample scheduling
  holds 50 Hz IMU and 100 Hz wheel on the car (`d15eb8a`).
- Physical cutout and neutral checks of the legacy PWM build remain with
  **U4**.
