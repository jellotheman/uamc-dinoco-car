# Dinoco IMU and wheel encoder commissioning

2026-12-08 · `v2` at `f0ad88d` · Tasks **U1**, **U2** and **A1** of the
[pre-Increment 3 plan](../development/plans/2026-12-06-pre-increment-03-physical-navigation.md).
Firmware: default `dinoco_esp32.ino` build flashed from Arduino IDE. Analysis:
[`imu_commission.py` and `wheel_commission.py`](../../ros2_ws/src/uamc_firmware/README.md#imu-mounting-check)
run on the Pi (`dinoco`, Debian 13, aarch64) against
`/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B15011164-if00`. Drive power was
isolated for every recording.

## Hardware as found

| Item | Finding |
| --- | --- |
| Wiring | BNO055 and AS5600 share I2C on GPIO21 (SDA) and GPIO22 (SCL), powered from the ESP32 3V3 with a common ground. Addresses `0x28` and `0x36` match `config.h`. |
| Vehicle | MJX Hyper Go H12Y+, 1/12 4WD brushless crawler: 90 mm tires, 232 mm wheelbase, 165 mm track ([Metro Hobbies listing](https://www.metrohobbies.com.au/collections/rc-cars/products/mjx-h12y-plus-1-12-hyper-go-foc-4wd-off-road-brushless-2s-rc-crawler)). |
| AS5600 | Magnet on a shaft inside one of the two differentials (the housing was opened to fit it). `DIR` is tied to GND, so clockwise is positive at the chip. A teammate's hand count gave about 4.5 magnet turns per wheel turn. |
| BNO055 | Reports all-zero data for about 2 s after power-on. The firmware now waits 2 s (`f0ad88d`). In NDOF fusion mode it keeps recalibrating; our firmware uses ACCGYRO mode without the magnetometer, so no figure-8 or saved calibration is needed. |

## IMU (Recording A)

Flat 16 s, nose up 29.6°, left side up 39.8°, then a left turn. Verdict
**WARN** only for the sample rate; every mounting check passed.

| Quantity | Value |
| --- | --- |
| Mount | Sensor **+y** is forward, **−x** is left, **+z** is up |
| `base_link → imu_link` rotation | roll 0, pitch 0, yaw **−π/2** (snapped; measured axes within 4.5°) |
| Measured level offset | About 4° about the car's forward and left axes combined. The suspension sets this, so it changes with load and isn't a fixed mount error. |
| Gyro bias at rest (sensor axes) | [0.00008, −0.00108, −0.00036] rad/s (0.07 °/s total) |
| Gyro noise (1σ) | [0.0013, 0.0015, 0.0011] rad/s |
| Accel noise (1σ) | [0.014, 0.020, 0.023] m/s² |
| Gravity magnitude | 9.545 m/s², 2.7 % below standard (uncalibrated accelerometer) |
| Left turn | +83.4° about measured up (sign correct) |
| Sample rate | **41.7 Hz** during the recording; 50.0 Hz after the cadence fix |

## Wheel encoder (Recording B)

Rear-wheel centre moved between tile joints **1.14 m** apart, 50 s still,
then forward/back pairs at slow, walking, faster and brisk pace.

| Run | Pace | Net counts | Counts per metre |
| --- | --- | --- | --- |
| 1 forward | Slow (~5 s) | −78,489 | 68,850 |
| 2 back | Slow | +78,693 | 69,029 |
| 3 forward | Walking (~3 s) | −78,098 | 68,507 |
| 4 back | Walking | +78,094 | 68,504 |
| 5 forward | Faster (~2 s) | −76,426 | 67,040 |
| 6 back | Faster | +77,870 | 68,307 |
| 7–8 | Brisk (~1 s), overshot the line | −78,992 / +80,083 | Speed check only |

The script's verdict was **FAIL** on repeatability (2.91 % across runs 1–6,
limit 2 %). Run 5 stopped about 2.4 cm short of the line, and run 6 returned
the extra distance. **Decision:** the operator accepted runs 1–4, which agree
within **0.76 %**, as the calibration. Every other check passed: no tracking
breaks, magnet in range (`0x20`) throughout, forward/back closure within
1.89 %.

| Constant | Value |
| --- | --- |
| Forward sign | **−1** (counts decrease when the car rolls forward) |
| Counts per metre | **68,722** (runs 1–4) |
| Metres per count | **1.4551 × 10⁻⁵** |
| Implied wheel circumference | 0.268 m at 4.5 magnet turns per wheel turn (about 85 mm tires), consistent with the hand-counted ratio |
| Standstill | 0 counts peak-to-peak over 50 s |
| Sample rate | **83.3 Hz** during the recording (12 ms period); 100.0 Hz after the cadence fix |
| Tracking speed limit | 2.48 m/s at 12 ms; 2.98 m/s at the intended 10 ms. Brisk pushes reached 1.48 m/s. |

The published tire size agrees with this calibration. The effective rolling
radius at 4.5 magnet turns per wheel turn is 42.7 mm, between the loaded
42 mm hub height in the [vehicle inspection](../reference/dinoco-vehicle-inspection.md)
and the unloaded 45 mm tire radius. Those two bounds imply ratios of 4.43 and
4.74. Use the measured counts per metre rather than the nominal tire size,
which would be about 5 % off.

Which differential holds the magnet, and whether its shaft is the
differential input (the average of that axle's wheels) or one output shaft,
is unconfirmed. It doesn't affect straight-line
calibration; check it against the gyro during a curved run in A4.

## Open items

- **Firmware cadence.** `DinocoController` schedules each sample at
  `now + period` after the loop runs, so loop overhead stretches 20/10 ms to
  24/12 ms. **Fixed in `d15eb8a`**, which schedules from the previous
  deadline and restarts from now after a stall. After the reflash, a 12 s
  capture on the car measured **50.0 Hz IMU and 100.0 Hz wheel** with no
  sequence gaps, 600/600 valid IMU samples and all wheel samples tracking.
  Individual wheel intervals still vary from 6 to 12 ms with the loop's
  granularity, so the 2.48 m/s tracking limit above still applies to the
  longest interval.
- **Accelerometer use.** The suspension tilt and the 2.7 % scale error mean
  the accelerometer needs bias handling before the EKF uses it beyond gravity
  direction. A4 decides whether to fuse it or use gyro yaw rate only.
- **Raw data.** The recordings (`imu.jsonl`, `roll.jsonl`) and JSON reports
  are on the Pi in `~/uamc-commission/`. They aren't committed.
