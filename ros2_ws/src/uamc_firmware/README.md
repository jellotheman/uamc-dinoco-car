# Dinoco ESP32 firmware

This Arduino sketch streams the BNO055 IMU and the AS5600 single-wheel
encoder over the same USB serial link. It has a read-only Pi capture tool.
The default build leaves the steering and ESC pins untouched. This directory
has no ROS package manifest. Build and upload the sketch in Arduino IDE.

## Arduino IDE and wiring

1. Install Espressif's **esp32** board platform in Boards Manager. The
   reference build uses **3.3.7**, board **ESP32 Dev Module**. Confirm the
   module markings and choose its actual board before uploading.
2. Install **Adafruit BusIO 1.17.4** in Library Manager. Both sensors use its
   checked I2C transactions with the manufacturers' register maps. The
   optional legacy PWM build also uses **ESP32Servo 3.0.7**.
3. Verify the marked SDA, SCL, ground and supply wires on the breakouts. The
   reference I2C settings in [config.h](dinoco_esp32/config.h) are GPIO21 SDA,
   GPIO22 SCL, BNO055 address `0x28` and AS5600 address `0x36` at 100 kHz.
   Use `0x29` for a BNO055 strapped to the alternate address. Use common
   ground and SDA/SCL pull-ups to 3.3 V. Check each breakout's supply
   requirements and onboard pull-ups before connecting it.
4. With drive power isolated and the E-stop engaged, open
   [dinoco_esp32.ino](dinoco_esp32/dinoco_esp32.ino) and upload the default
   build (`UAMC_ENABLE_LEGACY_PWM=0`). If you're using Arduino IDE on Windows,
   open the sketch folder through `\\wsl.localhost\Ubuntu-24.04\home\sreer\projects\uamc-v2\ros2_ws\src\uamc_firmware`.
   Verify the upload port is the ESP32 before proceeding.

The BNO055 can exhibit timing and clock-stretching issues on ESP32 I2C,
especially with an unfamiliar breakout. If the IMU stays invalid, verify
the bus idle levels, address, interface straps and wiring. A breakout that
exposes BNO055 UART mode offers another option if I2C continues to fail.
[Espressif Arduino installation](https://docs.espressif.com/projects/arduino-esp32/en/latest/installing.html) ·
[Bosch BNO055 datasheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf) ·
[Adafruit I2C timing notes](https://learn.adafruit.com/i2c-addresses?view=all) ·
[ams OSRAM AS5600](https://look.ams-osram.com/m/3ac60b27c91075b5/original/AS5600-FS000133-2-00.pdf)

## Capture on the Pi

With the same power isolation, check Arduino Serial Monitor at **115200**,
then close it before connecting the Pi reader. The default boot banner is
`READY,UAMC,1,SENSORS`. An unattached encoder normally reports wheel state
`E`, while the IMU can report valid samples on the same bus. Opening the
serial port can reset the board. Use one serial reader at a time, with
legacy drive processes stopped.

From the repository root on the Pi, using its `python3-serial` package:

```sh
ls -l /dev/serial/by-id/
python3 ros2_ws/src/uamc_firmware/capture.py /dev/ttyACM0 --seconds 10 > dinoco-sensors.jsonl
```

Substitute the inspected ESP32's stable by-id path when available. For a
local branch, you can copy just `capture.py` to the Pi and invoke it there.
At rest,
look for IMU `valid: true`, approximately 9.81 m/s² total acceleration
magnitude, and gyro values near zero. Tilt or rotate the controller assembly
by hand to check axes and sign. Record stationary bias and noise before a
filter uses the data. The IMU reports acceleration including gravity and
angular velocity in the BNO055 axes. Firmware uses ACCGYRO mode and leaves
orientation estimation downstream.

After installing the encoder, turn the wheel slowly by hand in each
direction. Expect `B` when angle tracking starts and `V` on subsequent
continuous samples. Verify the magnet status through a full revolution,
direction, counts per wheel revolution and true standstill noise. Remount
the magnet or sensor if the field is weak or strong. Use a centred,
diametrically magnetized magnet fixed to the rotating shaft and keep sensor
and magnet alignment stable under suspension travel. Measure the loaded
rolling circumference and shaft-to-wheel ratio before converting
`shaft_rad_s` into a wheel speed in m/s. Prefer a nonsteering rear hub
where the mount is practical. One hub follows a different arc from the
rear-axle centre during a turn, and a steered front hub also needs steering
geometry for that conversion.

## Serial telemetry v1

Newline-delimited ASCII at 115200, 8N1. The checksum is four hexadecimal
digits of CRC-16/CCITT-FALSE (initial value `0xFFFF`, polynomial `0x1021`,
no final XOR) over the ASCII payload through the last field before the
checksum comma.

```text
I1,seq,sample_us,valid,ax,ay,az,gx,gy,gz,crc
W1,seq,sample_us,state,magnet_status,raw_counts,delta_counts,crc
```

- Both streams have independent unsigned 32-bit sequence counters. Sample
  time is the ESP32's boot-relative microsecond clock at the start of the
  sample read, or an attempted-sample time when invalid. The Pi JSON also
  records host monotonic receipt time. Use a clock alignment strategy before
  combining data with ROS sensor header times.
- IMU targets 50 Hz. Divide acceleration fields by 100 for m/s², and gyro
  fields by 900 for rad/s. Treat `valid=0` as missing data. The reader emits
  JSON null for those measurements.
- Encoder targets 100 Hz. The AS5600 provides 4096 raw counts per shaft turn.
  Status holds the AS5600 magnet bits `MD/ML/MH` (bits 5/4/3). States are
  `E` for a failed transaction (status and angle are -1), `M` for missing,
  weak or strong magnet, `B` for a new baseline, and `V` for a usable delta.
  Only `V` supplies a delta. A gap over 30 ms, an ambiguous half-turn, an
  invalid magnetic field, or I2C failure breaks continuity. Accurate
  unwrapping requires less than half a shaft rotation between usable
  samples. Check the maximum installed shaft speed against this limit.
- The reader derives shaft rate only from consecutive CRC-valid wheel
  frames with increasing sample time. Missing telemetry yields no rate.
  A measured zero represents zero change at encoder resolution over that
  sampling interval. Qualifying standstill also requires a tested noise and
  quantization policy. On reconnect or reset, form a new baseline.
- Keep sampling independent of serial output. If the transmit queue is
  full, the sketch drops the frame and the sequence exposes the gap.

## Legacy PWM bench variant

For a supervised, restrained bench check, the explicit compile-time
`UAMC_ENABLE_LEGACY_PWM=1` variant accepts the team's
`S,<steer>,<throttle>\n` format with finite fields in [-1, 1]. It starts
with 3 seconds of neutral before accepting commands. GPIO18 is steering
and GPIO19 is ESC at 50 Hz. The legacy centre and neutral are 1500 µs,
with ±400 µs steering span (positive right) and ±300 µs ESC span. The
watchdog returns both outputs to neutral after a 300 ms command gap,
checked between bounded I2C operations. Only a valid command refreshes
the watchdog. Confirm timing and the actual neutral, range and cutoff
behavior on the hardware before using it. The default build is the
sensor-commissioning upload.

## Host tests

Run the C++17 firmware simulation suite (both `UAMC_ENABLE_LEGACY_PWM=0` and
`UAMC_ENABLE_LEGACY_PWM=1`) and the Python telemetry decoder/end-to-end tests:

```sh
./ros2_ws/src/uamc_firmware/test/run_tests.sh
```

To run only the Python decoder and end-to-end transcript tests:

```sh
python3 -m unittest discover -s ros2_ws/src/uamc_firmware/test -v
```

[Legacy protocol reference](https://github.com/iamepic24/dinoco-autonomous-car/blob/8b8262dc1074f3d1216be4f0959e61e6c54dd76f/ESP%20servo%20control) ·
[Implementation plan](../../../docs/development/plans/dinoco-esp32-sensor-streams.md)
