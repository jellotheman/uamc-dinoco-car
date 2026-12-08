# A3 sensor bridge decisions

2026-12-08 · `v2` at `521bf60` · Task **A3** of the
[pre-Increment 3 plan](../development/plans/2026-12-06-pre-increment-03-physical-navigation.md).
Implementation plan and tickets:
[A3 sensor bridge plan](../development/plans/2026-12-08-a3-sensor-bridge.md).
This page is the Chief of Staff record for A3. Later findings are added as
new dated entries. Earlier entries are marked superseded, not rewritten.

## Decisions on 2026-12-08

**One serial owner, sensors-only firmware.** The ESP32 has one USB serial
link. As of `521bf60`, the A2 actuator adapter locks the port exclusively and
requires the legacy-PWM firmware, while the flashed firmware is the
sensors-only build. The user chose (the recommended option) to have the A3
bridge own the port with sensors-only firmware. Merging sensor telemetry and
drive commands into one serial owner is deferred to A6-phys, after the U4
restrained bench test. Reason: A3 work stays physically unable to drive the
car, and A2's reviewed adapter isn't reopened before it can be bench-tested.

**Standalone physical sensors launch.** As of `521bf60`, `practice.launch.py`
only knows simulation, and its profile schema rejects unknown keys, so there
is nowhere to keep physical mounts. The user chose (the recommended option)
a new physical sensors launch with its own strict vehicle profile,
snapshotted into the session folder before any child starts, so the Round 4
rule [snapshot over launch arguments](2026-12-06-review-fix-round-4-launch.md)
still holds. A physical mode in `practice.launch.py` waits for A6-phys.
Reason: it avoids changing every session consumer (monitor, viewer, replay,
scorers) before the car can drive.

**Agent defaults, not contested by the user:**

- IMU goes out as `sensor_msgs/Imu` on `/imu/data_raw`. Wheel speed goes
  out as `TwistWithCovarianceStamped` on `/wheel/twist` for A4, plus a raw
  encoder topic.
- ESP32 time is mapped to ROS time using the lower envelope of the receipt
  offset.
- No `/feedback/motion` until a physical standstill source is qualified.
- Code goes in `uamc_bringup`, reusing A2's CRC, serial port and PTY test
  helper.

## LiDAR facts gathered on 2026-12-08

From the driver research, with sources in the session's notes and not yet
checked on hardware:

- The Jazzy apt package `ros-jazzy-rplidar-ros` 2.1.0 doesn't support the
  RPLIDAR C1. C1 support is on the `ros2` branch from commit `70d9185`. The
  plan pins `24cc9b6` in a `.repos` file.
- The C1 is a 360° scanner. The driver turns angles with `π − angle`, so
  the device's datasheet "front" can come out along −x of the scan frame.
  The mount yaw (0 or 180°) is set by a box test with the user in ticket T4.
- `header.stamp` is host time taken before the driver fetches each scan, not
  device acquisition time. The error can approach one scan period (about
  100 ms). T4 measures it.
- After an unplug at runtime the driver stops publishing without exiting.
  The launch adds a stale-scan diagnostic.
- **Risk for A5/A6-phys:** `uamc_assessment` accepts scans with
  `angle_increment` up to 0.01 rad. A C1 at about 5 kHz and 10 Hz with
  angle compensation may publish 1° (0.0175 rad) bins, which the stopping
  check would reject. T4 records the real value. Changing the limit is a
  separate decision.

## Hardware on 2026-12-08

The Pi (`dinoco`) showed the ESP32 at
`usb-1a86_USB_Single_Serial_5B15011164-if00` (`/dev/ttyACM0`), the LiDAR's
CP2102N at
`usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_7650a6319731f1119a5c875f30d20014-if00-port0`
(`/dev/ttyUSB0`), and a Lenovo FHD webcam. The `ros:jazzy-ros-base` image
was present, with no running container.
