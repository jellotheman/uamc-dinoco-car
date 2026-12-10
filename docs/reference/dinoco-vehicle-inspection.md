# Dinoco vehicle inspection

Reference for the physical Dinoco vehicle's inspected device inventory,
provisional mounts and stationary sensor captures, recorded on 2026-12-04
with a 2026-12-05 follow-up. Read it before vehicle or commissioning tasks:
the U1–U4 bench tests, A1 wiring, A3 measured feedback and the physical
adapter bench verification. The inspection followed the Increment 2 closeout
at UAMC v2 `6525bf6`.
The team kept the physical emergency stop engaged and connected the ESP32 USB
cable during the session. The inspection read the Pi, archived runs, and
device metadata. It captured from the camera and LiDAR only.

| Item | Evidence collected on 2026-12-04 | Physical follow-up |
| --- | --- | --- |
| Pi | Raspberry Pi 5 Model B, aarch64, Debian 13. The observed installation had OpenCV, V4L2 and pyserial. No ROS 2 or container runtime was found in the inspected install. | Establish the reproducible Pi runtime for Jazzy before onboard ROS trials. [ROS Jazzy target platforms](https://www.ros.org/reps/rep-2000.html#jazzy-jalisco-may-2024-may-2029) |
| Camera | Lenovo FHD USB webcam at `/dev/video0`. Two separate probes found about 14.2 fps at 1280x720 MJPEG although the device negotiated 30 fps. A 640x480 probe also returned 14.2 fps in the session's conditions. At 720p the driver timestamp interval was 72 ms p95, and host receipt of the dequeue diagnostic was about 36 ms p95 after the driver's start-of-exposure timestamp. The eight-second OpenCV read/resize sample took about 15% of one CPU core. | Calibrate the selected camera mode, measure the mount and test acquisition age and perception misses across lighting, speed and CPU load. The session measured camera acquisition through host dequeue, before perception. |
| RPLIDAR C1 | The configured Silicon Labs USB bridge appeared at `/dev/ttyUSB0`. The legacy reader received its scan response and 32 completed scans in the five-second observation window, with about 100 ms median and 103 ms p95 intervals between completed scans. The first observation included startup. The reader retains only positive-range, positive-quality points. | Verify the forward axis, scan plane, mount, clear-ray semantics and coverage against known targets. Record acquisition-stamped `LaserScan` from the ROS driver. |
| ESP32 | The configured QinHeng USB bridge was absent initially. After the team connected it, its saved stable path resolved to `/dev/ttyACM0`, with normal dialout access. The Pi sender matched the published candidate revision by SHA-256. The candidate sketch describes serial commands, startup neutral and a 300 ms watchdog. The bridge was inspected through OS metadata only. | Verify the installed board and flashed revision, ESC/servo and cutoff wiring, calibration, startup neutral, transport loss and watchdog, under supervised commissioning. [Candidate firmware](https://raw.githubusercontent.com/iamepic24/dinoco-autonomous-car/8b8262dc1074f3d1216be4f0959e61e6c54dd76f/ESP%20servo%20control) |
| IMU and measured speed | Earlier team evidence identifies a BNO055. The team confirmed there was no wheel odometer installed. The Pi did not expose a BNO055, a normal header I2C device, or a measured wheel-speed stream in this inspection. The two exposed I2C controllers were numbered 13 and 14, and the header I2C boot setting was commented. | Trace the BNO055 connection and verify its readings. Identify a genuine motion source for standstill, and qualify wheel measurement or a separately approved alternative before routing localization relies on it. |

The team's 16.6-second walkaround shows the front sensor assembly, the
central Pi enclosure and the rear mushroom cutoff with power wiring. The
ruler's marked span was confirmed as 150 mm. Direct image ratios give about
220 mm and 240 mm between the visible axle locations in two views. This is
a scale check against the legacy 232 mm figure. Camera perspective and the
ruler's floor plane make the clip unsuitable for measuring sensor poses or
setting the vehicle profile. The clip does not identify the BNO055 or trace
the cutoff circuit end to end.

The team reconfirmed the stock dimensions in the v1 vehicle description
(all in mm): 345 length, 205 nominal width, 160 stock height, 232 wheelbase,
165 wheel-centre track, and 90 x 38 tires. The v2 simulation profile uses the
same wheelbase and track. Use the rear-axle centre as the reference for
direct sensor-mount measurements and measure the modified envelope.
[v2 simulation profile](../../ros2_ws/src/uamc_sim/config/profile.yaml)

### First physical mount measurements

The team set the car gently on a flat floor with the suspension settled under
the car's weight. The rear hub centre was 42 mm above the floor. The lateral
centering values below are based on visual alignment. With the rear-axle
centre as the `base_link` origin, subtract the hub height from the measured
height above the floor.

| Sensor reference | Forward from rear axle | Lateral | Above floor | Above `base_link` |
| --- | ---: | ---: | ---: | ---: |
| Camera lens centre | ~235 mm | ~0 mm | 205 mm | 163 mm |
| LiDAR scan plane and rotation centre | ~210 mm, estimated from the forward band edge | ~0 mm | 175 mm | 133 mm |

The team clarified that the band lines up with the camera lens but the
puck centre does not. The estimate treats the aligned band point as the
forward edge, consistent with the puck sitting behind the lens in the
mounting views. Subtracting its estimated 25 mm radius from 235 mm gives
about 210 mm. The team reported the scan plane is approximately level with
the car, supporting nominal zero roll and pitch for a first bench model.
The team estimated the camera was tilted 15 to 30 degrees down by eye
and deferred a direct angle measurement. The archived final-lap and
outdoor configs store pixel rows and an estimated focal length, with no
mount pitch. The [v2 simulation profile](../../ros2_ws/src/uamc_sim/config/profile.yaml)
uses an assumed 0.30 rad (about 17 degrees), which lies within the visual
range. The physical pitch estimate applies to the inspected mount and
should be revisited when the mount changes or metric ground projection
needs calibration.

### Archived runs

The selected legacy logs cover 35 runs plus three curated copies of those
runs. Each curated video is a 426x240 overlay encoded at a nominal 25 fps.
The CSVs contain run state, commanded steering and throttle, lane confidence
and error, reduced obstacle and sign distances, and loop duration. They can
help identify representative scenes and timing tails. For example, the final
lap's legacy loop took 8.6 ms p95 and 156.6 ms maximum. The recordings do
not provide acquisition-stamped raw scan rays, measured speed or camera
calibration. Legacy steering/throttle, coasting and geometry values serve as
starting references for physical measurement. Eight saved examples show white
tape on asphalt and an indoor floor, sharp taped corners, and an upright
printed STOP sign. The Basic simulator's blue stop marking, green crosswalk
and magenta finish were labeled rehearsal inputs. The physical course needs
its actual marking and sign observations verified before using that profile's
behavior. [Practice perception](../../ros2_ws/src/uamc_perception/README.md)

### Stationary sensor captures

A later stationary capture preserved 60 original 1280x720 MJPEG frames
and 28 complete C1 revolutions. The camera again delivered 14.24 fps with
no buffer sequence gaps. LiDAR scan receipt intervals were 100 ms median and
103 ms p95. All images decoded, and 13,508 LiDAR nodes include 1,634 zero
returns. Both streams use the Pi monotonic clock for this evidence. The
camera timestamps come from the driver's start-of-exposure field. The C1
timestamps describe host serial receipt, which limits cross-sensor time
alignment. The scene had no measured target. Native scan axes, range
verification and physical extrinsics remain open.

The team then placed a box roughly 15 cm ahead of the front wheels. In a
second capture, the median return within two degrees of the C1's native
zero fell from 48.1 cm in the baseline to 22.2 cm from the LiDAR. Twenty-eight
of 29 scans gave a median in the 20 to 26 cm band. The team moved the box
straight away by another 15 cm and a third capture of 30 sweeps gave a median
of 37.6 cm in the same sector, a 15.45 cm increase using the unrounded
medians. This supports the forward direction near native zero and the
relative range response in this setup. Direct mount measurements, exact
yaw and scan angle sign remain open.

The Pi installation was an unpacked legacy source tree. The available Pi
archive supplied the same host sender but contained no ESP32 build or sketch.
No actuator port was opened, no drive command was sent, and the physical cutoff
and standstill behavior still need their supervised checks.

The 35 original CSVs, three curated copies, profile files and eight
annotated examples were preserved in WSL for later comparison. Detailed
command output and archive checksums are in the local
`~/.local/state/uamc/rewrite-delivery/increment-02-evidence/physical-dinoco-inspection-2026-12-04/`
directory. The [physical vehicle dependencies](../design/README.md#external-dependencies),
[feedback contract](../design/interface-control.md#if-feedback) and
[Basic Heat rehearsal](../wiki/2026-12-04-basic-heat-rehearsal.md) give the context
for the follow-up evidence.

### Follow-up on 2026-12-05

The later Pi session reported an arm64 Jazzy container running on the Pi
and verified `rclpy` and access to the camera and LiDAR device endpoints.
The containerized OpenCV probe left end-to-end sensor operation open. The
ESP32 serial probe saw the legacy banner and no periodic IMU data. The team
reported that the marked BNO055 I2C jumper went to the ESP32. The GPIOs,
chip response and flashed source identity remained to be verified.

The team also reported that an AS5600 was available for wheel sensing.
The plan shifted from an IMU-only experiment to both sensors on the ESP32,
with IMU commissioning first while the encoder awaits installation. See the
[sensor-stream plan](../development/plans/2026-12-05-dinoco-esp32-sensor-streams.md)
and [updated handoff](../development/handoffs/2026-12-04-pre-increment-03-physical-navigation.md).
