# Qualification practice simulator

## Basic practice scene

[Basic practice manifest](config/basic_practice.json) defines a provisional
straight lane with the same vehicle and white paired lane paint. Transverse
blue, green and magenta paint mark the stop line, pedestrian crossing and
finish reference. The simulation snapshot carries the variant geometry and
practice permissions. Distances are world metres along the lane.

| Feature | Position or extent |
| --- | --- |
| Intersection | Stop line at x = 1.15 m and conflict region through x = 1.55 m |
| Crossing | Green edge at x = 2.30 m and conflict region through x = 2.57 m |
| Obstacle | Upright 30 × 14 × 310 mm post centered at x = 3.60 m and y = −0.112 m for `in_path` or y = −0.046 m for `blocked` |
| Bypass | Nominal departure axle x = 2.80 m, +0.10 m lateral offset, 2.55 m path and ±0.325 m corridor |
| Finish | Magenta edge at x = 6.00 m and declared standstill axle zone x = 5.38 to 5.56 m inside the normal lane |

The intersection and crossing regions are 0.35 m wide. Each color mark is
0.28 m wide and 0.06 m deep. The stop distance target from rear axle to
leading edge is 0.54 m. At that crossing target the footprint's rear is
0.11 m beyond the intersection exit.

The occupied crossing variant includes removable model
`basic_crossing_occupant` centered at x = 2.435 m. The occluded variant uses
the same model name for a 50 × 100 × 80 mm static panel centered at
(x, y, z) = (2.135, 0.190, 0.270) m. The panel sits beside the lane,
upstream of the crossing, through the LiDAR plane and above the camera's
ground rays. The clear variant renders the same paint and empty region.
Remove either prop during the corresponding practice hold to test
recovery using real scan updates. In the shell used for the `gz` command,
export `GZ_PARTITION` to the `gz_partition` value in the live session's
`session.json` before running:

```bash
gz service -s /world/practice/remove --reqtype gz.msgs.Entity \
  --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'name: "basic_crossing_occupant" type: MODEL'
```

The practice scene dimensions and permissions support rehearsal and
independent scoring.

`practice_sim.launch.py` is the simulator component of the qualification
practice session. It starts a running Gazebo Harmonic server, a single
Ackermann vehicle, robot state publication, a sensor bridge and a dedicated
command bridge. It has no autonomous drive controller or physical interface.

## Scene and profile

[Practice manifest](config/practice.json) defines the spawn, lane segments,
and in-path and adjacent obstacle placements in the `practice` world.
Gazebo's markings and obstacle come from this same manifest. The lane uses
continuous 20 mm white stripes with 350 mm between inner edges, following
the [TechFest dimensions](../../../docs/reference/techfest-racetrack.md#road-surface-and-markings).
Its gentler 1.50 m radius and longer departure straight make a reproducible
qualification rehearsal. The obstacle is a high-contrast static box with
declared dimensions and placement. The scene values are rehearsal geometry.

[Vehicle profile](config/profile.yaml) defines provisional dimensions, mount
positions, conservative footprint and motion limits. The Xacro uses the
profile for the drive system and sensor geometry. `base_link` is at the
rear axle with x forward, y left and z up. The body and wheels follow the
v1 stock dimensions. The forward camera tilts down 0.30 rad and the level
LiDAR samples 360 degrees at about 0.38 degrees per beam to cover the
newly swept flanks on a turn. Flat-ground projection uses the camera mount plus the
rear-axle height. Physical dimensions, calibration, traction and actuation
need commissioning before any corresponding vehicle claims.

## ROS interfaces

| Topic | Source and use |
| --- | --- |
| `/clock` | Single Gazebo practice-world clock. |
| `/camera/image_raw`, `/camera/camera_info` | Sensor-data QoS with `camera_optical_frame`. |
| `/scan`, `/imu/data` | Sensor-data QoS with `laser_link` and `imu_link`. |
| `/joint_states`, `/tf`, `/tf_static` | Joint animation and the robot's local frame tree. No operational world-to-base transform. |
| `/sim/odometry` | Gazebo OdometryPublisher estimates body twist from simulated model motion at the rear axle. Only twist is used at runtime, for simulation standstill. Pose is in `simulation_motion_reference`. |
| `/sim/truth` | Independent Gazebo PosePublisher at 50 Hz. Model origin in the `practice` world frame, for scoring and visual context only. |
| `/sim/cmd_vel` | ROS-to-Gazebo bridge to the stock Ackermann system. Full bringup uses the session's authorized adapter as the writer; standalone simulation does not start that adapter. |

No wheel encoder or tracking odometry is bridged. No pose data crosses into
the motion path. The command bridge, Gazebo and spawn failure are supervised
by launch. Loss of the command bridge ends the simulation because the
stock Gazebo Ackermann system retains its last setpoint.

## Isolated component checks

Build and source the workspace, then run the component to inspect transport:

```bash
ros2 launch uamc_sim practice_sim.launch.py
```

Use `obstacle:=adjacent` or `obstacle:=absent` for the alternative
placements. The defaults `camera:=true` and `lidar:=true` can be changed to
withhold the corresponding ROS bridge. `headless_rendering:=false` uses the
display server for offscreen sensor rendering when EGL headless rendering is
unavailable. Use an unused ROS domain other than replay's 97; the standalone
launch does not yet reject 97. A second UAMC simulator for the same user
and ROS domain is rejected by the simulator lock.

For direct Gazebo diagnostics, use the same `GZ_PARTITION` as the launch.
If none was set when launching, use `uamc_practice_<domain>`, where `<domain>`
is the numeric ROS domain (0 by default). For example, from the launch shell
with an unset or canonical decimal `ROS_DOMAIN_ID`:

```bash
export GZ_PARTITION="${GZ_PARTITION:-uamc_practice_${ROS_DOMAIN_ID:-0}}"
gz topic -l
gz service -s /world/practice/remove --reqtype gz.msgs.Entity \
  --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'name: "practice_obstacle" type: MODEL'
```

Removing an obstacle is a simulation fault or lifecycle test. Reload the
session to restore the published layout.

## Bag-free launch coverage

The [bringup Ament checks](../uamc_bringup/README.md#launch-checks-and-simulation-smoke-tests)
inspect generated SDF, robot description, spawn arguments and bridge YAML
without starting the simulator or ROS nodes. They exercise the standalone
obstacle and sensor options and the combined launch for both Qualification
and Basic with matching inputs.
They do not prove that Gazebo loads the generated files, publishes the
sensors, or tears down its bridges and releases ownership at runtime.

### Combined session precedence

Finding 8 remains open. The combined launch currently passes obstacle and
sensor options as both launch arguments and session settings. Profile and
scene come from the session file, but fixture and sensor selections can
still come from the arguments. A passing matching-input test is not evidence
that the saved session wins when the two sources disagree.

For Round 4, extend the bag-free test at the simulator include boundary:
record a valid session with an in-path obstacle, camera off and LiDAR on;
assemble with conflicting `obstacle:=absent`, `camera:=true` and
`lidar:=false` arguments. Use temporary lock and artifact directories and do
not execute the assembled children. Verify the obstacle in the generated
SDF matches the selected pose from `session.json`, and verify that bridge
YAML keeps `/scan` and `/clock` but omits both camera topics. Check that the
saved settings have not changed and keep a standalone case proving the
public arguments still take effect without a session snapshot.
