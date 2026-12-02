# Qualification practice simulator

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
| `/sim/cmd_vel` | ROS-to-Gazebo bridge to the stock Ackermann system. Writes come from the session's authorized adapter. |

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
unavailable. A second simulator in the same ROS domain is rejected.

For direct Gazebo diagnostics, use the partition configured by the caller.
The default derives from the ROS domain.

```bash
export GZ_PARTITION="uamc_practice_${ROS_DOMAIN_ID:-0}"
gz topic -l
gz service -s /world/practice/remove --reqtype gz.msgs.Entity \
  --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'name: "practice_obstacle" type: MODEL'
```

Removing an obstacle is a simulation fault or lifecycle test. Reload the
session to restore the published layout.
