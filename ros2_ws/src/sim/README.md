# Simulation

Simulation provides a virtual car and practice environments for developing the driving stack without driving the physical vehicle. It connects Gazebo Harmonic to the same ROS 2 perception and control components used by the rest of the project.

## How it fits together

Scenario files select a world, spawn pose and RViz configuration. The available scenarios are `practice`, `hairpin` and `competition`; their worlds and configuration live in this module. The vehicle model comes from [description](../description/README.md). A command adapter translates the final steering and speed command into a simulator velocity command and has a timeout. Launch supervision and a session lock manage the simulator process and avoid conflicting sessions.

All scenarios select the shared `config/dashboard.rviz` layout, with
`odom` fixed frame, saved Follow car and Overhead views, raw camera, local
sensors, paths and estimated odometry history. The [dashboard panel](../dashboard/README.md)
shows safety status and controls. Optional lane diagnostics and obstacle
corridor markers are enabled by `visualization_debug:=true`; they are off by
default. The lane diagnostic is a bird's-eye view, separate from raw camera.

## Scenario selection

Launch arguments select startup resources, unlike node parameters that tune a
running node's configuration. Scenario selection validates that the SDF contains
exactly one world and derives its internal name, which can differ from the file
name. Spawn and other world-scoped services use that name; Gazebo can also use
world-qualified clock topics. When adding worlds, review the bridge's fixed topic
names and the single-clock assumption. The upstream Simon Li Simulator targets
ROS 1 and Gazebo Classic; it is not a drop-in Jazzy/Harmonic simulator.

## Shared command and backend differences

The final `/drive/command` is shared with the intended real-car backend: `AckermannDriveStamped` carries speed in m/s and virtual steering angle in radians. Only the output conversion differs. This adapter publishes `Twist` with `linear.x = speed` and `angular.z = speed * tan(steering_angle) / wheelbase`, then `ros_gz_bridge` converts that ROS message into Gazebo's message type. The hardware adapter maps speed/angle to calibrated normalized serial commands; Gazebo does not consume ESP32 command strings.

At zero speed this Twist conversion carries no steering angle, so it cannot represent arbitrary steering while stationary. Independent steering and wheel interfaces would address that if needed. For the current recommendation and the ros2_control alternative, see [vehicle command architecture](../../../docs/reference/vehicle-command-architecture.md).

## ROS 2 architecture

`uamc_sim` contains the simulator launch, scenario handling, adapter, worlds and bridge configuration. `vehicle_sim.launch.py` starts the simulated vehicle and bridge. `config/bridge.yaml` carries simulation clock, camera, LiDAR, IMU, joint states and wheel odometry from Gazebo to ROS, and `/sim/cmd_vel` from ROS to Gazebo. The `ackermann_adapter` subscribes to `/drive/command` and publishes `/sim/cmd_vel`. The normal full-stack entry point is [bringup](../bringup/README.md), which also starts perception, control, localization and fake I/O.

For setup and launch options, see the [operation guide](../../../docs/operation.md) and [simulation validation](../../../docs/archive/simulation-validation.md). Simulated geometry and fake readiness do not establish physical vehicle performance or safety.

## Competition reference course

`competition` is a hand-traced approximation of the supplied track sketch,
with the start spur, parking bays, red bus lane, city intersections, zebra
crossings, speed curve, highway, roundabout, variable-width roads and a deliberate
missing-marking gap on the northeast loop. It uses the existing bridge, vehicle,
shared RViz dashboard and scenario resolver. No external models are downloaded.

The sketch provides no survey or dimensions. The provisional scale is 0.0173 m
per reference pixel: a 28-pixel narrow street has about 0.449 m of clear width
between 35 mm markings. The complete layout is approximately 27 x 18 m. The
image's lower-left axis marker becomes the world origin; image right is +x and
image up is +y. Two-way roads are wider. This geometry is not an official course
or an assurance that every turn fits the car's controller.

The deterministic spawn is just beyond the checkered start line, aligned with the start curve.
The region labeled random starting point is represented by its road geometry;
it does not randomize startup. White markings use a visual-only mesh and the red bus lane uses flat
visual-only boxes. The ground, 8 cm ramp, tunnel and roundabout island have collision geometry.
The tunnel has about 55 cm roof clearance. Traffic-light props are static red,
without a ROS topic or signal timing. There is no simulated fog.

This is an exploratory environment for features still to be implemented.
The current stack has no route selection at junctions, traffic-light behavior,
parking maneuver, bus-lane rules, speed-curve policy or lap completion logic.
Both lane boundaries are still required, and lane projection assumes flat
ground; the ramp, markings, intersections and gaps can invalidate perception
and stop the run. The Round 1 action still means obstacle-stop, not a complete
competition mission. No obstacle is placed across the spawn route to manufacture
a successful mission. Start disarmed as usual and inspect local perception before
arming. See [operation](../../../docs/operation.md#select-a-simulation-scenario).

Geometry is authored in `worlds/generate_competition.py`. Regenerate the SDF,
mesh assets and geometry metadata together from the project root:

```bash
python3 ros2_ws/src/sim/worlds/generate_competition.py
# Optional labeled overhead preview (requires Pillow):
python3 ros2_ws/src/sim/worlds/generate_competition.py --preview /tmp/uamc-competition.png
```

Rebuild `uamc_sim` after regeneration. `worlds/competition_geometry.json`
records the coordinate conversion, spawn, feature locations and limitations;
it is descriptive metadata, not a route planner input.
