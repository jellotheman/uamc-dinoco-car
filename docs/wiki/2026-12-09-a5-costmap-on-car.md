# A5 rolling local costmap on the car

2026-12-09 · branch `A5` at `e1e6352` (built on the Pi in the `uamc-jazzy`
container) · ticket **T5** of the
[A5 plan](../development/plans/2026-12-09-a5-rolling-local-costmap.md).
Decisions: [A5 decisions](2026-12-09-a5-rolling-local-costmap-decisions.md).
Inputs from [A4 on the car](2026-12-09-a4-ekf-on-car.md) and
[A3 on the car](2026-12-08-a3-sensor-bridge-on-car.md).

## Setup

- After `git pull`, `rosdep install` added `ros-jazzy-nav2-costmap-2d`
  1.3.14 to the container. An incremental `colcon build
  --packages-up-to uamc_bringup` took 46 s.
- `physical_sensors.launch.py` ran on domain 78, starting:
  - the bridge;
  - static TF;
  - the EKF;
  - the scan watchdog;
  - the LiDAR;
  - `/local_costmap/local_costmap`.
- Drive power was isolated, and the user placed objects and pushed the car
  by hand. The room is cluttered; nothing else was within about 0.6 m of
  the car.
- A supervisor probe (scratchpad, not committed) recorded, per run:
  - the last costmap grid;
  - the last scan;
  - the `odom` pose;
  - topic rates;
  - lethal cells by bearing, in `base_link`.
- The costmap became active as soon as the EKF's `odom` appeared. For about
  2.4 s while the LiDAR spun up, it logged "observation buffer has not been
  updated" warnings, then stopped.

## Results

**2026-12-13 clarification:** The `inf` values below were observed on the ROS
scan, but the pinned driver generated `inf` both for invalid returns and for
unpopulated angular bins. The A5 box and clearing observations remain valid;
they did not establish that every `inf` represented an observed-clear ray. See
the [T11 scan investigation](2026-12-13-physical-command-cadence.md).

| Check | Result |
| --- | --- |
| Rates | Costmap about 1.7 Hz (publish 2 Hz), scans 10.0 Hz, `odom` 50–51 Hz |
| Grid | 60 × 60 at 0.05 m in `odom`; 0 unknown cells after the first scans (the room is enclosed within the window) |
| Own body | The highest cost under the footprint was **0** in every run |
| No-return rays | The C1 reports them as **`inf`** (42–72 of 720 rays per scan), with none at 0 or `range_max`. With `inf_is_valid` they clear. 2–4 rays per scan fall under `range_min` (0.15 m) behind the car and are dropped. |
| Box ahead (run 2) | Wash bag about 0.40 m past the bumper: lethal straight ahead (±15°) at about 0.66 m from `base_link`. The raw scan puts its face 0.509 m from the LiDAR centre. |
| Clearing (run 2) | With the bag removed, the cells cleared. The nearest return straight ahead went back to about 1.2 m. |
| Box left (run 3c) | Tall box placed 0.30 m from the left tyre's outer face (expected y = 0.4025 m): scan face at **y = 0.411 m** (median of 43 points), marked on the left |
| Push (run 4c) | Car pushed 30 cm along a scale. The scan showed the front box 0.311 m closer, and `odom` moved 0.288 m. The box's face stayed within **2.6 cm** in `odom`. The window origin moved, and 109 newly exposed cells read unknown. |

### LiDAR position and range

- The user taped the bag at 0.40 m from the front bumper and 0.448 m from
  the front of the LiDAR puck. With the bumper at x = 0.281 m and the puck
  radius about 2.8 cm, these put the bag 0.681 m and 0.686 m ahead of the
  rear axle. That is consistent with `laser_link` x = 0.210 m, which stays
  as it is.
- The scan put the face about 2–3 cm further, at 0.719 m. The beam hits the
  bag's sloping face near the top, a little behind the base edge the user
  measured, so most of that gap is geometry. What remains is within the
  C1's accuracy.
- The user confirmed the LiDAR's height matches the 175 mm estimate.

### Low objects and the scan plane's tilt

The scan plane isn't level. It dips forward:

| Object | Where | Seen? |
| --- | --- | --- |
| 14 cm wash bag (a triangular prism) | 0.40 m past the bumper (about 0.48 m from the LiDAR) | Yes |
| Same bag | about 0.9 m past the bumper (about 1.0 m from the LiDAR) | Yes |
| Same bag | 0.30 m from the left tyre (beside the car) | **No**: the raw scan matched the empty run within 1 cm in every 10° sector |
| 20 cm box | 0.30 m from the left tyre | **No** |
| Tall box | 0.30 m from the left tyre | Yes |

- A level plane at 175 mm could never hit a 14 cm object. Seeing it ahead,
  but not beside the car, means the plane dips forward. The A3 rest
  accelerometer reading (−0.33, −0.87, 9.50 m/s² in sensor axes) puts the
  chassis about 5° nose-down and about 2° left side up.
- The 20 cm box's miss suggests the plane is slightly higher beside the car
  than 175 mm, which fits the left side being up. This wasn't measured.
- A plane dipping about 4–5° reaches the floor about 2–2.5 m ahead. Nothing
  showed a floor return in this room; glossy tiles at that grazing angle
  probably reflect the beam away. The track surface may behave differently.

### Push and odometry

- **Run 4b, discarded.** The power wire snagged and the wheels slid. The
  scans measured a 0.311 m push, but `odom` moved only 0.184 m with a 2°
  turn. The bridge reported no lost frames or resyncs, so the encoder simply
  didn't turn. The costmap followed the wrong `odom` as it should: it
  re-marked the box's new face 13 cm closer in `odom`. The old cells behind
  the face couldn't clear, because the box blocks the view of them.
- **Run 4c, the clean rerun.** `odom` moved 0.288 m against 0.311 m by scan,
  and the user measured "almost exactly 30 cm" on the scale. The 2 cm
  shortfall fits a little slip from start-up friction.

### Shutdown

- At the end of the session the costmap node exited with SIGSEGV (-11), as
  expected (the upstream bug in the
  [decisions page](2026-12-09-a5-rolling-local-costmap-decisions.md)).
- Its wrapper had set the core limit to 0, checked at
  `/proc/<pid>/limits`. No core file was written anywhere in the container.
- `rplidar_node` again needed escalation to stop.

## Follow-ups

- **A6-phys:** the scan-plane tilt and low obstacles. See the carried-forward
  item in the
  [pre-Increment 3 plan](../development/plans/2026-12-06-pre-increment-03-physical-navigation.md).
  Check floor returns on the real track surface, since the plane reaches the
  floor about 2–2.5 m ahead.
- **A6-phys:** a tangled cable or a shove makes the wheels slide, and `odom`
  then under-reads without any fault being reported. Keep cables clear
  during trials.
