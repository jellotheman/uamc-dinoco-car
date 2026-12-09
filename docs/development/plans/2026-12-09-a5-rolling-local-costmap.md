# A5 rolling local costmap plan

2026-12-09. Implementation plan for task **A5**, with the user task **U3**,
of the [pre-Increment 3 plan](2026-12-06-pre-increment-03-physical-navigation.md),
based on `v2` at `f957500`. Integration branch: `A5`. Decisions and their
reasons are recorded in the
[A5 decisions wiki page](../../wiki/2026-12-09-a5-rolling-local-costmap-decisions.md).
Orchestrated with the `chief-of-staff` skill: one Sonnet implementer
subagent per ticket, run one after another, then an Opus review with the
`code-review` skill.

## Problem

A6 (Nav2 Regulated Pure Pursuit) needs a rolling local costmap that follows
the car in `odom`. On 2026-12-09 the car has stamped `/scan` (A3) and
`odom → base_link` from the wheel-plus-IMU EKF (A4), but nothing builds a
costmap from them. Several pieces are missing or unmeasured:

- **Outline.** The car's outline (U3) has never been measured. The only
  dimensions are the stock 345 × 205 mm body.
- **Mounts.** The LiDAR x offset is an estimate.
- **Sim `odom`.** The sim has no `odom → base_link`, so no costmap can run
  in the practice graph.
- **Defaults.** `nav2_costmap_2d`'s defaults fail silently for this car. They:
  - load a map layer we don't have;
  - never clear obstacles;
  - drop every LiDAR hit above the ground plane.

## Solution

- **U3:** the user measures the outline and the LiDAR (and IMU) mount from
  the rear-axle centre, following the step-by-step guide below.
- **Physical costmap:** the maintained `nav2_costmap_2d` standalone node
  (`local_costmap`, namespace `/local_costmap`) runs as a child of
  `physical_sensors.launch.py`. It uses a rolling window in `odom`, an obstacle
  layer fed by `/scan`, and an inflation layer. It configures and activates
  itself (`autostart_node`). Its settings and the measured outline live in the
  physical profile and reach the node only through the session snapshot, like
  the EKF's.
- **Sim:** a small sim odometry relay turns `/sim/odometry` into
  `odom → base_link` on `/tf` and `nav_msgs/Odometry`. The same costmap then
  runs in `practice.launch.py`. A6-sim reuses the relay.
- **Tests:** a synthetic test runs the installed costmap node against
  synthetic TF and scans in `./scripts/test-ros.sh`. It checks:
  - marking and clearing;
  - unknown space;
  - the cells under the footprint stay free;
  - the window follows the car;
  - 100 ms-old scan stamps.

  `./scripts/test-sim.sh quick` checks that the practice graph still starts,
  runs and scores with the costmap in it.
- **On the car:** a box check confirms that a real object marks and clears.
- **Separation:** the costmap stays advisory. Nothing in motion authority or
  the stopping assessment reads it.

## User stories

1. As the A6 author, I want a costmap on `/local_costmap/costmap` in `odom`
   that rolls with the car, so that RPP can use it unchanged.
2. As the A6 author, I want the same costmap in the practice simulation, so
   that RPP can be developed and benchmarked in sim first.
3. As the operator, I want the car's measured outline used as the costmap
   footprint, so that the car's own body is never marked as an obstacle and
   clearance is real.
4. As the safety reviewer, I want `stopping_assessment` and
   `motion_authority` to keep reading `/scan` directly and never the costmap,
   so that a costmap fault can't weaken the independent stopping check.
5. As the team, I want the costmap settings and footprint in the reviewed
   physical profile and recorded in each session snapshot, so that a run
   can't silently use different settings.
6. As a reviewer, I want marking, clearing, unknown space and footprint
   clearing proven offline with the real node, so that
   `./scripts/test-ros.sh` catches a broken namespace, layer, height filter
   or frame without the car.
7. As the operator, I want unseen space reported as unknown, not free, so
   that a later planner doesn't drive into space the LiDAR never saw.
8. As the operator, I want the limits of `odom` and scan freshness written
   down, so that A6 knows what to gate on:
   - the EKF coasts after its inputs stop;
   - the costmap keeps its last obstacles when scans stop.
9. As the A6-sim author, I want one sim odometry source shared with A5, so
   that it isn't built twice.

## Implementation decisions

- **Node.** `nav2_costmap_2d`'s standalone executable runs with node name
  `local_costmap` and namespace `/local_costmap`, and with `autostart_node`
  true. There is no lifecycle manager and no bond. Parameters are a Python
  dict built from the snapshot; the parameter-file key is never relied on,
  because a wrong key fails silently.
- **Layers.**
  - `plugins: [obstacle_layer, inflation_layer]`. Setting this explicitly is
    what stops the default static layer loading.
  - Plugin types use the `nav2_costmap_2d::ObstacleLayer` and
    `nav2_costmap_2d::InflationLayer` form.
  - One observation source, `scan`: `LaserScan` on `/scan`, with
    `marking` and `clearing` true and `inf_is_valid` true.
  - Obstacle height window from -0.1 m to 2.0 m, on both the source and the
    layer, because the scan plane sits about 0.13 m above `base_link`.
  - `obstacle_max_range` 2.5, `raytrace_max_range` 3.0, min range from the
    profile.
- **Window.**
  - `global_frame: odom`, `robot_base_frame: base_link`, `rolling_window` true.
  - Window, resolution and timing from the profile. The starting values,
    CHOSEN:
    - width and height 3 m (integers, as the node requires);
    - resolution 0.05 m;
    - update 5 Hz, publish 2 Hz;
    - `transform_tolerance` 0.3 s.
  - `track_unknown_space` true; `always_send_full_costmap` true, so that
    tests and recordings see whole grids.
- **Footprint.**
  - A new required `footprint` profile group holds the measured U3
    distances from the rear-axle centre (front, rear, left, right) with
    provenance.
  - The launch builds the costmap's polygon string from them. A small
    `footprint_padding` comes from the costmap group.
  - The sim uses its own profile footprint (`footprint_front/rear/half_width`)
    read-only. The five existing consumers of those fields are untouched.
- **Profile.**
  - A new required `local_costmap` group holds the tunables above and
    `expected_update_rate` for the scan, with provenance. Topics, frames,
    layer types and the namespace are constants in code (as A4 did for the
    EKF inputs).
  - U3's mount measurements replace the `laser_link` (and `imu_link`)
    estimates.
  - Bump `profile_revision`.
- **Physical launch.** Start the costmap only when the LiDAR is enabled,
  after `ekf_filter_node`. Add an `exec_depend` on `nav2_costmap_2d`.
- **Sim odometry relay.**
  - A small C++ node subscribes to `/sim/odometry` and publishes:
    - `odom → base_link` on `/tf`;
    - `nav_msgs/Odometry` with pose in `odom`, twist in `base_link`.
  - Pose is the measured Gazebo odometry relative to its first sample.
  - It never reads `/sim/truth`, and it carries `use_sim_time`.
  - It and the costmap join the practice graph but stay out of
    `RECORD_TOPICS`, so `session_monitor` doesn't start requiring them.
  - The sim costmap's tunables come from a shared builder, so the sim and the
    car use one set of layer and window settings; only the footprint differs.
  - Where the relay lives (`uamc_sim` or `uamc_bringup`) is the implementer's
    call after reading both READMEs. It is recorded on the decisions page.
- **Stale data.** The costmap keeps its last obstacles when scans stop and
  only logs a warning. The scan watchdog stays the LiDAR fault source.
  `odom`'s coasting after input loss is recorded as a known limitation. A
  diagnostics-based gate on the bridge's topic statuses is deferred to
  A6-phys, the first consumer that moves the car.
- **Separation from authority.** Nothing is added to `/perception/*`,
  `/drive/*` or `/authority/*`. `/scan` keeps its QoS, frame and stamps. The
  costmap's footprint is its own parameter.
- **Design text.** Update the stale "the car lacks wheel odometry" lines in:
  - `interface-control.md:91`;
  - `system-architecture.md:142,158,160,230,241`;
  - `system-requirements.md:178`;
  - `verification-validation.md:124`;
  - `concept-of-operations.md:207`.

  Each is updated as a dated statement of what A4 and A5 delivered. The
  inspection reference stays as dated history.

## Testing decisions

- Test through public interfaces:
  - the profile through the loader;
  - the launch through `plan()` with injected factories;
  - the costmap and relay through their ROS topics and TF.
- **Profile and launch:**
  - the new groups are required and strict;
  - the polygon string is built from the footprint;
  - the costmap parameters equal the snapshot;
  - `plugins` excludes the static layer;
  - the costmap starts only with the LiDAR enabled, after the EKF;
  - the snapshot wins over arguments.
- **Synthetic costmap test** (new file, domain 87, `PR_SET_PDEATHSIG` like
  `ekf_synthetic_test`). It starts the installed costmap node with the
  launch-built parameters and the profile's static TF. It publishes 50 Hz
  `odom → base_link` and `LaserScan` stamped 0.1 s in the past. Checks:
  - a return at 0.6 m ahead marks a lethal cell at the right `odom` position;
  - a later far return clears it;
  - cells under the footprint are free;
  - unseen cells read -1;
  - moving `odom` moves the window origin;
  - `/local_costmap/published_footprint` matches the profile.

  If `nav2_costmap_2d` is missing, the test fails rather than skips.
- **Relay test:** a gtest or launch test feeds `/sim/odometry` messages and
  checks the TF, the frames, the first-sample origin and the twist
  pass-through.
- **Sim gate:** `./scripts/test-sim.sh quick` must still pass both cases
  with the relay and costmap in the graph. If it's cheap,
  `practice_smoke.py nominal` also checks that `/local_costmap/costmap`
  arrives.
- Gate: `./scripts/test-ros.sh` and `./scripts/test-sim.sh quick`. Iterate
  with `--incremental` and finish with the clean runs.
- Prior art:
  - `test_ekf_synthetic.py`;
  - `test_physical_profile.py`;
  - `test_physical_sensors_launch.py`;
  - `practice_smoke.py` (its `remove_obstacle` case);
  - an earlier scratch rig, which was not committed.

## Tickets

Run in order. Each is blocked by the one before it, except U3, which the
user can do at any time before T2 sets the profile values.

### U3: Measure the outline and sensor mounts (user)

> **Changed on 2026-12-09.** The user measured the outline as a 330 × 205 mm
> rectangle seen from above, with nothing outside the tyres' outer faces
> except slightly the bumpers. The supervisor placed it from the known
> geometry instead of the full guide below (see the
> [decisions page](../../wiki/2026-12-09-a5-rolling-local-costmap-decisions.md)):
> front 0.281 m, rear 0.049 m, left and right 0.1025 m from the rear-axle
> centre, with about 1.5 cm error, so `footprint_padding` is 0.02 m. The
> LiDAR x offset is checked in T5 with a flat box measured from the puck and
> the bumper. The guide stays as a fallback.

- [x] Outline front, rear, left and right from the rear-axle centre (330 ×
      205 mm rectangle, placed from the wheelbase and tyre size).
- [x] LiDAR forward position: checked with the taped box in T5 (0.210 m kept).
- [x] IMU board position: left as the A3 hand estimate (the EKF uses only yaw rate).

### T1: Profile groups and costmap in the physical launch

`footprint` and `local_costmap` profile groups, a shared parameter builder,
the costmap child in `physical_sensors.launch.py`, and the
`nav2_costmap_2d` exec dependency.

- [x] The loader rejects missing, unknown, duplicate and placeholder fields
      in both groups, and a footprint that doesn't enclose the rear-axle
      centre.
- [x] Launch test:
      - the parameters equal the snapshot;
      - the polygon is right;
      - the plugin list is right;
      - the frames are `odom` and `base_link`;
      - the costmap starts only with the LiDAR enabled, after the EKF.
- [x] Bringup README: costmap section, topics, stale-data and coasting
      caveats.

### T2: Synthetic costmap test

Real `nav2_costmap_2d` with launch-built parameters against synthetic TF and
scans, registered in the bringup tests.

- [x] Marking, clearing, footprint-free, unknown -1, window following and
      the 100 ms scan age all pass.
- [x] Fails, not skips, when `nav2_costmap_2d` is missing.
- [x] Full `./scripts/test-ros.sh` passes.

### T3: Sim odometry relay and costmap in the practice graph

The relay node, the costmap in `practice.launch.py` with `use_sim_time`, the
relay test, and README updates.

- [x] Relay test passes; `/sim/truth` is never read.
- [x] `./scripts/test-sim.sh quick` passes both cases.
- [x] Recorded topics and `session_monitor` requirements unchanged.

### T4: Design text and carried-forward items

- [x] Stale "no wheel odometry" lines updated in the design docs.
- [x] A5 carried-forward items ticked or reassigned in the
      pre-Increment 3 plan.

### Review

An Opus reviewer runs the `code-review` skill against `v2..A5` (Standards
and Spec axes). A Sonnet implementer fixes the accepted findings, then the
full gates run again.

### T5: Pi build and on-car check (with the user)

Push `A5` to GitHub (only with the user's go-ahead). Then:

1. `git pull` and `rosdep install` in the `uamc-jazzy` container.
2. Rebuild.
3. Run the sensors launch with drive power isolated.

- [x] `/local_costmap/costmap` at about 2 Hz in `odom`; node active. (CPU
      load not recorded; carried forward to A6-phys.)
- [x] A flat box ahead, measured from the LiDAR puck and from the front
      bumper, marks lethal cells at the right place; removing it clears them
      within a few scans. The puck distance checks the range; the bumper
      distance corrects the `laser_link` x estimate if they disagree by more
      than about 2 cm.
- [x] Box to the side marks on the correct side.
- [x] The car's own body is never marked.
- [x] The C1's convention for a ray with no return (inf, 0 or `range_max`)
      recorded, and clearing into open space confirmed.
- [x] Push the car 1 m by hand (30 cm in the small room): the window follows and the box stays put
      in `odom`.
- [x] Wiki evidence page. Tick U3 and A5 in the pre-Increment 3 plan.

Evidence: [A5 costmap on the car](../../wiki/2026-12-09-a5-costmap-on-car.md).

## U3 measuring guide

All distances are in millimetres, measured horizontally from the
**rear-axle centre**: the point on the floor midway between the two rear
hub centres. Forward is towards the front bumper; left is the car's left
when you stand behind it, looking forward.

**You need:**

- a tape measure or 30 cm ruler;
- masking tape and a pen;
- two flat-sided boxes or thick books that stand upright;
- the tiled floor from the A4 runs (tile joints give square lines).

The car is unpowered for drive. Sensor power doesn't matter.

### Step 1: Square the car to the tiles

1. Put the car on the tiles with the steering straight. Look along the
   front wheels from in front: they should be parallel to the rear wheels.
2. Pick a tile joint running front to back, about 5–10 cm to the left of
   the car.
3. Measure from that joint to the outside of the left rear tyre, then to
   the outside of the left front tyre, both at floor level.
4. Nudge the car until the two readings agree within 2 mm. Now the car's
   centreline runs along the tile grid.

**Mistake:** the readings differ by more than 2 mm after nudging, because
the front wheels aren't straight. **Recovery:** straighten the steering by
hand and repeat step 1.

### Step 2: Mark the rear hubs

1. On each side, hold the ruler upright against the centre of the rear
   wheel's hub cap. Put a strip of tape on the floor under it and draw a
   tick where the ruler touches the floor.
2. Label the ticks **HL** (left) and **HR** (right).

**Mistake:** the ruler leans. **Check:** sight it against a door frame or
the box edge. A 5° lean at 42 mm hub height costs about 4 mm.

### Step 3: Mark the four extremes, without moving the car

For each side, stand a box on the floor with its flat face along a tile
joint. Slide it in until it **just touches** the part of the car that sticks
out furthest on that side. Then draw a line on tape along the box face.

| Line | Usually touches | Watch for |
| --- | --- | --- |
| **F** (front) | front bumper | LiDAR or camera mount sticking out further |
| **B** (back) | rear bumper or cut-off switch | the mushroom cut-off, a battery strap |
| **L** (left) | left tyre sidewall bulge | mounts, the Pi enclosure |
| **R** (right) | right tyre sidewall bulge | as above |

- Count every rigid part, including tyres and bumpers.
- Leave out loose cables, but note any that hang outside a line.
- Write down which part each line touches.

**Mistakes and recovery:**

- **The car moved when the box touched it.** Check that the HL and HR ticks
  still sit under the hub centres. If either is off by more than 2 mm, go
  back to step 1.
- **You pushed the box into a bumper and the bumper flexed.** Redo that
  line with the box only touching.

**While the left and right boxes are in place, measure the LiDAR sideways
position:**

1. Measure horizontally from the left box face to the left side of the
   LiDAR puck. Record it as **dL**.
2. Do the same from the right box face to the right side of the puck.
   Record it as **dR**.
3. Hold the ruler level; a set square or a second box helps.

### Step 4: LiDAR and IMU along and up

Do these with the car still in place:

1. **LiDAR forward position.** Hold the ruler upright at the front edge of
   the LiDAR puck and tick the floor. Do the same at the back edge. The
   supervisor takes the middle.
2. **LiDAR height.** Measure from the floor to the middle of the C1's dark
   scanning window, the band the laser looks out of.
3. **Rear hub height.** Measure from the floor to the rear hub centre. It was
   42 mm in the earlier inspection.
4. **IMU (optional).** If the BNO055 board is visible, tick the floor under
   its centre and measure its height above the floor. Skip it if it's
   enclosed.

### Step 5: Lift the car away and measure on the floor

Lift the car straight up, so the tape stays put. Measure each of these
twice:

| # | Measure | Record as |
| --- | --- | --- |
| 1 | HL to HR | track |
| 2 | Perpendicular from HL to line F, and from HR to line F | F_L, F_R |
| 3 | Perpendicular from HL to line B, and from HR to line B | B_L, B_R |
| 4 | Perpendicular from HL to line L | a |
| 5 | Perpendicular from HR to line R | b |
| 6 | Perpendicular from HL to the LiDAR front and back ticks | Lf, Lb |
| 7 | Perpendicular from HL to the IMU tick, and sideways from HL | If, Is |

"Perpendicular" means along the tile grid: lay the tape along the tile
joints.

- **Tolerance:** each pair of repeats within 3 mm. Also F_L and F_R within
  4 mm, and B_L and B_R within 4 mm. If F_L and F_R differ by more, the car
  wasn't square: redo from step 1.
- **Recovery for a single bad number:** re-measure only that number. The
  tape lines stay valid as long as nobody walks on them.

### Summary

| Measurement | Tolerance | Mistake to watch |
| --- | --- | --- |
| Car square to tiles | 2 mm, front to rear tyre | Steering not straight |
| Hub ticks | Ruler upright | Leaning ruler |
| F, B, L, R lines | Box just touching | Car pushed; bumper flexed |
| dL, dR (LiDAR sideways) | Ruler level | Measuring to the cable |
| LiDAR front and back ticks | Ruler upright | Ticking the mount, not the puck |
| LiDAR window and hub heights | 2 mm | Measuring to the puck top |
| Floor distances | Repeats within 3 mm | Tape not along the joints |

Send the numbers as a list. The supervisor turns them into front, rear, left
and right from the rear-axle centre, plus the LiDAR and IMU `xyz`.

## Out of scope

- A global costmap, a `map` frame, and any planner or controller (A6).
- Any consumer of the costmap in motion authority or the stopping
  assessment.
- A diagnostics-based `odom` freshness gate (A6-phys).
- A sim EKF fed by A3-shaped sim topics (the relay is enough for A5 and
  A6-sim).
- Voxel layers, extra observation sources (camera), and keepout or speed
  filters.
