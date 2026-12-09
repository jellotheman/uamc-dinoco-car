# A5 rolling local costmap decisions

2026-12-09 · `v2` at `f957500` · Task **A5** (with **U3**) of the
[pre-Increment 3 plan](../development/plans/2026-12-06-pre-increment-03-physical-navigation.md).
Implementation plan and tickets:
[A5 rolling local costmap plan](../development/plans/2026-12-09-a5-rolling-local-costmap.md).
This page is the Chief of Staff record for A5. Later findings are added as
new dated entries. Earlier entries are marked superseded, not rewritten.
Inputs come from [A4 on the car](2026-12-09-a4-ekf-on-car.md),
[A4 decisions](2026-12-09-a4-wheel-imu-ekf-decisions.md) and
[A3 on the car](2026-12-08-a3-sensor-bridge-on-car.md).

## Decisions on 2026-12-09

The user took the supervisor's recommendation on all five questions.

- **Costmap in the physical sensors launch.** `nav2_costmap_2d` runs as a
  child of `physical_sensors.launch.py`, with `footprint` and
  `local_costmap` groups in the strict physical profile, as A4 did for the
  EKF. Rejected: a separate costmap launch.
- **Sim odometry relay.** A small relay turns `/sim/odometry` into
  `odom → base_link` and `nav_msgs/Odometry` in sim. It never reads
  `/sim/truth`, and A6-sim shares it. Rejected: a sim EKF on A3-shaped sim
  topics.
- **Synthetic costmap test.** The real costmap node runs against synthetic
  TF and scans in `./scripts/test-ros.sh`. `./scripts/test-sim.sh quick`
  remains a check that the practice graph still runs. Rejected: costmap
  assertions in the sim smoke cases as the main proof.
- **`odom` freshness gate deferred to A6-phys.** The EKF coasting after
  input loss is recorded as a known limitation of `odom`. A gate on the
  bridge's topic-status diagnostics comes with the first consumer that moves
  the car. Rejected: a gate node in A5.
- **U3 guide in the plan.** The user measures the outline and mounts with
  the step-by-step guide in the plan; the supervisor converts the numbers.

## Research facts on 2026-12-09 (not yet checked on the car)

Sources: the installed `ros-jazzy-nav2-costmap-2d` 1.3.14 in WSL
(installed this session with `ros-jazzy-nav2-lifecycle-manager`), and
upstream source at the 1.3.13 and 1.3.14 tags, which differ only in
version. A scratch rig on domain 91 ran the installed binary headless. The
rig is a supervisor note in the session scratchpad and isn't committed.

- **Standalone node.** `nav2_costmap_2d/nav2_costmap_2d` is a lifecycle
  node.
  - With `autostart_node: true` it configures and activates itself, with
    no lifecycle manager and no bond.
  - Topics are relative to its namespace. Remapping `__node:=local_costmap`
    and `__ns:=/local_costmap` gives `/local_costmap/costmap`.
  - A parameter-file key that doesn't match the node is ignored silently.
- **Silent defaults that are wrong for this car:**
  - the default `plugins` list loads a static (map) layer;
  - `global_frame` defaults to `map`;
  - obstacle-source `clearing` is false;
  - source `max_obstacle_height` is 0, so a scan plane at about 0.13 m
    marks nothing;
  - `track_unknown_space` is false, so unseen cells read free.
- **Marking and clearing worked in the rig.** A return at 0.5 m marked a
  lethal cell (100). A later 5 m return cleared it, and the footprint cells
  stayed 0. The first grid appeared about 0.6 s after TF started.
- **Rays with no return.** Inf, NaN and out-of-range rays are dropped and
  neither mark nor clear. `inf_is_valid: true` turns inf into a clearing
  ray. The C1's convention for a missed ray is unchecked.
- **Stale scans.** With `observation_persistence` 0 the last scan is kept
  forever. Past `expected_update_rate`, the node only logs a WARN every
  cycle; no topic or diagnostic reports staleness. The existing
  `scan_watchdog` stays the fault source.
- **`odom` age.** If the newest `odom` TF is older than
  `transform_tolerance` (0.3 s), the pose lookup fails and the window
  freezes. Without `odom` at startup, activation retries at 2 Hz for 60 s,
  then fails.
- **QoS and topics.** Costmap topics are reliable, transient-local, depth 1.
  The full grid is republished only on size or origin change unless
  `always_send_full_costmap` is true.
- **Size.** The package pulls in `nav2_util`, `nav2_msgs`, `nav2_voxel_grid`,
  `laser_geometry` and `bondcpp`: about 45 MB installed, 34 MB of it
  `nav2_msgs`. CPU cost on the Pi 5 is unmeasured (T5).

## Codebase facts on 2026-12-09 (`f957500`)

- **The stopping check reads the scan directly.** `stopping_assessment`
  (`uamc_perception`) and `motion_authority` each subscribe to `/scan`
  themselves. The footprint fields `footprint_front/rear/half_width` in the
  sim profile have five consumers. The costmap keeps its own footprint
  parameter and adds nothing to `/perception/*`, `/drive/*` or
  `/authority/*`.
- **The sim has no `odom`.** It publishes `/scan` (960 rays, `laser_link`),
  `/imu/data`, `/sim/odometry` (pose in `simulation_motion_reference`) and
  `/sim/truth`, but no `odom → base_link`.
- **Recorded topics.** Adding a topic to `RECORD_TOPICS` in
  `practice.launch.py` makes `session_monitor` require it.
- **Free test domains.** 82 and 87–96 appear unused; A5 takes 87.
- **Stale design text.** The "car lacks wheel odometry" line appears in
  about eight places across `docs/design/`, more than the two the
  carried-forward item names. T4 updates them all.

## U3 outline on 2026-12-09

The user measured the outline from above as a **330 × 205 mm** rectangle.
They noted that nothing sticks out past the tyres' outer faces (the
vertical tangent to each tyre's curved side), except the bumpers slightly.
The user and supervisor dropped the full measuring guide, since later box
checks can catch errors; the supervisor
placed the rectangle from the earlier measurements:

- **Left and right:** 205 / 2 = **0.1025 m** each side, assuming the car is
  symmetric about its centreline (the LiDAR and camera were centred by eye
  in the [inspection](../reference/dinoco-vehicle-inspection.md)).
- **Along the car.** The 232 mm wheelbase and 90 mm tyres (radius 45 mm)
  put the tyres' extremes at +0.277 m and −0.045 m from the rear axle, a
  0.322 m span. The 8 mm left over in the 330 mm length is split evenly
  between the bumpers: **front 0.281 m, rear 0.049 m**.
- **Accuracy.** The user measured quickly with a 30 cm scale aligned to the
  tile grid, and put the error at about 1.5 cm. So `footprint_padding` is
  0.02 m, not the 0.01 m default.
- **LiDAR x is still an estimate (0.210 m).** The A3 box test fits a LiDAR
  about 3 cm further forward with this outline (bag about 30 cm past the
  bumper, measured with a 15 cm scale flipped end over end; seen at x
  0.61–0.62 m). That is within the combined error of the outline, the
  flipped scale and a soft bag's surface, so x is left at 0.210 m. In T5 the
  user places a flat box and measures its distance from the LiDAR puck and
  from the front bumper. The first checks the scan range; the second
  corrects x if the difference is beyond about 2 cm.
- **IMU position** stays the A3 hand estimate. The EKF uses only yaw rate,
  which doesn't depend on the IMU's position.

## T1 findings on 2026-12-09 (`59f4613`, `aecc9c5`, `c1df856`)

- As of `aecc9c5`, `physical_sensors.launch.py` starts the costmap node
  after `ekf_filter_node`, only when the LiDAR is enabled. The node is
  `/local_costmap/local_costmap`, from package `nav2_costmap_2d`. Its
  parameters come from the snapshot's `footprint` and `local_costmap` groups
  through the ROS-free builder `uamc_bringup/local_costmap.py`.
  `profile_revision` is `physical-2026-12-09-5`.
- On domain 91 the implementer ran the installed node with the
  launch-built dict. The dict applies directly to the namespaced node:
  `plugins` is `[obstacle_layer, inflation_layer]`, `global_frame` is
  `odom`, and the node became active and published a 60 × 60 grid.
- Without `odom → base_link`, the node blocks in configure and its
  parameter services don't answer; `ros2 param get` hangs.
- Implementer's choices, not in the plan:
  - min ranges 0.15 m, the C1's minimum; the bumper is 0.07 m from the
    LiDAR;
  - `expected_update_rate` 0.3 s (three scan periods);
  - `observation_persistence` 0;
  - caps on the footprint (1 m a side), window (50 m) and padding (0.5 m).
- `./scripts/test-ros.sh`: 764 tests, 0 failures. `ekf_synthetic_test`
  flaked once under `--ctest-jobs 4` in an incremental run, as recorded.

## T2 findings on 2026-12-09 (`dcbb113`, `2283832`)

- As of `dcbb113`, `costmap_synthetic_test` (domain 87, about 12 s) runs
  the installed `nav2_costmap_2d` 1.3.14 with the `plan()`-built
  parameters and static TF, against a 50 Hz `odom` TF and C1-shaped scans
  stamped 0.1 s old.
- Measured, synthetic:
  - before any scan, everything outside the footprint reads -1;
  - a return at 0.6 m marks lethal cells, the nearest centre 3.5 cm from
    the target;
  - a 5 m return and an `inf` return each clear it (`inf_is_valid` works);
  - cells under the footprint are free (0) from the first grid;
  - the published footprint equals the profile rectangle plus 0.02 m;
  - after a 1 m move with scans off, the obstacle stays lethal at its
    `odom` position and newly reached space reads -1.
- nav2 facts this settled:
  - `published_footprint` is in `odom` at the current pose, not
    `base_link`;
  - the rolling origin lands one cell (0.05 m) short of a whole-metre move.
    The implementer's one-cell tolerance sat exactly on that, so the
    supervisor widened it to 1.5 cells in `2283832`.
- Not added: a stale-scan case; it isn't cheap to make deterministic.
- `./scripts/test-ros.sh`: 774 tests, 0 failures.

## T3 findings on 2026-12-09 (`4e2d908`, `2d9b178`, `5db9e91`)

- **Relay package: `uamc_bringup`.** `sim_odom_relay` sits beside
  `sim_adapter`, the other node that turns simulator topics into the
  operational graph. `uamc_sim` has no ROS node, no `rclcpp` dependency and
  a README promise that no pose crosses into the motion path. Core
  `OdomRebaser` is ROS-free; the node is thin.
- **Output topic: `/odometry/filtered`.** It is the physical EKF's output
  topic (`localization.odometry_topic`), so A6 consumes the same topic and
  frames in the simulator and on the car. Nothing in the sim publishes it
  otherwise.
- **Relay behaviour.** Pose is x, y, yaw relative to the first sample
  (z, roll and pitch dropped, odom is planar like the EKF's 2D mode). The
  stamp is the sample's. Twist and covariances pass through; the simulator
  reports zero covariance, so no rotation is done. Non-finite poses are
  dropped. It subscribes to `/sim/odometry` only; a gtest asserts nothing
  subscribes to `/sim/truth`.
- **Tunables: the physical profile's `local_costmap` group.** The launch
  reads `config/physical_vehicle.yaml` with the physical loader (so the
  same validation) and records the group, its profile revision and the
  sim footprint in `session.json` (`local_costmap`, `local_costmap_source`,
  `costmap_footprint`). One set of tunables for the sim and the car, no
  second schema. A copy in the sim profile was rejected: its whole dict is
  passed to five nodes as parameters, which cannot hold a nested group, and
  a second copy could drift. The cost: the sim launch now loads the
  physical profile, so an invalid physical profile fails the practice
  launch too.
- **Height window.** The sim scan plane is 0.215 m above `base_link`, inside
  -0.1 to 2.0 m. The nominal smoke saw 9 lethal cells for the in-path
  post.
- **Graph.** Relay and costmap are in `practice.launch.py` after the adapter;
  the costmap only with `lidar:=true`. Neither topic is in `RECORD_TOPICS`.
  Recordings gain the `odom` edge on `/tf` (already optional).
- **Smoke.** `practice_smoke.py` nominal asserts `/local_costmap/costmap`
  (transient-local, reliable) arrives in `odom` with a lethal cell. No extra
  time.
- **Friction.** The costmap logs INFO "waiting for transform" at 2 Hz until
  the first `/sim/odometry` arrives (about 2.5 s). On SIGINT at the end of
  a run the `nav2_costmap_2d` node exits with SIGSEGV (-11) after cleanup
  (reproduced directly, no launch; upstream 1.3.14). The launch still exits 0
  and the gate passes. (The code
  review below places the crash after cleanup, upstream.)
  Diagnosed later the same day: the fault is in `~Costmap2DROS` (its
  `callback_group_` member) after `rclcpp::shutdown()`, upstream, unfixed on
  Jazzy and main. The physical launch now starts that node with core dumps
  disabled; see the bringup README, "Shutdown crash (upstream)".
- **Gates at `5db9e91`.** `./scripts/test-ros.sh`: 786 tests, 0 failures.
  `./scripts/test-sim.sh quick`: qual nominal (clearance 0.209 m) and basic
  nominal passed. `./scripts/test-replay.sh`: passed, so a recording with the
  new `odom` edge on `/tf` replays cleanly on domain 97.

## Code review on 2026-12-09 (`13bf647`)

An Opus reviewer ran the `code-review` skill against `v2..A5` at `13bf647`,
with Opus sub-agents for the Standards and Spec axes run one after the
other. The report is a supervisor note and isn't committed. **No P1
bugs.** It confirmed:

- every silent-default trap in the costmap parameters is handled, including
  the height window on both the source and the layer;
- the snapshot paths in both launches;
- the relay's pose composition, stamps and sim time, and that it never reads
  `/sim/truth`;
- perception, authority and mission never read the costmap or
  `/odometry/filtered`;
- `RECORD_TOPICS` and `session_monitor` are unchanged;
- test isolation on domains 87 and 88.

Findings and decisions (supervisor; the user was away and had delegated
these calls):

- **P2, accepted:**
  - the replay run wasn't recorded (it was run in T3; recorded above);
  - the stale `/tf` and `/sim/odometry` rows in the `uamc_sim` README;
  - design text overclaiming that the sim rehearses the car's encoder and
    IMU, and that `odom` is "valid" without a freshness gate;
  - this T3 entry lacked commits and gates (fixed above).
- **P3, accepted:**
  - the sim `odom` is effectively ground truth, because Gazebo's odometry
    has no noise. A6-sim gets a carried-forward item: sim tracking results
    are optimistic.
  - the car's costmap stays inactive for the session if `odom` hasn't
    arrived within the default 60 s `initial_transform_timeout`. It will be
    set explicitly and longer, documented, and T5 checks activation.
  - the shutdown SIGSEGV is upstream. The reviewer ran the installed node
    directly, with no launch, on domain 91 and got exit -11 on SIGINT in 3
    of 3 runs, after "Cleaning up" and "Destroying bond". That supersedes
    "in its deactivate step" above. It only costs a red log line at the
    end of a session.
  - a wrong launch comment about recorded topics.
- **P3, kept as is:**
  - `practice.launch.py` depending on the whole physical profile; the item
    is already carried forward;
  - the smoke test's lethal-cell assertion (it passed and adds no time).
- **S, accepted:**
  - `tf2_msgs` moves to a test dependency if only tests use it;
  - the bringup README test list;
  - a car-specific figure in a docstring;
  - the relay rejects a non-finite twist as it does a pose;
  - the plan stops citing the session scratchpad.
- **S, skipped:** deduplicating the process-cleanup helpers between the EKF
  and costmap tests.

## Review fixes on 2026-12-09 (`d7a1553` → `fc664a4`)

A Sonnet implementer fixed the accepted review findings in four commits.

- As of `d7a1553`, the builder sets `initial_transform_timeout` to 300 s,
  so a late ESP32 or EKF start doesn't leave the costmap inactive. A launch
  test pins the value. The README gives the T5 activation check:
  `ros2 lifecycle get /local_costmap/local_costmap`.
- As of `3155356`, the relay drops samples with a non-finite twist as well
  as a non-finite pose.
- As of `ac743e2`, `tf2_msgs` is a test dependency and the launch comment
  on recorded topics is correct.
- As of `fc664a4`:
  - the `uamc_sim` README rows and the design docs say sim `odom` is
    drift-free and effectively ground truth;
  - they say the car's `odom` has no freshness gate before A6-phys;
  - A6-sim carries an item that sim tracking results are optimistic.
- **Gates at `fc664a4`.** `./scripts/test-ros.sh`: 787 tests, 0 failures.
  `./scripts/test-sim.sh quick`: both cases passed.
  `./scripts/test-replay.sh`: passed.

## Shutdown crash on 2026-12-09 (`9903fa1`)

- On 2026-12-09 the user asked when the shutdown crash would be fixed.
  It had been parked under "Any later task" with no owner. The supervisor
  then found that the Pi container's core limit is unlimited and its core
  pattern is a plain `core` file, so every session end could drop a core
  file. A Sonnet investigator took it on.
- gdb placed the crash in `rclcpp::CallbackGroup::~CallbackGroup()`, from
  `~Costmap2DROS`, after `rclcpp::shutdown()`.
- Any node that has been configured crashes this way. No shutdown order
  avoids it, and an explicit lifecycle shutdown aborts instead. There is no
  upstream fix, and 1.3.14 is the newest jazzy package.
- As of `9903fa1`, the physical launch runs the costmap through a wrapper
  that sets `ulimit -c 0`. The crash still shows in the log.
- On the car, the costmap's core limit read 0, and no core file was found
  after the session.

## On-car results on 2026-12-09 (`e1e6352`)

See [A5 costmap on the car](2026-12-09-a5-costmap-on-car.md).

- **Confirmed on the car:**
  - marking and clearing ahead;
  - marking to the side, with the face within 9 mm;
  - the car's own body never marked;
  - unseen space unknown, and newly exposed cells unknown after a push;
  - on a clean 30 cm push, the window follows and a box stays within
    2.6 cm in `odom`.
- **The C1 reports a missed ray as `inf`.** So `inf_is_valid` is the right
  choice, and the research question above is closed.
- **`laser_link` x = 0.210 m stays.** The taped bumper and puck distances
  agree within 5 mm.
- **New finding: the scan plane dips forward**, because the chassis sits
  about 5° nose-down. A 14 cm bag is seen ahead from about 0.5 m out, but
  not beside the car. On 2026-12-09 the user raised that the competition's
  obstacles are likely low. The
  [organiser page](https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/otherelements.html)
  gives no heights: the obstacle cars are "similar to the one provided to
  each team", and the pedestrians are small dolls. Carried forward to
  A6-phys.
- **New finding: wheel slip hides in `odom`.** A snagged cable made the
  wheels slide, and `odom` read 18 cm for a 31 cm push, with no bridge
  fault reported. Carried forward to A6-phys.
