# A6-sim Nav2 Regulated Pure Pursuit decisions

2026-12-09 · `v2` at `33a89b8` · Task **A6-sim** of the
[pre-Increment 3 plan](../development/plans/2026-12-06-pre-increment-03-physical-navigation.md).
Implementation plan and tickets:
[A6-sim Nav2 Regulated Pure Pursuit plan](../development/plans/2026-12-09-a6-sim-rpp.md).
This page is the Chief of Staff record for A6-sim. Later findings are added as
new dated entries. Earlier entries are marked superseded, not rewritten.
Inputs come from [A5 decisions](2026-12-09-a5-rolling-local-costmap-decisions.md),
[A5 on the car](2026-12-09-a5-costmap-on-car.md) and
[A4 on the car](2026-12-09-a4-ekf-on-car.md). Code claims cite `v2@33a89b8`;
upstream claims cite Nav2 tag 1.3.14 (`ros-navigation/navigation2`).

## History

- **2026-12-09, session start.** A6-sim was started from the
  [handoff](../development/handoffs/2026-12-09-a6-sim-rpp.md). `A6-sim` was
  forked from `v2` at `33a89b8`, after A5 merged. The car isn't needed.
  `ros-jazzy-nav2-controller` and
  `ros-jazzy-nav2-regulated-pure-pursuit-controller` 1.3.14 were installed in
  WSL from apt on the same day.
- **2026-12-09, research.** A codebase researcher and a Nav2 researcher
  (Sonnet) ran one after the other. Their findings are below.
- **2026-12-09, user decisions.** The user asked that designs be judged on
  *modularity* (swappable components behind clear seams) and on how they set
  up later increments (Increment 3: GraphML routes, junction turns,
  roundabout, parking possibly in reverse; Grand Finale: overtaking moving
  obstacles), while keeping the code small. On that basis the user decided
  D1 to D6 below. The first version of D1 was revised the same day to a
  generic tracker seam; this page records only the revised decision.
- **2026-12-09, plan written.** The plan and this page were written by a
  planning subagent; no code has changed.

## Decisions on 2026-12-09

### D1. Tracker seam

**Question.** Where does RPP sit relative to mission, `uamc_tracking` and
`motion_authority`?

**Options considered.**

1. *`controller_server` with `FollowPath`.* The stock Nav2 route: an action
   goal per path, velocity out on `cmd_vel`, a node that translates to
   `/drive/request`.
2. *A separate RPP request node* that publishes `/drive/request` while
   mission is silenced.
3. *A tracker interface in `uamc_tracking`, with mission selecting an
   implementation from configuration.* Implementations: pure pursuit wrapping
   `lane_steering` unchanged, and a generic in-process host that loads any
   `nav2_core::Controller` plugin by name.

**Choice: option 3.**

- **Interface.**
  - In: a reference path (stamp, frame, identity and direction), a speed
    setpoint and the current odometry state.
  - Out: steering (via curvature) or a "cannot track, because ..." status.
- **Host.** It owns the Twist to Ackermann conversion
  `delta = atan(L * omega / v)` and the `+-max_steering` clamp in exactly one
  place, and its lost-odometry handling is written so A6-phys can gate it on
  the bridge diagnostics.
- **Mission.** It remains the **sole** `/drive/request` publisher.
  `motion_authority` is unchanged: the source stays `lane_tracker`, and the
  steering and assessment binding is unchanged.

**Reasoning.**

- Modularity: a new controller (MPPI, or one for reverse parking) is a
  configuration entry, not a change to mission. The deletion test passes:
  without the seam, the choice of controller reappears in two mission call
  sites and every later one.
- Two implementations from day one make it a real seam, not a hypothetical
  one.
- The architecture already allows it: "Mission and tracking may share one
  process or library" (`docs/design/system-architecture.md`, responsibilities
  table), and mission owns holds, completion and speed intent.
- The safety binding is preserved. `motion_authority` accepts only
  `source == "lane_tracker"` and requires the request's steering to equal the
  assessment's exactly (`uamc_authority/src/motion_authority_checks.cpp`
  `receive_request` and `matches_assessment`; the string is also hard-coded
  in `uamc_perception/src/stopping_assessment.cpp:110` and
  `uamc_bringup/test/test_mission_authority_contract.py:262`). Two publishers
  would race on stamp monotonicity (the authority drops equal or older
  command stamps).

**Rejected.**

- **`controller_server` with `FollowPath`.**
  - Its embedded costmap is the node `/local_costmap/local_costmap`
    (`nav2_controller/src/controller_server.cpp:71-73`), the same name as
    A5's standalone costmap (`uamc_bringup/uamc_bringup/local_costmap.py`).
  - It adds abort modes that would need configuring away: the progress
    checker aborts a goal after 10 s without 0.5 m of movement
    (`simple_progress_checker.cpp:55-70`), which an authority hold would
    trigger; the goal checker succeeds when the path end is within 0.25 m
    (`simple_goal_checker.cpp:55-93`); and the costmap age check aborts
    (`controller_server.cpp:524-532`).
  - It adds an action handshake per path, and publishes `cmd_vel` only with
    a subscriber (`:771-777`).
- **A separate RPP request node.** The authority's source check would have to
  change or a second source name be allowed; two publishers; and the Basic
  epoch logic in authority ties requests to mission phases
  (`request_in_basic_epoch`), which a separate node would have to learn.

### D2a. Costmap

**Question.** Does RPP use A5's standalone costmap, an embedded one, or none?

**Options.**

1. *Embed A5's costmap in the host.*
2. *Run a second, real costmap in the host* (obstacle layer on `/scan`).
3. *Leave A5's node exactly as is, and give the host an empty in-process
   costmap.*

**Choice: option 3.** A5's costmap node and its on-car evidence stand
untouched. The host owns a `Costmap2DROS` with `plugins: []` and a small
rolling window in `odom`, because the plugin API requires one. RPP's
collision detection and cost-regulated scaling are off. Obstacle stopping
stays with the independent `uamc_assessment` and `motion_authority`.

**Reasoning.**

- RPP cannot run without a `Costmap2DROS`. It dereferences the pointer
  unconditionally and `costAtPose()` throws a `ControllerException` when the
  robot pose is outside the costmap even with collision detection off
  (`nav2_regulated_pure_pursuit_controller/src/collision_checker.cpp:160-168`;
  `regulated_pure_pursuit_controller.cpp:250`). The separate-process A5 node
  can't be used: `nav2_costmap_2d_client` gives a `Costmap2D`, not a
  `Costmap2DROS`.
- Collision checking in RPP would duplicate the independent stopping check
  with a weaker input (the costmap, advisory, with the G2 stale-obstacle
  problem). The design keeps the costmap advisory (`interface-control.md`,
  IF-OBSTACLE).
- The window must be big enough: RPP drops path poses beyond half the larger
  window dimension (`path_handler.cpp:48-129`), and the lane path reaches
  1.0 m. 3 m gives a 1.5 m extent.

**Rejected.** Moving A5's costmap into the host: it would change a node with
on-car evidence, couple costmap and tracking lifetimes, and make the
costmap's absence on a deployment without it the tracker's problem.

### D3a. Path source

**Question.** What does the tracker follow?

**Options.** (1) the perception lane path converted into `odom`; (2) the
known sim course geometry as an oracle path; (3) `/sim/truth`; (4) the bypass
reference.

**Choice: option 1**, via an adapter that converts
`LaneObservation.path` (base frame, image-stamped, 0.35–1.0 m ahead,
identity orientations) into a stamped path in `odom` using TF at the image
stamp, with origin and tangent filling. Option 4 is taken up in D4b.
`/sim/truth` is never used for tracking; the course-manifest oracle path is
not built.

**Reasoning.**

- It is the only path that exists on the car, and the same input as the
  baseline, so the comparison is like for like.
- It is what `IF-LANE` asks for: "Reusing a rolling path after body motion
  requires a time-aware transform or equivalent motion compensation.
  Transforming or republishing the lane retains the original source stamp"
  (`interface-control.md`, IF-LANE).
- Truth is evaluator-only: "Keep evaluator truth out of perception, tracking
  and authorization" (`system-architecture.md`, line 158 at `33a89b8`).
- The adapter is needed regardless of Nav2 once a reference has an identity
  and a frame, and Increment 3's routes arrive as a `ReferencePath` too.

**Rejected.**

- An oracle path from `practice.json` or `basic_practice.json`: it is
  sim-only, bypasses perception noise and lane loss, and its realism
  against the car is nil. It would only be a labelled ablation.
- `/sim/truth`: forbidden by the design text above.

### D4b. Bypass through the seam, and the rename

**Question.** The Basic bypass calls `lane_steering` on its own re-anchored
points with a 0.35 m lookahead. What happens to it?

**Options.** (a) leave it on `lane_steering`; (b) send it through the seam
to the selected tracker; (c) replace its generator with the tracker's own
planning.

**Choice: (b).** The bypass keeps generating and proving its own reference
(it plans the swerve and proves footprint and lane containment, which no
tracker can do) and hands its tracking points through the same adapter to
whichever tracker is selected for the bypass state. That selection is
separate from lane following, with its own lookahead and plugin instance,
defaulting to the current pure pursuit at 0.35 m. `BasicBypassReference`,
`basic_bypass.*` and its tests are renamed `Bypass...`: the geometry is
lane-generic, while `basic_course` stays Basic-specific. Historical wiki
pages keep the old names. It is the last implementation ticket, so
lane-following results stand on their own.

**Reasoning.** One seam for every steering source keeps mission small, and
the rename removes a name that would mislead once Increment 3 reuses the
generator. The user noted the Basic course is all straight bits, so the
bypass is the only place the Basic course steers hard.

**Carried forward.** Grand Finale overtaking of moving obstacles would
extend this generator with a time-varying reference. Not done now.

**Rejected.** (a) leaves a second steering path outside the seam; (c) would
make the tracker responsible for a safety proof it cannot make.

### D5a. Speed

**Question.** Who chooses speed?

**Choice.** Mission policy keeps choosing speed and holds (stop markers,
crosswalk, bypass hold, return speed ramps). The tracker supplies steering
only. RPP's own speed regulation must not change mission behaviour, so the
host takes **curvature only**: RPP computes `angular = linear * curvature`
(`regulated_pure_pursuit_controller.cpp:271`), so `omega / v` recovers the
curvature whatever the regulation did to `v`. The host floors the setpoint
at a small value before handing it to RPP, so `v` is never zero while mission
holds at zero speed and still wants a steering angle.

**Reasoning.** Speed choices in mission are tied to stopping and Basic
phases (`qualification_policy.cpp:30-37`, `basic_policy.cpp`), and authority
caps the speed independently (`motion_authority_checks.cpp`). The
benchmark then compares steering only.

**Rejected.** Letting RPP's regulated speed (curvature slowdown, approach
scaling) drive the request: it would change mission timing and make the two
trackers incomparable.

### D6a. Sim odometry realism

**Question.** Sim `odom` is ground truth (G5). How much does that matter?

**Choice.** Add an **off-by-default** error-injection option to
`sim_odom_relay`: a speed-scale error, a yaw-rate scale and a yaw-rate bias,
using A4's measured figures (encoder about 13 % short in tight turns;
`gyro_scale` z 1.07). Benchmark both clean and car-like. Sim-only.

**Reasoning.** A comparison on perfect odometry would flatter RPP, which
depends on `odom` for its path frame, while pure pursuit on the body frame
doesn't. The error model is small (a few parameters in one node), and the
relay is already the single place where sim odometry is made.

**Rejected.** A sim EKF on A3-shaped sim topics (already rejected in A5);
labelling the results optimistic without measuring the difference.

**Limits.** The 13 % figure is from one hand-pushed tight-turn measurement;
the Basic course is straight and the Qualification arc has a 1.5 m radius, so
the speed error barely acts. The yaw error and bias do the work. The 0.935
yaw scale is the uncorrected gyro, a deliberately pessimistic case, since the
EKF already applies 1.07.

### Defaults and installs

- `lane_steering` stays the default tracker unless the benchmark justifies a
  switch; that switch, if any, is a later user decision.
- `ros-jazzy-nav2-controller` and
  `ros-jazzy-nav2-regulated-pure-pursuit-controller` 1.3.14 were installed in
  WSL on 2026-12-09. Dependencies are declared in `package.xml`, so `rosdep`
  covers CI and the Pi. The host does not need `nav2_controller` (it uses its
  own goal checker); `nav2_core` and the RPP plugin are what it loads.

## Planner choices not in the user's decisions

These were the planning subagent's calls and can be revisited.

- **The host is a new package, `uamc_tracking_nav2`.** `uamc_tracking` is a
  ROS-free header-only package with no dependencies
  (`uamc_tracking/CMakeLists.txt`, `package.xml` at `33a89b8`); putting
  Nav2 in it would make every consumer depend on Nav2.
- **Plugins are loaded with pluginlib**, for both implementations, so mission
  has no compile-time dependency on Nav2. A compile-time factory is the
  fallback if pluginlib is awkward; the implementer records the call.
- **The tracker declares the frame it wants** (body or `odom`). Pure pursuit
  wants the body frame so the baseline is byte-for-byte unchanged; the Nav2
  host wants `odom`.
- **Tunables in a new `uamc_bringup/config/trackers.yaml`**, validated in
  `effective_session.py` and recorded in `session.json`. The physical profile
  is untouched (G5).
- **The host's costmap is named `/tracker/tracker_costmap`**, avoiding A5's
  name.
- **`/odometry/filtered` is recorded as an optional topic** so the metrics
  script can score the car-like arm; no new message types.

## Research facts on 2026-12-09

### Codebase (`v2@33a89b8`)

- **`lane_steering`** is a header-only, ROS-free template
  (`uamc_tracking/include/uamc_tracking/lane_steering.hpp:21-48`),
  exported as an INTERFACE target. It picks the path point at forward
  `x = lookahead` (interpolating), and returns
  `clamp(atan2(2 * L * y, x^2 + y^2), +-max_steering)`. It returns nothing
  on an empty or non-finite reference or `x <= 0`.
- **Mission is the only caller.** `practice_mission.cpp:365` (lane
  following) and `basic_course.cpp:444,509` (bypass, `BYPASS_LOOKAHEAD_M`
  0.35, line 30), plus a usability gate at `basic_course.cpp:215`. Limits are
  `wheelbase` 0.232, `lookahead_m` 0.60 and `max_steering` 0.5
  (`practice_mission.cpp:60-64`), merged from the sim `profile.yaml` and
  `practice_limits.yaml` by `effective_session.parameters()`.
- **The lane path:** base frame, stamp = image acquisition time, x from 0.35
  to 1.0 m, y from a quadratic fit, identity orientations on every pose
  (`uamc_perception/src/lane_perception.cpp:31-32,64-65,201-233`).
- **Mission publishes the request** at ~33 Hz with `source = "lane_tracker"`
  (`practice_mission.cpp:466-481`) and the intent every tick. Authority
  accepts only that source, the run identity, frame `base_link`, finite
  values and a strictly increasing command stamp
  (`motion_authority_checks.cpp:174-198`), and requires the steering to equal
  the request-bound assessment's exactly (`:~352-356`). The assessment models
  one constant-curvature arc per request from steering only
  (`stopping_assessment.cpp:107-120`), so an RPP `(v, delta)` request is
  compatible.
- **The Twist to Ackermann inverse is not implemented anywhere.** Only the
  forward conversion exists, in `sim_adapter.cpp:77-82`
  (`omega = v * tan(delta) / L`). `interface-control.md` (Nav2 binding, about
  line 416) specifies `delta = atan(L * omega / v)`, a measured near-zero
  range, rejecting in-place or infeasible turns and proving which reference
  produced a velocity.
- **No tracker-select argument** exists in `practice.launch.py`; its launch
  arguments are headless, task, obstacle, crossing, bypass and intersection
  permissions, camera, lidar, `omit_record_topic` and `record_root`. A5's
  `sim_odom_relay` and costmap are in the graph; neither topic is in
  `RECORD_TOPICS` (`practice.launch.py:32-38`). `OPTIONAL_RECORD_TOPICS` is
  `/imu/data` and `/tf`.
- **`test-sim.sh` modes:** `quick` (qual nominal, basic nominal), `basic`
  (six cases), `qual` (four), `all` (`scripts/test-sim.sh:228-240`). Runtimes:
  about 26 s for Qualification nominal and 58 s for Basic nominal.
- **Metrics already there.** `score_practice` reports the lane-margin lower
  bound, obstacle and finish clearance and progress from `/sim/truth` via
  `course_position`; `score_basic` is a pass/fail checker with many margin
  checks. Neither reports completion time, cross-track error or steering
  smoothness.
- **Sim frames.** The relay rebases `/sim/odometry` to the first sample, and
  the course spawns at the origin, so `odom` and the world frame coincide in
  sim. The relay never reads `/sim/truth` (`sim_odom_relay_node.cpp`, with a
  gtest asserting it).
- **Sim steering limit and radius.** `max_steering` 0.50 rad, so the minimum
  rear-axle radius is `0.232 / tan(0.50) = 0.425 m`. The car's hand-measured
  full lock is 0.410 m right and 0.341 m left
  ([A4 on the car](2026-12-09-a4-ekf-on-car.md)). The physical profile has no
  wheelbase or steering limit (`physical_vehicle.yaml`,
  `profile_revision` `physical-2026-12-09-5`).
- **Test conventions.** Real-node tests use `PR_SET_PDEATHSIG`, force their
  own domain and register it in CMake
  (`test_costmap_synthetic.py:62-64`, domain 87; EKF 86). Domains: 78 live;
  81, 83–88 tests; 97 replay; 108 and up the sim gate. Free: 82, 89–96.

### Nav2 1.3.14 (upstream tag, and the installed packages)

- **Parameters.** Defaults are at
  `nav2_regulated_pure_pursuit_controller/src/parameter_handler.cpp:36-110`:
  `desired_linear_vel` 0.5, `lookahead_dist` 0.6, `use_rotate_to_heading`
  **true**, `use_collision_detection` **true**,
  `use_cost_regulated_linear_velocity_scaling` **true**,
  `regulated_linear_scaling_min_speed` 0.25, `approach_velocity_scaling_dist`
  0.6, `min_approach_linear_velocity` 0.05. `min_distance_to_obstacle`,
  `use_dynamic_window` and `max_linear_vel` exist only in rolling docs.
- **No Ackermann awareness.** RPP has no minimum radius, steering limit or
  wheelbase. The output is a Twist with `angular = linear * curvature`
  (`regulated_pure_pursuit_controller.cpp:271`), and
  `regulated_linear_scaling_min_radius` only slows the car
  (`regulation_functions.hpp:42-51`). Nav2 1.3.14 has no Twist to Ackermann
  adapter.
- **Rotate to heading** commands zero speed and a spin when enabled
  (`regulated_pure_pursuit_controller.cpp:305-340`); it must be off.
- **Speed floor and approach slowdown.** Linear speed is floored at
  `regulated_linear_scaling_min_speed` (`:472-474`), above the sim's
  0.24 m/s cap by default. The approach slowdown acts on any path shorter
  than `approach_velocity_scaling_dist`
  (`regulation_functions.hpp:93-134`); the lane path can be 0.35 m.
- **A costmap is mandatory.** `costmap_ros` is dereferenced without a null
  check (`:51`), and `costAtPose` throws if the robot is outside the costmap
  (`collision_checker.cpp:160-168`), called every cycle even with collision
  detection off (`:250`).
- **Hosting without `controller_server` is possible.** The plugin takes a
  `LifecycleNode`, a TF buffer and a `Costmap2DROS`
  (`nav2_core/include/nav2_core/controller.hpp:60-90`), is loaded with
  `pluginlib::ClassLoader<nav2_core::Controller>` as
  `controller_server.cpp:45,199-208` does, and needs a non-null
  `GoalChecker` (`regulated_pure_pursuit_controller.cpp:177`). RPP also reads
  `controller_frequency` from its parent node, silently keeping 20 Hz if
  undeclared (`:72`).
- **Path poses beyond the costmap extent** (half the larger window) are
  dropped, and a path in the base frame is treated as fixed to the moving
  base (`path_handler.cpp:48-139`): it ignores motion since capture.
- **`controller_server` facts** (rejected route): the embedded costmap name
  clashes with A5's; the progress, goal and costmap-age checks listed under
  D1; `follow_path` preemption; default `cmd_vel` is `Twist`
  (`enable_stamped_cmd_vel` false, `nav2_util/twist_publisher.hpp:62-66`).
- **Lifecycle.** `nav2_util::LifecycleNode`'s `autostart_node` configures and
  activates a node with no manager (`lifecycle_node.cpp:45-50,88-100`).
- **Install.** The two apt packages add 7 packages including
  `behaviortree-cpp` and `nav2_behavior_tree` (pulled by `nav2_core`). The
  simulation needs no sudo beyond the install.
- **Shutdown crash.** The host's `Costmap2DROS` runs the same
  `~Costmap2DROS` path as A5's standalone costmap, which segfaults at exit
  upstream (see the
  [A5 decisions](2026-12-09-a5-rolling-local-costmap-decisions.md#shutdown-crash-on-2026-12-09-9903fa1)).
  Whether the mission process crashes the same way is **untested**; T3
  measures it.

## Risks recorded at planning

- **Mission process shutdown.** Hosting a `Costmap2DROS` in the mission
  process may bring the upstream SIGSEGV into mission at exit. Mitigations:
  core dumps off for that process, or leaking the costmap deliberately at
  exit. Decided in T3 from a measurement.
- **Threading.** The host spins its own executor thread inside the mission
  process; the contract test must show a clean teardown.
- **The two lookaheads differ in kind** (forward-x point against a circle
  intersection), so some benchmark difference isn't the controller. The
  optional third arm (pure pursuit on the odom path) separates it.
- **Latency compensation.** The odom path compensates for the camera's
  latency; the baseline doesn't. The same third arm shows how much that is
  worth.

## Findings log

Entries are appended per ticket, dated, with commits and gate totals.

### 2026-12-09: T1, tracker seam and pure pursuit

On 2026-12-09, T1 added the seam to `uamc_tracking` (commit `6b793ee`) and
switched mission to it (commit `ac87ca5`), on top of `8593fc5`. No behaviour
changed.

- **Interface.** `uamc::Tracker` (`tracker.hpp`) has `initialize(TrackerConfig)`,
  `reference_frame()` and `track(ReferencePath, speed_setpoint_mps,
  TrackerState) -> TrackResult`. `TrackResult` holds either a `Steering`
  (`steering_rad`, `curvature`, `saturated`) or a `CannotTrack`
  (`TrackFailure` and a reason). `load_tracker(class_name, config)` loads by
  pluginlib class name (`uamc_tracking/PurePursuitTracker`) and throws a
  `std::runtime_error` naming the unknown class and the known ones.
  `PurePursuitTracker` wraps `lane_steering` unchanged; its curvature is
  `tan(steering) / wheelbase`. Mission parameters: `tracker` (lane following)
  and `bypass_tracker` (Basic bypass, read by `BasicCourse`, which keeps its
  0.35 m lookahead). The `observe_lane` gate calls the lane tracker.
- **Tests.** `tracker_test` (12 tests): a parameterised contract suite
  (straight, left, right, offset, reverse, stale, empty, clamp), exact
  equality with direct `lane_steering` calls at 0.60 m and 0.35 m on a table of
  lanes, the loader's unknown-class message, and invalid configuration.
- **Gates.** Clean `./scripts/test-ros.sh`: 801 tests, 0 failures. An
  incremental run with `--ctest-jobs 4` showed 718 tests with the known
  parallel `ekf_synthetic_test` failure; the clean gate runs it alone and
  passes. `./scripts/test-sim.sh quick` (clean): qual nominal PASS with
  clearance 0.209 m (A5's figure at `33a89b8`: 0.209 m), basic nominal PASS
  with progress 5.48 m. The qual clearance on the other runs was 0.210 and
  0.212 m, which is wall-clock jitter, not a change.
- **Flakes.** Two quick runs failed once each and passed on rerun: basic
  nominal in an incremental run ("Unproven healthy same-run hold during
  stop_intersection") and qual nominal in the clean run (`practice_smoke`
  "Owning launch did not shut down after SIGINT", with the A5 costmap node dying
  by SIGSEGV at exit, the carried-forward shutdown item). Neither touches the
  tracker path; the basic flake was not reproduced.
- **Deviations from the plan.**
  - Mission does not yet put a "cannot track" reason into
    `MissionStatusV2.reason`. The seam carries it, but surfacing it would
    change status text, so every non-steering result is handled as an invalid
    lane exactly as before. T2 should surface it.
  - Staleness is judged by the tracker from `state.stamp_ns - reference.stamp_ns`
    against `max_reference_age_s`; mission still applies its own freshness gate.
  - The clamp contract test uses a short path ending 0.25 m ahead and aside,
    because a lookahead on a long path can't reach the 0.50 rad clamp
    (`atan(L / x)` is below 0.5 for x = 0.6 m).
- **For T2 and T3.** `Tracker` is stateful and not thread-safe; mission calls
  the lane tracker from the lane callback (`observe_lane`) and the timer, so a
  stateful host needs either one callback group or its own lock. `observe_lane`
  builds a body-frame state with the lane stamp as `now`; with an odom tracker it
  needs a real state. `body_reference` and `body_state` in
  `uamc_mission/body_reference.hpp` are the body-frame passthrough T2's adapter
  replaces. `TrackerConfig` has no free-form parameter map; T3 adds one (or
  has the host read its own parameters).

### 2026-12-09: T2, lane reference adapter

On 2026-12-09, T2 added the adapter (commit `94b56c9`) and wired mission to
it (commit `92f7118`), on top of `d5d7b09`. With the default pure-pursuit
tracker, behaviour is unchanged, including with `/odometry/filtered` absent.

- **Adapter.** `ReferenceAdapter(frame, max_reference_age_s, lookup)` in
  `uamc_mission/reference_adapter.{hpp,cpp}` (ROS-free, in `practice_driving`).
  `adapt(points, stamp_ns, now_ns)` returns a path or a `CannotTrack`. The lookup
  is `std::function<optional<OdomFromBody>(stamp_ns)>`. Body frame is a
  passthrough (no age check; the tracker and mission judge age as before).
  Odom frame transforms at the image stamp, prepends the origin, fills
  tangents, refuses empty/non-finite paths (`NoReference`), stale paths
  (`StaleReference`, before the lookup) and lookup failure (`PoseUnavailable`).
  Every call gives a new path id.
- **Mission.** `track_lane(lane, lane_stamp, now)` adapts, builds the state
  and calls the tracker. The state in odom comes from the latest
  `/odometry/filtered` (pose, `twist.linear.x`, `angular.z`), `stamp_ns` is
  now, and `odometry_trusted` is the odometry stamp age within
  `sensor_timeout_s`; no odometry gives `PoseUnavailable`. A TF buffer and
  listener exist only for an odom-frame tracker. `BasicCourse` now takes a
  lane-tracking callback instead of the tracker; for a body-frame tracker it is
  still judged at the lane stamp, an odom tracker at the real clock.
- **Threading.** Mission runs a two-thread executor, but the lane
  subscription, the timer and the action server all use the node's default
  mutually exclusive group, so `Tracker` calls are serialized. No lock added.
  The control group holds only service clients, which never touch the tracker.
- **Reason surfacing.** Only for odom-frame trackers: `MissionStatusV2.reason`
  becomes `Cannot track: <reason>` in the Qualification path, restored to
  "Tracking camera lane" on recovery. Existing texts are unchanged.
- **Tests.** `reference_adapter_test` (7). No mission-level test of the odom
  path, because there is no odom tracker yet; T3's host test with mission
  (domain 90) should cover it, including the reason text.
- **Gates.** Clean `./scripts/test-ros.sh`: 809 tests, 0 failures.
  Incremental above mission: 707, 0 failures. Clean `./scripts/test-sim.sh
  quick`: qual nominal PASS clearance 0.210 m, basic nominal PASS progress
  5.48 m (unchanged).
- **Flakes.** Basic nominal failed once in the first quick run ("Unproven
  healthy same-run hold during stop_intersection", evidence
  `/tmp/uamc-sim.te7wnwiW/basic/nominal/score.json`; the run itself reported
  outcome 1, progress 5.48 m) and passed on rerun. It is the same flake as in T1.
- **Deviations.** The reason is not surfaced in the Basic course path
  (`decision.reason` is authoritative there). The sim run's quick gate was
  also restarted once after a killed session.
- **For T3.** The host sets `reference_frame() == Odom`; mission then creates
  the TF listener (needs `odom <- base_link` at image stamps, so the sim
  odometry relay and TF must be up) and uses `/odometry/filtered`.
  State speed is the measured `linear.x`. Basic bypass still uses the body
  `body_reference` (T7).

### 2026-12-09: basic:nominal hold-boundary flake

On 2026-12-09, the basic:nominal flake seen in T1 and T2 ("Unproven healthy
same-run hold during stop_intersection") was diagnosed as a scorer boundary
bug and fixed in `d9769d4`.

- **Frequency.** A6-sim failed 2 of 8 evidence runs; baseline `33a89b8` failed
  0 of 8. The difference is not statistically separable (Fisher exact
  p about 0.23), and the cause below is independent of the tracker, so the
  flake is not tracker-related.
- **Root cause.** `check_hold` in `score_basic` takes the hold window as
  [hold epoch, last stationary motion sample] and checked every record in it
  inclusively at both ends. Motion feedback arrives every 34 ms and intents
  every 30 ms, so the last standstill sample can carry the release stamp. The
  inclusive end then admitted the first post-release intent (hold=False,
  speed_cap 0.16) and the first permitted authority, post-hold status and
  nonzero command. Over 16 re-scored bags every failure had release stamp ==
  motion stamp (offset 0.000 s) and every pass had an offset of at least
  0.002 s. It affects both the stop_intersection and wait_bypass holds.
- **Fix.** Intent, authority, status and authorized-command records are now
  required strictly before the release stamp; no other clause changed. New
  tests in `test_score_basic.py`:
  `test_hold_ignores_post_release_records_stamped_at_the_release_tick` and
  `test_hold_still_rejects_a_non_hold_intent_inside_the_window`.
- **Gates.** `./scripts/test-ros.sh --incremental --packages-above
  uamc_bringup --ctest-jobs 4`: 653 tests, 0 failures.
  `./scripts/test-scorer-compat.sh` against a baseline captured from the
  pre-fix scorers (`33a89b8`): 13 of 13 archived cases matched. Re-scoring the
  failing bags (`/tmp/uamc-sim.te7wnwiW`, `/tmp/a6ev-2`, `/tmp/a6ev-4`) and the
  six passing ones: all 9 pass.

### 2026-12-09: T3, Nav2 controller host

On 2026-12-09, T3 added the shared contract suite (`3dda729`), the
`uamc_tracking_nav2` package (`6b2ddb2`), mission's `tracker_parameters_file`
and the mission+host test (`5133bde`), and the first `trackers.yaml` (`d614f27`),
on top of `6c713b7`. Default behaviour is unchanged: nothing selects the host yet.

- **Class.** `uamc_tracking_nav2/Nav2ControllerTracker` implements `Tracker`
  (`reference_frame() == Odom`). It loads any `nav2_core::Controller` by class
  name, owns a `rclcpp_lifecycle::LifecycleNode` `/tracker/<name>` and an empty
  in-process `Costmap2DROS` `/tracker/<name>_costmap`, spun on one executor
  thread. `steering_from_twist` is the only place with `atan(` for this; it
  clamps and sets `saturated`. A goal checker that never succeeds is passed to
  the plugin; speed is `max(setpoint, min_tracking_speed)` through
  `setSpeedLimit`, and only `omega / v` is read.
- **Parameter passing (for T4).** `TrackerConfig` gained one field,
  `parameters_file`: a ROS 2 parameters file. Mission reads it from the new
  parameter `tracker_parameters_file`. The file has a section per node
  (`/tracker/<name>` with `controller_class`, `controller_name`,
  `controller_frequency`, `min_tracking_speed`, `odometry_timeout_s`,
  `<controller_name>: {plugin parameters}`, and `/tracker/<name>_costmap`). The
  nodes get only that file (`use_global_arguments(false)`), so `use_sim_time`
  must be in it for both. `lookahead_dist` is overridden from
  `TrackerConfig::lookahead_m`, so the bypass instance differs by configuration.
  `uamc_bringup/config/trackers.yaml` holds the entry (`class`, `host`,
  `controller`, `costmap`) and `uamc_bringup.tracker_params.write_parameters_file`
  turns it into that file.
- **Tests.** The T1 contract suite moved to
  `uamc_tracking/testing/tracker_contract.hpp` and runs against both
  implementations. `nav2_host_test` (domain 89, 24 tests): arc `atan(L/R)` in
  a moved odom frame, clamp and `saturated`, zero/negative/NaN setpoint, no
  rotate in place, endless goal checker, distrusted and stale odometry, NaN
  input, RPP under a second instance name and controller name, unknown class,
  teardown, not-ready start. `nav2_host_process_test` (domain 89, 8 tests, child
  `tracker_probe`, `PR_SET_PDEATHSIG`): 100 cycles, effective parameters, exit
  status. `mission_nav2_host_test` (domain 90): odom path end to end, steering
  both ways, `Cannot track: odometry not trusted`, recovery. `trackers_config_test`
  (bringup, domain 92): pins `trackers.yaml` against the plan table and runs the
  host on the generated file, comparing effective parameters with the table plus
  the 1.3.14 defaults.
- **Shutdown measurement.** Measured with a real `practice_mission` process
  hosting the costmap (static `odom -> base_link`), SIGINT after 4 s: 10 of 10
  exit 0 (no SIGSEGV). `tracker_probe` with `--hold` and SIGINT: 8 of 8 exit 0.
  So the A5 `~Costmap2DROS` crash did not reproduce for the host, and no
  mitigation (core dumps off, leaking the costmap) was adopted. A different
  crash did appear first, and was my ordering bug, not upstream: destroying the
  plugin loader before the host node unloaded the RPP library while the node
  still held lifecycle publishers, segfaulting in `~LifecycleNodeInterfaceImpl`
  (6 of 6 mission SIGINTs, and in the mission test). The loader is now destroyed
  last. A SIGINT already deactivates and cleans the costmap (Nav2 pre-shutdown
  hook), so `stop()` checks the state before each transition. Mission's exit
  status stayed 0. `test_host_process.py` keeps watching it.
- **Found while testing.** RPP turns a NaN lookahead point into curvature 0
  (`calculateCurvature` gates on `> 0.001`), which would drive a non-finite
  reference straight; the host rejects non-finite poses and state first. A
  parameters file cannot hold `plugins: []` (declaring the override fails), so the
  host sets the costmap's `plugins` to none itself.
- **Gates.** Incremental `--packages-above uamc_tracking --ctest-jobs 4`:
  773 tests, 0 failures. Clean `./scripts/test-ros.sh`: 856 tests, 0 failures.
  Clean `./scripts/test-sim.sh quick` (default tracker, evidence
  `/tmp/uamc-sim.wPgiaFF1`): qual nominal PASS clearance 0.210 m, basic nominal PASS
  progress 5.48 m, unchanged. An earlier quick run was cut off by a session restart
  and was rerun from scratch.
- **Deviations.** The costmap and host names derive from `TrackerConfig::name`
  (`/tracker/lane_costmap` under mission) instead of the plan's fixed
  `/tracker/tracker_costmap`, so a second instance cannot collide; a host named
  `tracker` gets the plan's name. The costmap footprint is a literal copy of the
  sim profile's outline in `trackers.yaml`. The host's wait for the transform
  never blocks mission. `odometry_timeout_s` is checked against the
  `odom -> base_link` transform's age, since the state carries no odometry stamp.
  The mission test uses the default rclcpp context because the host's nodes do.
- **For T4.** Add a mission parameter set from the launch: `tracker:=
  uamc_tracking_nav2/Nav2ControllerTracker` and `tracker_parameters_file:=<file>`,
  the file written from the `trackers.yaml` entry with
  `write_parameters_file(entry, 'lane', path, use_sim_time=True)` (node names must
  match mission's `TrackerConfig::name`, `lane`), validate `trackers.yaml` strictly
  (its keys are `class`, `host`, `controller`, `costmap`; no `plugins`), and
  snapshot the entry. `uamc_bringup` already `exec_depend`s `uamc_tracking_nav2`.
  Mission then creates the TF listener and uses `/odometry/filtered`; the sim relay
  must be up for the host to become ready.

### 2026-12-10: T4, tracker selection plumbing

On 2026-12-10, T4 added the selection, validation and snapshot (`cd08d99`), `test-sim.sh
--tracker` with the smoke scripts' `--launch-arg` (`8a92538`) and a mission fix found by the first
`quick --tracker rpp` runs (`07d52d9`), on top of `68e0651`. With the default tracker nothing
changed: quick qual clearance 0.211 m, basic progress 5.48 m.

- **Selection.** `practice.launch.py` takes `tracker:=` (default `lane_steering`, no `choices`;
  the name is validated against `trackers.yaml`). `trackers.yaml` gained a `lane_steering` entry
  (class only). `effective_session.load(..., trackers=)` is now required and validates the whole
  file strictly: entry keys per class (`class` for pure pursuit; `class`, `host`, `controller`,
  `costmap` for the Nav2 host), host keys and types, scalar parameters, no costmap `plugins`,
  unknown class, unknown tracker name; `tracker_params.parse_trackers` rejects a repeated key.
  The bypass is `lane_steering` whatever the lane tracker is, until T7.
- **Snapshot.** `session.json` has `trackers: {lane, bypass}`, each `{selection, entry}`. Mission's
  `tracker`, `bypass_tracker` and (for the host) `tracker_parameters_file` come from that snapshot;
  `tracker_lane.yaml` (`write_parameters_file(entry, 'lane', ..., use_sim_time=True)`) is written
  into the evidence directory. The launch writes the session once, so "session file wins" holds by
  construction; no later launch argument can disagree.
- **Recording.** `/odometry/filtered` is in `RECORD_TOPICS` and `OPTIONAL_RECORD_TOPICS`;
  `session_monitor` requirements are unchanged; `replay.launch.py` plays it. `archive.py` needed no
  change (it validates only UAMC schemas; a test pins that a `nav_msgs` topic passes).
  `test-replay.sh` needed no change: its fresh recording now carries the topic.
- **test-sim.sh.** `--tracker lane_steering|rpp` builds `--launch-arg tracker=NAME` for both smoke
  scripts, which put any `NAME=VALUE` on the `practice.launch.py` command. T5 adds `--odom-error`
  as one more validated case in the option parser (`launch_options`).
- **Root cause of the first rpp failures.** The first `quick --tracker rpp` failed both cases
  (basic: instant fault "Required camera course or lane evidence lost" at sim 0.09 s; qual: ran
  39 s instead of 20 s and the lane margin was -3 mm). A diagnostic log of the exact tf2
  exception over one more rpp quick run gave: every failure (38 in qual, 675 in basic) was
  "Lookup would require extrapolation into the future" in mission's `odom_from_body` at the
  image stamp, the stamp leading the newest `odom -> base_link` transform by 2 to 18 ms (images
  are 10 Hz, odometry about 34 ms). Basic faults on any tick without steering and Qualification
  holds, which explains both symptoms. Not an odometry age, a missing transform or a plugin error.
  A second, startup-only cause: the host's costmap activates in the background (about 2.5 s
  wall), so the first ticks give "tracker costmap not ready", which faulted Basic at once.
- **Fix at the source (07d52d9).** `odom_from_body` now uses the newest transform when the stamp
  leads it by at most 50 ms (under 1 cm of pose error at 0.16 m/s); a larger gap is refused.
  The "hold the last steering for `sensor_timeout_s`" change was tried and dropped, as the
  failures were not transient noise but a fixable lookup. Basic holds at zero speed (as
  Qualification does) until the tracker has steered once in a run; afterwards a missing steering
  is evidence lost as before. Both only act for an odom-frame tracker (body-frame ones never set
  the gating reason), so the default is unchanged. Tests: `mission_nav2_host_test` gained a lead
  within and beyond the tolerance (domain 90) and a Basic mission with the host that holds, does
  not fault before the first steering, and faults afterwards.
- **Gates.** Clean `./scripts/test-ros.sh`: 891 tests, 0 failures (an incremental run of the
  bringup tests first saw `mission_authority_contract_test` fail under `--ctest-jobs 4`; it passed
  twice alone and in the clean run, the known parallel-load sensitivity). Clean `test-sim.sh quick`:
  qual nominal PASS clearance 0.211 m, basic nominal PASS progress 5.48 m. `quick --tracker rpp`:
  qual nominal PASS clearance 0.212 m, lane margin +3.4 mm (default +2.9 mm), 20.2 s (default
  20.3 s); basic nominal PASS progress 5.48 m. `basic --tracker rpp` (incremental build, before
  the final fix, with a hold-last-steering variant since removed) passed all six cases; rerun it
  on the final code in T6. `test-replay.sh` PASS.
- **Deviations.** `quick --tracker rpp` needed the mission fix above, which is T2/T3 territory.
  The plan's launch `choices` for `tracker:=` are not declared (the file is the source of truth).
  Mission now logs each change of the cannot-track reason.
- **For T5 and T6.** `launch_options` in `test-sim.sh` and `--launch-arg` in the smokes take
  `odom_error=...` with no script change beyond one case. The lane margin of the baseline is only
  +2.9 mm, so any tracker comparison on `min_lane_margin_lower_bound_m` is at the millimetre
  level; compare tracks by cross-track error, not by that pass flag. The cannot-track reason lines
  in `launch.log` give a per-run count of lookup failures. The 50 ms lead tolerance and the
  startup hold are the only mission behaviours that differ for an odom-frame tracker; T6's
  car-like odometry runs should check the lead stays under the tolerance with a delayed relay.

### 2026-12-10: T5, sim odometry error injection

On 2026-12-10, T5 added the relay's error parameters and the `odom_error:=none|car_like` launch
preset (`0e48bbb`), `test-sim.sh --odom-error` (`4f6a89e`) and the README and testing-guide
updates (`665a74f`).

- **Relay.** `sim_odom_relay` declares `speed_scale`, `curvature_speed_shortfall` (0.13 in the
  preset), `shortfall_curvature_gain` (0.410, the plan's constant made a parameter),
  `yaw_rate_scale` and `yaw_rate_bias_rps`, all defaulting to no error. The core is
  `OdomErrorParameters` and `OdomDeadReckoner` in `odom_error.{hpp,cpp}`, ROS-free. With any
  option on, the relay dead-reckons from the perturbed twist over the header-stamp interval
  (midpoint heading), takes curvature as measured yaw rate over measured speed, publishes the
  perturbed twist, and publishes TF and `/odometry/filtered` from the same sample. With none on it
  takes the old rebase path, so the existing relay tests are unchanged. Invalid values stop the
  node at start. It still never subscribes to `/sim/truth` (tested with the error on too).
- **Launch.** `ODOM_ERROR_PRESETS` in `effective_session.py` holds `none` (empty) and `car_like`.
  `load` rejects an unknown name; `session.json` gains `odom_error: {selection, parameters}`
  (present for `none` too, with empty parameters, so every new session records it); the relay gets
  the snapshot's parameters. The launch writes the session once, so precedence is as for the other
  selections. The new key is the only change to the default session file; no recorded topic
  changed.
- **Tests.** Speed scale 0.87 gives 87 % of the distance over 10 s; the curvature shortfall is
  zero straight, half at half saturation and 0.87 beyond saturation in either direction; the yaw
  scale and the 0.002 rad/s bias integrate to the expected heading (0.02 rad in 10 s, lateral
  drift v*b*t^2/2); a perturbed arc follows the analytic circle; a repeated or backwards stamp
  does not advance the pose; the node publishes odom and TF consistently.
- **Gates.** Clean `./scripts/test-ros.sh`: 911 tests, 0 failures. `./scripts/test-sim.sh quick`
  (default): qual clearance 0.211 m, basic progress 5.48 m, unchanged. `quick --odom-error
  car_like`: qual PASS clearance 0.211 m, basic PASS progress 5.48 m. `quick --tracker rpp
  --odom-error car_like`: qual PASS clearance 0.212 m, basic PASS progress 5.48 m.
  `./scripts/test-replay.sh` passes.
- **Finding.** The car-like preset does not move either benchmark case. That is what the plan's
  limitation predicted: the course is gentle and short, so 0.002 rad/s over about 30 s is about
  0.06 rad at most and the scorers, which use truth, show no change at this resolution. The
  scorers do not yet measure odom against truth; I did not extract the drift from the bags.
- **Deviations.** Added `shortfall_curvature_gain` as a parameter beyond the four the plan
  names (the plan asked for the coefficient to be a parameter). The default session file now
  has an `odom_error` key.
- **For T6.** Odom-versus-truth drift needs `/odometry/filtered` against `/sim/truth` in the
  recorded bag (both are recorded since T4). Expect the effect in lateral error and heading, not
  in pass/fail; a larger yaw bias or a longer course would be needed to stress the trackers.

### 2026-12-10: T6, benchmark metrics and evidence runs

On 2026-12-10, T6 added `tracker_benchmark` and its tests (`5b4de88`), `scripts/benchmark-trackers.sh`
(`3b5d38e`), the README and testing-guide text (`e7e3455`), and a mission fix for one failure the matrix
found (`a4a5b49`), on top of `f254c2a`. The full matrix ran; every case passes with both trackers on the final code.

- **Metrics script.** `tracker_benchmark run DIR` and `compare FILE...`. It reuses `score_practice`'s bag
  reader, `course_position` and lane-margin code: `lane_margin_at` and `timing_margin` were extracted from
  `score()` with no behaviour change (the new test pins the minimum lane margin equal to `score()`'s
  `min_lane_margin_lower_bound_m`; `test-scorer-compat.sh` matched 13 of 13 archived cases). Per run it reports
  tracker and `odom_error` from `session.json`, completion time and outcome, cross-track RMS and max, the
  minimum lane margin, steering-rate and steering-jerk RMS from `/drive/request`, saturated ticks,
  "Cannot track" ticks, and the final and maximum odom error against truth. `/sim/truth` is used for scoring only.
  `/sim/truth` is in `RECORD_TOPICS` and is what the scorers already read, so it is recorded (T5 had not checked).
- **Choices.** The `odom` frame is placed at the first `/sim/odometry` pose, which is exactly the relay's rebase
  origin (it records in the same world frame as truth). The Basic bypass (status phase `bypass`, about 26 s of 51 s)
  is left out of every lane-following metric because the bypass uses `lane_steering` whichever tracker is chosen
  until T7; Qualification has no such window. Lane margin uses the scorer's window (truth from t = 0), cross-track
  the window from the first identified status to the result. Cannot-track ticks count distinct
  `/mission/status` stamps; the Basic course does not surface the reason, but the startup hold for an odom tracker does
  (the 2 to 3 ticks of "tracker costmap not ready" at the start of an rpp run), so a count of 2 to 3 per run is
  startup, not tracking trouble.
- **Tests.** `tracker_benchmark_test` (16): a hand-worked cross-track (straight and arc), completion time,
  steering rate and jerk, saturated and cannot-track counts, bypass exclusion, a known 0.1 m odom error placed at
  the rebase origin, selection from the snapshot, the table's mean and sample spread. Evidence is kept under the
  session scratchpad (the wiki has no assets convention): per-run `benchmark.json` beside each `score.json`,
  `a6-benchmark/comparison.md` and the pre-fix runs in `a6-benchmark-prefix/`; bags are not committed.
- **Run.** `benchmark-trackers.sh --incremental --domain 91`: per clean arm `all` once plus `quick` twice, per
  car-like arm `quick` three times, one sim at a time. Nominal is n = 3 in each of the eight cells.

Nominal runs (mean ± sample sd over 3; lengths in mm, time in s, Odom end = final odom position error against truth):

| Suite | Tracker | Odom | Time | XTE RMS | XTE max | Min lane margin | Steer rate RMS (rad/s) | Jerk RMS (rad/s²) | Odom end |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| qual | lane_steering | clean | 20.1 ± 0.0 | 7.6 ± 0.1 | 16.5 ± 0.1 | 2.9 ± 0.0 | 0.031 ± 0.002 | 1.24 ± 0.08 | 0.0 |
| qual | lane_steering | car_like | 20.1 ± 0.0 | 7.6 ± 0.1 | 16.4 ± 0.1 | 2.9 ± 0.1 | 0.031 ± 0.001 | 1.26 ± 0.06 | 31.9 ± 0.1 |
| qual | rpp | clean | 20.1 ± 0.0 | 7.6 ± 0.1 | 16.1 ± 0.0 | 3.5 ± 0.0 | 0.025 ± 0.000 | 0.55 ± 0.01 | 0.0 |
| qual | rpp | car_like | 20.1 ± 0.0 | 7.6 ± 0.0 | 16.0 ± 0.0 | 3.5 ± 0.0 | 0.025 ± 0.000 | 0.54 ± 0.01 | 31.9 ± 0.1 |
| basic | lane_steering | clean | 50.8 ± 0.0 | 1.4 ± 0.0 | 4.8 ± 0.0 | 30.9 ± 0.1 | 0.153 ± 0.000 | 5.12 ± 0.01 | 0.0 |
| basic | lane_steering | car_like | 50.8 ± 0.0 | 1.4 ± 0.0 | 4.8 ± 0.0 | 30.9 ± 0.2 | 0.153 ± 0.000 | 5.12 ± 0.00 | 255.5 ± 0.7 |
| basic | rpp | clean | 50.8 ± 0.1 | 1.4 ± 0.0 | 4.8 ± 0.1 | 30.8 ± 0.1 | 0.153 ± 0.000 | 5.11 ± 0.00 | 0.0 |
| basic | rpp | car_like | 51.6 ± 1.2 | 1.4 ± 0.0 | 4.8 ± 0.1 | 30.8 ± 0.4 | 0.153 ± 0.001 | 5.09 ± 0.03 | 258.3 ± 4.6 |

No run saturated the steering. Every one of the 24 nominal runs completed and passed its scorer.

Cases, clean odometry, final code (one run each; the other cases are not repeated): `qual` nominal,
operator_stop, adjacent, input_loss and `basic` nominal, uncertain, withheld, prohibited, blocked, stale all
PASS with `lane_steering` (10/10) and with `rpp` (10/10, `all` mode on `a4a5b49`). The car-like nominal runs
passed 3/3 in every cell. Case metrics for the non-nominal runs are in `comparison.md`; for example Qualification
adjacent: XTE max 16.5 vs 15.9 mm, jerk 1.15 vs 0.48 rad/s² (lane_steering vs rpp).

**Failure found, diagnosed, fixed.** The first rpp matrix (pre-fix `e7e3455`) had one failure in 7 Basic runs
that steer: `basic:nominal` faulted at sim 38.65 s with "Required camera course or lane evidence lost" (run
`rpp-none/quick-1`, kept as evidence with the pre-fix JSONs in `a6-benchmark-prefix/`). Its rerun passed. The log
shows the reason change to "Cannot track: odom to base_link transform unavailable at image stamp" 50 ms before
the shutdown, during the bypass, and the recorder reported 52 messages lost on the transport layer, so the machine
was briefly loaded. The recorded `/odometry/filtered` has no gap over 34 ms, so the
transform reaching mission lagged more than the 50 ms lead tolerance for one lane. I did not reproduce it or log
the tf2 exception, so "late delivery of one transform under load" is the best explanation, not a proven cause.
Whatever the cause, one tick without a steering faulted Basic at once, whereas a body-frame tracker survives a missing
lane for `sensor_timeout_s`. Fix (`a4a5b49`): `SteeringHold` keeps the last odom-tracker steering for the sensor
timeout; Basic uses it when the tracker has already steered and then fails (**superseded on 2026-12-10: the hold now
applies only when this tick's tracker call failed on a current, valid lane; see "2026-12-10: A6-sim code review"**). A persistent failure outlasts the hold
and faults as before; body-frame trackers never set the reason, so the default is unchanged. Test: `steering_hold_test`
(4); the mission-level behaviour could not be pinned (the host-test course has no features, so Basic faults for that
reason either way). After the fix the whole rpp arm was rerun: `all` 10/10, quick x2 and car-like quick x3 all
passed. The `lane_steering` arms were run before the fix; the fix does not touch them.

**Interpretation.** With the plan's caveats (the sim has no wheel slip, no tilted scan plane, tall obstacles;
Basic is a straight course; the sim odometry is optimistic even car-like):

- Tracking error is the same for both trackers. Qualification cross-track RMS is 7.6 mm for both and the maximum
  16.5 vs 16.1 mm; Basic lane following is 1.4 mm RMS for both. RPP is not worse in any case and the 10 clean cases
  pass, so the seam and the Nav2 host reproduce lane following.
- RPP steers more smoothly on the arc: steering-rate RMS 0.025 vs 0.031 rad/s and steering-jerk RMS 0.55 vs 1.24
  rad/s² (a factor 2.3), and the lane-margin lower bound is 3.5 vs 2.9 mm. That is a real difference of a
  millimetre-scale margin and a smoother command, not a pass/fail one. Basic jerk is the same (5.1 rad/s²) probably
  because on the straight course the command follows perception noise rather than the controller (not tested).
- Car-like odometry did not move the result. Qualification and Basic cross-track are unchanged, probably because
  the path is built from the lane at the image stamp with the pose at that stamp and re-derived every tick, so a slowly drifting
  `odom` frame does not enter the lane error. The drift itself is as the preset implies: 32 mm over the 4 m
  Qualification run (0.8 %) and 255 mm over the 5.5 m Basic run (4.6 %, mostly the speed scale and yaw bias on a long
  straight). This agrees with T5's finding that the preset does not stress these courses. "A pass in the car-like
  arm is more informative" holds only in that the pipeline runs on an odometry that disagrees with truth; the courses
  are too gentle and short for the drift to bite, and tight turns, where the A4 encoder read 13 % short, are not
  exercised: the Qualification arc is 1.5 m radius and Basic is straight.
- The optional third arm (pure pursuit on the odom path) was not needed: the two trackers do not disagree on
  tracking, and the smoothness difference follows from the controllers (RPP's regulated curvature on a smoothed
  path against `lane_steering`'s fixed lookahead), not from the path frame, which the car-like arm shows is not
  limiting here.
- `lane_steering` stays the default. The benchmark gives no reason to prefer RPP on tracking and a modest reason on
  smoothness; the switch is the user's decision, and none of this is physical evidence.
- **Deviations.** The Basic bypass is excluded from the lane metrics (see above); lane margin and cross-track use
  different windows; the clean arms' n = 3 comes from `all` plus two `quick` runs rather than three extra runs;
  one extra mission fix outside the T6 list; the rpp arms were run twice (pre-fix and final), both kept.
- **Gates.** Clean `./scripts/test-ros.sh` on `837f69b`: 933 tests, 0 failures. `./scripts/test-scorer-compat.sh`-equivalent
  (`scorer_regression compare` against the `2a07cd1` baseline, run before the mission fix): 13 of 13 matched.

### 2026-12-10: T7, bypass through the seam, and the rename

On 2026-12-10, T7 renamed `BasicBypassReference` and `BasicBypassGeometry` to `BypassReference` and
`BypassGeometry`, with `basic_bypass.{hpp,cpp}` and its test as `bypass.{hpp,cpp}` and `test_bypass.cpp` (`6e54acc`, `git mv`,
no behaviour change; the `basic_bypass_*` parameter names and `test_basic_mission_bypass.cpp` keep their names because
they are Basic course settings, and `basic_course.*` stays Basic-specific). The bypass is now a selection of its own
(`117cefa` bringup and `test-sim.sh --bypass-tracker`, `9b66e47` mission, `63f1208` benchmark metrics, `0da0c4c` docs), on top of
`237f01f`.

- **What the seam already did.** T1 and T2 had already put the bypass's tracking points through `Tracker` as a body-frame
  reference. T7 changes who picks the tracker and which frame it may use. The bypass still builds its candidate, proves the
  footprint against the scan and checks lane containment and drift in `BasicCourse` before any tracker is asked; only the
  steering call changed.
- **Mission.** `PracticeMission` loads the bypass tracker (Basic only; Qualification loads none) from `bypass_tracker`
  and `bypass_tracker_parameters_file`, as a `TrackerConfig` named `bypass` with the 0.35 m lookahead (the constant moved
  from `basic_course.cpp`). Its host nodes are `/tracker/bypass` and `/tracker/bypass_costmap`, apart from `/tracker/lane*`. The
  lane and the bypass share one function, `track_reference(tracker, adapter, points, stamp, now)`, so the adapter, the odometry
  state, the odom-frame lookup and its 50 ms lead tolerance are the same code, and one TF buffer serves both. The bypass's
  points are stamped now (they are re-anchored to the current vehicle frame), so the transform is the newest one within the tolerance.
  `BasicCourse` takes a `BypassTracking` callback in place of owning a tracker.
- **Odom-tracker handling.** `BasicCourse` keeps its own `SteeringHold` (the T6 class, reused): while driving the bypass, one
  tick without a steering from an odom-frame bypass tracker keeps the last steering for the sensor timeout; a persistent
  failure is evidence lost as before (the policy faults on a missing bypass steering). The departure assessment at standstill
  never uses the hold (a missing steering there only waits). A body-frame bypass tracker never sets the hold, so the default is
  unchanged. No startup hold is needed for the bypass: its host starts with mission and is ready long before the departure,
  which comes after 20 s of driving, and a not-ready host in WaitBypass only waits. The cause of a failure is logged once per
  change ("Bypass cannot track: ...").
- **Bringup.** `bypass_tracker:=lane_steering|rpp` (default `lane_steering`), validated against `trackers.yaml` with the same strictness as
  `tracker:` (an unknown name stops the launch with nothing created), recorded in `session.json` as `trackers.bypass`, and for
  `rpp` the launch writes `tracker_bypass.yaml` (instance `bypass`) beside `tracker_lane.yaml`. Mission is told from the
  snapshot, so a launch argument cannot disagree with `session.json`. `tracker:=rpp` alone leaves the bypass on pure pursuit.
  `test-sim.sh --bypass-tracker` and `benchmark-trackers.sh --bypass-tracker` (the arm directory gets `-bypass-NAME`).
- **Benchmark.** `tracker_benchmark run` now reports, over the requests and statuses inside the bypass window,
  `bypass_entered`, `bypass_completed`, steering-rate and steering-jerk RMS, saturated and cannot-track ticks and the request
  count; `compare` groups by bypass tracker and shows four bypass columns. Cross-track against the bypass reference is not measured.
- **Tests (first).** `bypass_test` (7, renamed, unchanged); `bypass_tracking_test` (5, new, domain 93): the bypass points through the
  adapter to pure pursuit equal `lane_steering` on the same points exactly (`EXPECT_EQ`, eight progress values, two drifts); the
  steering signs through the departure and return S-bends; RPP (the host, 0.35 m, odom frame, a vehicle pose away from the origin)
  is within 0.02 rad of pure pursuit at every progress value (the largest difference seen is 0.0006 rad, at 0.13, -0.14, 0.08 rad
  steering); the bypass and lane instances are different trackers with different targets; two hosts run as `/tracker/lane*` and
  `/tracker/bypass*`. `mission_nav2_host_test` gained a Basic mission with both hosts selected (4 tests). Python: bypass selection, its
  snapshot and its parameters file, unknown names, the declared argument, the benchmark's bypass metrics (21 benchmark tests, 9 more
  cases in the session tests). The odom-bypass hold is not pinned by a mission-level test (the test course has no features, so Basic
  faults on those first, as T6 found for the lane); the live runs cover the path.
- **Gates.** Clean `./scripts/test-ros.sh` on `0da0c4c`: 954 tests, 0 failures. Clean `./scripts/test-sim.sh basic` (default): 6 of 6 PASS, nominal
  progress 5.48 m; the nominal score matches the T6 baseline (`lane_steering-none/all-1`) except for wall-clock jitter of a few hundredths of a second
  in event times and about 1 mm in the margins (static obstacle 0.0772 vs 0.0775 m, full return and original lane 0.00031 vs 0.00023 m). `quick`: qual nominal
  clearance 0.210 m, basic nominal 5.48 m, both PASS. Clean `basic --tracker rpp --bypass-tracker rpp`: 6 of 6 PASS (5.48, 5.48, 0.62, 2.78, 2.78, 1.77 m, the
  same as the default), first time, no rerun and no failure to diagnose; an earlier incremental run of the same arm also passed 6 of 6.
  `./scripts/test-replay.sh` (no recorded topic changed, only the `trackers.bypass` selection in `session.json`): passed.
- **Bypass results per tracker** (`basic:nominal`, n = 3 each, `quick` mode, incremental install, clean odometry; mean ± sample sd; the evidence is in
  `~/uamc-evidence/2026-12-10-a6-sim-benchmark/t7/benchmark/`, JSON per run and `comparison.md`, no bags committed):

| Lane / bypass | Outcome | Bypass completed | Bypass window (s) | Steer rate RMS (rad/s) | Steer jerk RMS (rad/s²) | Saturated | Cannot-track |
| --- | --- | --- | --- | --- | --- | --- | --- |
| lane_steering / lane_steering | 3/3 completed, scorer 3/3 | 3/3 | 25.889 ± 0.001 | 0.093 ± 0.002 | 4.37 ± 0.14 | 0 | 0 |
| rpp / rpp | 3/3 completed, scorer 3/3 | 3/3 | 25.900 ± 0.017 | 0.095 ± 0.003 | 4.44 ± 0.13 | 0 | 0 |

  The RPP bypass steers like pure pursuit on the same geometry (rate 2 % and jerk 2 % higher, inside one sd), which agrees with the unit-level result: at
  the same lookahead the host's curvature is pure pursuit's to within 0.001 rad. The run's lane metrics are unchanged (cross-track RMS 1.4 mm in both,
  the rpp arm's 2 cannot-track ticks per run are the startup hold of the lane host). Basic nominal completion time is 50.80 ± 0.01 s against
  50.96 ± 0.04 s. The result says the seam holds the bypass; it does not say RPP is better for it, and it does not test other geometry, a physical
  vehicle or tight bends (the bypass bend is gentle: the largest steering is 0.14 rad).
- **Deviations.** `session.json`-precedence needed no new code: mission reads the snapshot the launch just wrote, as for the lane. The odom lookup
  stamp for the bypass is "now", not an image stamp. The Basic bypass hold and logging use `BasicCourse`'s own `SteeringHold` instead of the mission's, because
  the bypass runs inside the course's `step`. The benchmark ran on the incremental install (the clean build gates ran separately on the same
  commit). Default arm `lane_steering-none` and `rpp-none-bypass-rpp` were run as separate invocations of `benchmark-trackers.sh`.
- **For T8 (documentation).** The mission README's "Basic bypass tracking" and the bringup README's "Trackers" and "Tracker benchmark" sections are already
  updated; T8 should check the `uamc_tracking` README (names `bypass_tracker`?), `uamc_tracking_nav2` README (add the instance name `bypass` beside `lane`),
  the `uamc_sim` README, the design docs, the wiki index and an evidence page. Launch arguments and `test-sim.sh` flags are in `docs/guides/testing.md`.
  Historical wiki pages and handoffs still use the old `BasicBypassReference` name on purpose.

### 2026-12-10: T7b, heat-specific naming

On 2026-12-10, T7b renamed the general capabilities that carried a heat's name, on top of `a1ea72c`, with no behaviour change
(commits `d9ba829` `QualificationLimits` is `DriveLimits` in `task_policy.hpp`; `3c9e4d1` `observe_basic_course` is
`observe_course_marks`, with replay accepting both keys and a test for an old-key `session.json`; `47979eb` "Course marking view"
status strings; `094ac3a` "Assessment requires" reasons and `TEST_FOOTPRINT`/`TEST_HORIZON`; `8332844` two comments; `328d96a`
plan ticket and carried-forward item). No scorer, script or test matched the changed strings.

- **Kept, and why.** `profile_revision` (recorded in session and scorer output; change with a real revision).
  `BasicState`/`BasicPhase`/`/mission/basic_state`, task values `basic_heat`/`obstacle_stop`, scene manifests and `basic_*`
  parameters and launch arguments (archived bag types, session snapshots, scorers, the regression matrix). `practice_*` nodes and
  actions ("practice" is the operating mode). Scorers, test case names, `BasicCourse`/`BasicPolicy` (the Basic heat's own logic).
  The mission-state coupling is carried forward as a generic task-state interface item.
- **Gates.** Clean `./scripts/test-ros.sh`: 955 tests, 0 failures (one incremental run showed 2 failures that passed on rerun,
  the known parallel flakes). `./scripts/test-sim.sh quick`: 2 of 2 passed. `./scripts/test-replay.sh`: passed.
  `./scripts/test-scorer-compat.sh` against the retained relocated archive and the `2a07cd1` baseline: 13 of 13 matched.

### 2026-12-10: T8, documentation

On 2026-12-10, T8 updated the package READMEs, the testing guide, the indexes and three design documents
(commits `fb1fd68` and `6341415`, on top of `498b744`). Docs only; no code changed.

- **READMEs.** `uamc_tracking` (the two instances `lane` and `bypass`, both parameters files),
  `uamc_tracking_nav2` (the stale "not wired into the launch yet" line replaced, instance and costmap names,
  the two generated parameters files, bypass tests, shutdown figure corrected to 8 of 8 for `tracker_probe --hold`),
  `uamc_mission` (new "Tracking through the seam": adapter, odom state, 50 ms lead tolerance, startup hold,
  `SteeringHold`, `DriveLimits`), `uamc_bringup` (the `--bypass-tracker` benchmark arm), `uamc_sim` (the
  odometry error option) and the workspace README (the Nav2 host named). `docs/guides/testing.md` gained
  `--bypass-tracker` in the benchmark line; `docs/README.md` links the tracker selection.
- **Design documents.** `system-architecture.md` (Responsibilities row, Local tracker row, Nav2 trial paragraph),
  `interface-control.md` (the Nav2 binding: in-process host, not `controller_server`; one conversion function; path
  identity and forward-only direction) and `verification-validation.md` (tracker reuse trial). Each is a dated
  statement of simulation results; none claims physical evidence, and each says compute load, latency, wheel slip
  and a tilted scan plane were not tested.
- **Checked against code and scripts.** The run commands match `practice.launch.py` (`tracker`, `bypass_tracker`,
  `odom_error`), `test-sim.sh` and `benchmark-trackers.sh` usage text.
- **Mismatches left alone.** `practice.launch.py` declares no `choices` for `tracker:=`/`bypass_tracker:=` (documented as
  validated against `trackers.yaml`, as built). No doc/code mismatch needed a code change.

### 2026-12-10: A6-sim code review and fixes

On 2026-12-10, the branch (`v2..A6-sim`, 46 commits, review base `dfdec57`) was reviewed by Opus in two passes, Standards then
Spec (findings S1 to S8 and P1 to P3; nothing was built or run by the reviewers). The supervisor accepted all but S4. Fixes are on
top of `dfdec57`.

- **S1/P1 (important), accepted.** The lane `SteeringHold` sat outside the current-and-valid lane block, so after one tracker
  failure it also filled the steering when the lane went stale or invalid, and the course kept cruising for up to a sensor timeout
  on an old lane. **This supersedes the T6 description of the hold above.** New rule (`c225f7d`): the hold applies only when this
  tick's odom-frame tracker call failed on a lane that is current and valid; a stale or invalid lane behaves as on v2 (lane
  evidence lost at once). The Basic bypass hold (`BasicCourse::bypass_steering`) already follows it (it runs only while the lane
  steering exists, and only on a failed tick), so it needed no change; it shares `track_reference` with the lane.
- **S2/P2 (important), accepted.** `cannot_track_reason_` and the hold are cleared at run start, and the startup hold (tracker
  has not steered yet in this run) has a deadline, parameter `tracker_startup_hold_s`, default 10 s from admission. Choice: the
  host costmap activates in about 2.5 s, so 10 s is four times that; it is below the costmap's own 30 s transform wait, so a host
  that never comes up faults the run in seconds, with `Tracker not ready at the startup deadline: <reason>`. The hold ends only
  on a failed tick on a valid lane; a missing lane at startup is lost evidence at once, as on v2. Tests (`mission_nav2_host_test`,
  six new cases with the Basic course fed a clear course and scan): transient failure held, persistent failure faults, invalid
  lane faults at once, stale lane faults at the lane's own limit, startup deadline faults, a run after a failed run does not
  inherit the hold. The invalid-lane, stale-lane, startup and next-run tests were red first.
- **P3**, accepted: this entry, the mission README and a "superseded" marker on the T6 text.
- **S3**, accepted (`524207b`): test-only `body_reference()` removed; its test writes the expected points out. `body_state()`
  is used in production, so the header stays.
- **S5 and S8**, accepted (`66fa113`): the host takes its odometry timeout from `TrackerConfig::max_reference_age_s` (the session's
  `sensor_timeout_s`), `host.odometry_timeout_s` is gone from `trackers.yaml` and rejected; `controller.lookahead_dist` is rejected
  with a message that the session sets it. Red-first tests in `nav2_host_test` and `test_effective_session.py`. The plan's table
  row for `odometry_timeout_s` is history; the value is now derived.
- **S6** (`e3545b9`): the teardown comment now points at the order in `stop()`. **S7** (`6e83361`): "Course marking color conversion
  failed". No test covers that error string.
- **S4, skipped:** duplicate yaw/quaternion helpers; low risk, left for a later cleanup.
- **Default behaviour.** The lane_steering path is unchanged: only the odom-frame branch sets the new failure flag, and a body-frame
  tracker never reaches the hold or the startup deadline.
- **Gates** (clean build of `HEAD` before this entry): `./scripts/test-ros.sh` 964 tests, 0 failures. `./scripts/test-replay.sh`
  passed. `test-sim.sh quick`: qual nominal pass (clearance 0.211 m), basic nominal pass (5.48 m, finish confirmed at 50.88 s).
  `qual`: 4 of 4 (nominal clearance 0.210 m, operator_stop, adjacent, input_loss). `basic` (lane_steering): 6 of 6 on the fifth
  run (nominal 5.48 m, uncertain 5.49 m, withheld 0.62 m, prohibited 2.78 m, blocked 2.78 m, stale 1.77 m). `basic --tracker rpp
  --bypass-tracker rpp`: 6 of 6 on the second run (5.49, 5.48, 0.62, 2.78, 2.78, 1.77 m). `qual --tracker rpp`: 4 of 4 (nominal
  clearance 0.209 m).
- **Sim failures seen on the way, all on the lane_steering path or at shutdown, none in code this work changed.** `basic` run 1:
  `stale` failed `score_basic` ("Recorded result does not match the accepted run and probe result"); the recorded result matches
  but `basic_smoke` writes `result_s` as `sec + nanosec * 1e-9` (14.475999999999999) and the scorer compares it for equality with
  `stamp_ns / 1e9` (14.476), a latent float-equality flake that depends on the result's stamp. Run 2: `prohibited` launch did not
  shut down (the carried-forward `nav2_costmap_2d` SIGSEGV at exit, exit code -11). Run 3 (and an rpp run) had `uncertain`,
  `blocked` and `stale` die on authority "Lane observation missing, invalid or stale" or a mission lane-evidence fault, with no gap
  in the recorded sensor stamps (largest 0.15 s) and sustained load (average about 5 of 24 cores); not reproduced on rerun. Run 4:
  `stale` failed "Fault cannot be attributed to the paused stopping perception", a timing race in that case (result at 14.54 s
  against 14.48 s and 14.50 s in other runs). Reruns passed. I did not run a v2 baseline to measure the base rate of these, so
  "pre-existing" rests on the code paths, not on a comparison.
