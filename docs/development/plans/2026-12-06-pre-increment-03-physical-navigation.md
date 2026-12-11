# Pre-Increment 3 physical navigation plan

2026-12-06. Common reference plan and checklist for the pre-Increment 3
physical navigation tasks (**U1–U4** and **A1–A6**), forked from checkpoint
`ec54f18` on `v2`.

This plan prepares physical vehicle actuation, wheel-plus-IMU localization,
TF, rolling local costmap, and Nav2 Regulated Pure Pursuit (RPP) on
Qualification and Basic Heat before Increment 3 (traffic lights, roundabouts,
autonomous parking, sign detection, and GraphML global routing).

## Context ingestion (read first in every session)

Every branch session, delegated worker, and read-only reviewer must read:

1. [Root README](../../../README.md) and [documentation index](../../README.md).
2. [Physical navigation handoff](../handoffs/2026-12-04-pre-increment-03-physical-navigation.md)
   and [Dinoco stationary inspection](../../reference/dinoco-vehicle-inspection.md).
3. [Testing guide](../../guides/testing.md) and
   [workspace README](../../../ros2_ws/src/README.md).
4. Task-specific references as listed in each task brief below (for example
   [interface control](../../design/interface-control.md) and
   [Dinoco ESP32 firmware README](../../../ros2_ws/src/uamc_firmware/README.md)).
5. **Upstream results.** For every task your task depends on, directly or
   through the nesting map, read the plan and wiki pages linked in its
   `Done` cell, and the decisions page linked in its brief.
6. **[Carried-forward open items](#carried-forward-open-items)** below: every
   item listed under your task, and the "Any later task" items. Start with the
   [grouped overview](#grouped-overview). When your task closes an item, tick
   it here with the commit or wiki page. When it finds a new one, add it under
   the task that owns it, and add it to its group in the overview.

## Workspace, branching, and safety rules

- **Checkpoint base:** `/home/sreer/projects/uamc-v2`, branch `v2` at
  `ec54f18`, ROS 2 Jazzy and Gazebo Harmonic.
- **Branch nesting:** Fork independent branches (`A1`, `A2`, `A6-sim`) from
  `v2` (`ec54f18`), and nest dependent branches along the dependency graph
  below (`A1 → A3 → A4 → A5 → A6-phys`, joined with `A2`).
- **Session precedence & replay isolation:** Follow Round 4 launch rules —
  keep domain 97 locked for isolated replay, enforce session-file precedence
  in `practice.launch.py`, and keep launch arguments in standalone
  `practice_sim.launch.py`.
- **Physical safety:** Keep drive power isolated and the physical cutoff
  engaged until **U4** restrained bench checks pass. Do not commit or push
  unverified physical actuation changes to shared remotes.
- **Scope boundary:** Do **not** pull Increment 3 behaviors (traffic lights,
  roundabouts, parking, sign detection, GraphML global routing) into
  pre-Increment 3 branches.

## Verification baseline & bookkeeping

Run the checks matching what changed (per [testing guide](../../guides/testing.md)):

- **Firmware / Pi capture (`A1`, `U1`, `U2`):** `./scripts/test-firmware.sh`
- **ROS C++/Python, messages, launch (`A2–A6`):** `./scripts/test-ros.sh`
- **Simulation / RPP / costmap (`A4–A6`):** `./scripts/test-sim.sh quick`
  (and `basic` or `qual` for tracker/nav benchmarks)
- **Replay (`A3–A5`):** `./scripts/test-replay.sh`

After completing any task (`U1–U4` or `A1–A6`):

1. Tick the task's `Done` box (`☐` → `☑`) in the tables below.
2. Record dated findings, calibration constants, or evidence in a new
   `docs/wiki/YYYY-MM-DD-topic.md` page and link it from the
   [wiki index](../../wiki/index.md).
3. Commit scoped changes on the task's branch with verification results noted
   before starting downstream nested tasks.
4. If that was the last open task (A6-phys, with U4), follow
   [Closing this plan](#closing-this-plan).

## Orchestration & skill usage

- **One branch / one task scope per session.** Avoid mixing unrelated tasks
  in the same branch.
- **User-paired hardware tasks (`U1–U4`):** Run the paired user step inside
  the linked agent session (`U1`/`U2` in `A1`, `U3` in `A5`, `U4` in `A2`
  then `A6-phys`).
- **Chief of Staff orchestration:** Each task session uses `chief-of-staff`
  to orchestrate subagents toward the preset task goal. When a task needs a
  detailed implementation plan, create one with the appropriate planning
  skills/tools and save it under `docs/development/plans/YYYY-MM-DD-topic.md`;
  if the change is small enough to be throwaway, keep a temporary artifact
  instead.
- **Situational skills:**
  - `codebase-design` — when shaping module boundaries, public interfaces, or
    seams between ROS nodes, hardware adapters, and controllers.
  - `tdd` — when building deterministic protocol parsers, unit/contract
    tests, or integration harnesses before wiring live hardware.
  - `diagnosing-bugs` — when tracking down serial/watchdog timing failures,
    clock-alignment issues, EKF drift, or costmap/planner mismatches.
  - `research` — when verifying third-party package behavior, Nav2/EKF
    configuration contracts, or sensor/hardware specifications from primary
    sources.
  - `domain-modeling` — when clarifying coordinate frames, state models, or
    shared interface terminology across packages.
  - `prototype` — when quickly sanity-checking a state transition, filter
    pipeline, or controller configuration before committing to a full
    implementation.
  - `code-review` — when auditing a completed branch against repository
    standards and the task's acceptance criteria before merging.

---

## Task checklists

### User tasks (`U1–U4`)

| # | Task | Paired Session | What it unlocks | Done |
| --- | --- | --- | --- | --- |
| **U1** | Confirm BNO055 wiring/pins in `config.h`, flash default `dinoco_esp32.ino` with drive power isolated, and connect ESP32 to the Pi. | **A1** | **A1** can capture live IMU readings. | ☑ ([2026-12-08](../../wiki/2026-12-08-sensor-commissioning.md)) |
| **U2** | Mount AS5600 + magnet (fitted inside the differential, about 4.5 magnet turns per wheel turn); record standstill, then roll forward and reverse over a measured floor distance. | **A1** | **A1** / **A4** get encoder direction, m/rev, and standstill noise. | ☑ ([2026-12-08](../../wiki/2026-12-08-sensor-commissioning.md)) |
| **U3** | Measure the car's outline from above relative to the rear-axle centre (forward, backward, left, right, including tires and bumpers). | **A5** | **A5** can configure and verify the costmap footprint. | ☑ ([330 × 205 mm](../../wiki/2026-12-09-a5-rolling-local-costmap-decisions.md#u3-outline-on-2026-12-09)) |
| **U4** | Be at the car for a restrained bench test once the adapter is ready (physical cutoff, steering sign, neutral on command expiry, serial check). | **A2** (then **A6-phys**) | **A2** bench acceptance and **A6-phys** track trial. | ☐ (tools and [runbook](../../guides/car-commissioning.md) ready; first bench attempt on 2026-12-10 blocked: no drive power) |

### Agent tasks (`A1–A6`)

| # | Task | Depends on (Nesting) | Verification Gate | Done |
| --- | --- | --- | --- | --- |
| **A1** | Capture BNO055 + AS5600 read-only on Pi via `capture.py` (no ROS bridge yet); verify axes, stationary bias, cadence, wheel direction, m/rev, and standstill deadband, and record constants in a wiki note. | `ec54f18` + **U1** (IMU), then **U2** (wheel) | `./scripts/test-firmware.sh` + logged Pi capture | ☑ ([constants](../../wiki/2026-12-08-sensor-commissioning.md); cadence fixed in `d15eb8a`) |
| **A2** | Build **v2 physical actuator adapter** (in `uamc_bringup` alongside `sim_adapter.cpp`) from v1 serial code, subscribing to `motion_authority` approved Ackermann output (`IF-actuation` → `S,<steer>,<throttle>\n`); verify expiry, neutral, and framing offline, then bench-test. | `ec54f18` (offline); **U4** (bench) | `./scripts/test-ros.sh` + offline serial/expiry tests | ☑ (offline; U4 bench pending) |
| **A3** | Build ROS 2 Pi sensor bridge (`sensor_msgs/Imu` + wheel telemetry from ESP32 serial, acquisition-stamped `LaserScan` via maintained LiDAR driver) and publish verified mounts on `/tf_static` following Round 4 session-file launch precedence. | **A1** (constants/axes) + Pi LiDAR feed | `./scripts/test-ros.sh` | ☑ ([plan](2026-12-08-a3-sensor-bridge.md); [on car](../../wiki/2026-12-08-a3-sensor-bridge-on-car.md)) |
| **A4** | Configure wheel-plus-IMU EKF (`uamc_localization` / `robot_localization`) from **A3** inputs and **U2** wheel constants, publishing `odom -> base_link` on `/tf` and filtered `nav_msgs/Odometry` (no global `map` frame yet); verify time alignment, covariance, and drift. | **A3** + **U2** (wheel constants) | `./scripts/test-ros.sh` + `./scripts/test-sim.sh quick` | ☑ ([plan](2026-12-09-a4-wheel-imu-ekf.md); [on car](../../wiki/2026-12-09-a4-ekf-on-car.md)) |
| **A5** | Configure rolling local costmap (`nav2_costmap_2d`, no global costmap) with **A3** stamped LiDAR, **U3** measured footprint, and **A4** continuous odometry; verify obstacle marking/clearing while keeping `uamc_assessment` stopping independent. | **A3** + **A4** + **U3** | `./scripts/test-ros.sh` + `./scripts/test-sim.sh quick` | ☑ ([plan](2026-12-09-a5-rolling-local-costmap.md); [on car](../../wiki/2026-12-09-a5-costmap-on-car.md)) |
| **A6-sim** | Integrate Nav2 `nav2_controller` (**RPP**) consuming feasible stamped `nav_msgs/Path` and emitting Ackermann requests **upstream of `motion_authority`**; benchmark against `uamc_tracking::lane_steering` on Qualification/Basic in Gazebo. | `ec54f18` (or **A5** for costmap-aware RPP) | `./scripts/test-ros.sh` + `./scripts/test-sim.sh basic` / `qual` | ☑ ([plan](2026-12-09-a6-sim-rpp.md); [evidence](../../wiki/2026-12-10-a6-sim-rpp-evidence.md)) |
| **A6-phys** | Run supervised physical Qualification/Basic trial (no Increment 3 routing/signs/parking) with **A6-sim** RPP + **A5** costmap + **A4** EKF + **A2** physical adapter. | **A2/U4** + **A4** + **A5** + **A6-sim** | Supervised track evidence in wiki | ☐ ([plan](2026-12-10-a6-phys-physical-trial.md); Phase A done; Phase B: T7 done, T8 blocked, T9 started; Basic on the car moved to Increment 3) |

---

## Dependency & branch nesting map

```text
v2 @ ec54f18 (Checkpoint)
│
├── branch: A1 (ESP32 capture & calibration)       [Pair with U1 -> U2]
│   └── branch: A3 (ROS sensor bridge + /tf_static)
│       └── branch: A4 (Wheel+IMU EKF -> /tf odom->base_link) [Needs U2]
│           └── branch: A5 (Rolling local costmap)           [Needs U3]
│               └── branch: A6-phys (RPP physical trial)     [Needs A2/U4]
│
├── branch: A2 (v2 physical actuator adapter)      [Pair with U4]
│   └── (joins A6-phys for vehicle bench & track trial)
│
└── branch: A6-sim (RPP vs current tracker in sim) [Starts in parallel]
```

## Task briefs & starting pointers

- **A1 · Sensor capture & calibration:**
  [dinoco_esp32.ino](../../../ros2_ws/src/uamc_firmware/dinoco_esp32/dinoco_esp32.ino),
  [config.h](../../../ros2_ws/src/uamc_firmware/dinoco_esp32/config.h),
  [capture.py](../../../ros2_ws/src/uamc_firmware/capture.py),
  [firmware plan](2026-12-05-dinoco-esp32-sensor-streams.md).
- **A2 · v2 physical actuator adapter:**
  [A2 offline plan](2026-12-06-a2-physical-actuator-adapter.md),
  [sim_adapter.cpp](../../../ros2_ws/src/uamc_bringup/src/sim_adapter.cpp),
  [motion_authority.cpp](../../../ros2_ws/src/uamc_authority/src/motion_authority.cpp),
  [IF-actuation](../../design/interface-control.md#if-actuation),
  v1 `ros2_ws/src/io/README.md` (`/home/sreer/projects/uamc`).
  [Post-fix offline gates passed](../../wiki/2026-12-06-a2-physical-actuator-adapter.md);
  A2 bench acceptance remains open under **U4**.
- **A3 · ROS sensor bridge & `/tf_static`:**
  [A3 plan](2026-12-08-a3-sensor-bridge.md) and
  [decisions](../../wiki/2026-12-08-a3-sensor-bridge-decisions.md)
  (sensors-only serial owner, standalone physical sensors launch);
  [Dinoco inspection](../../reference/dinoco-vehicle-inspection.md) (provisional
  extrinsics), [IF-feedback](../../design/interface-control.md#if-feedback),
  [practice.launch.py](../../../ros2_ws/src/uamc_bringup/launch/practice.launch.py).
- **A4 · Wheel-plus-IMU EKF:**
  [A4 plan](2026-12-09-a4-wheel-imu-ekf.md) and
  [decisions](../../wiki/2026-12-09-a4-wheel-imu-ekf-decisions.md)
  (standstill gyro bias in the bridge, EKF in the physical sensors launch,
  synthetic test instead of a sim EKF);
  [A3] bridge outputs, [U2] wheel conversion & standstill noise,
  [Increment 2 Q&A §3](../../archive/increment-2-qa.md#3-localization-and-the-ekf--decided-with-a-research-caveat).
- **A5 · Rolling local costmap:**
  [assessment.cpp](../../../ros2_ws/src/uamc_assessment/src/assessment.cpp)
  (keep independent stopping check intact), [U3] measured footprint;
  [A3 on car](../../wiki/2026-12-08-a3-sensor-bridge-on-car.md) and
  [A4 on car](../../wiki/2026-12-09-a4-ekf-on-car.md) and
  [A4 decisions](../../wiki/2026-12-09-a4-wheel-imu-ekf-decisions.md);
  [A5 carried-forward items](#a5--rolling-local-costmap).
- **A6-sim / A6-phys · Nav2 RPP:**
  [uamc_tracking](../../../ros2_ws/src/uamc_tracking/README.md),
  [motion_authority](../../../ros2_ws/src/uamc_authority/README.md),
  [uamc_sim](../../../ros2_ws/src/uamc_sim/README.md);
  [A2 offline result](../../wiki/2026-12-06-a2-physical-actuator-adapter.md),
  [A3 decisions](../../wiki/2026-12-08-a3-sensor-bridge-decisions.md),
  [A4 on car](../../wiki/2026-12-09-a4-ekf-on-car.md);
  [A6 carried-forward items](#a6-sim--sim-odometry-and-rpp) and
  [A6-phys / U4 items](#a6-phys-and-u4--physical-trial).
  For A6-phys, A6-sim (done 2026-12-10) adds the
  [A6-sim evidence](../../wiki/2026-12-10-a6-sim-rpp-evidence.md) and
  [decisions](../../wiki/2026-12-09-a6-sim-rpp-decisions.md), the
  [Nav2 controller host](../../../ros2_ws/src/uamc_tracking_nav2/README.md),
  the bringup [Trackers](../../../ros2_ws/src/uamc_bringup/README.md#trackers)
  section, the [mission README](../../../ros2_ws/src/uamc_mission/README.md)
  (lane reference adapter and steering holds) and the
  [Nav2 1.3.14 controller research](../../reference/nav2-jazzy-controller-research.md).
  A6-phys runs from the [A6-phys plan](2026-12-10-a6-phys-physical-trial.md)
  and its [decisions](../../wiki/2026-12-10-a6-phys-decisions.md).

## Status on 2026-12-10: open, and not blocking Increment 3

Recorded on 2026-12-10 on branch `A6-phys`, after A6-phys Phase A, at the
user's request.

- **Partially open:** only A6-phys Phase B and U4, the car work, remain.
  Everything else is done, and Increment 3 starts from the
  [context packet](#increment-3-context-packet) (the user, 2026-12-10). The
  plan closes fully, with the carry-forward rule, when the car work passes.
- **Done:** A6-phys **Phase A**, the car-free half: one serial owner and the
  DRIVE firmware, the encoder standstill source, odometry trust from the
  bridge diagnostics, the camera on the car, the actuator sweep and fit, the
  physical launch, the code review and its fixes. All gates passed
  ([A6-phys decisions](../../wiki/2026-12-10-a6-phys-decisions.md), "Phase A
  gates").
- **Phase B, on the car** ([runbook](../../guides/car-commissioning.md),
  [handoff](../handoffs/2026-12-10-a6-phys-phase-b-part-01.md)):
  - T7 Pi setup: done. It found the `usb_cam` timestamp bug, fixed in F3.
  - T8 bench test (U4): **blocked**. The sweep ran, but nothing moved: the
    drive battery is most likely flat, and charging waits for a 2S balance
    charger.
  - T9 camera calibration: started. The hand-drawn board wasn't detected.
  - T10–T12 (actuator sweep, Qualification runs, tracker comparison): not
    started; all wait for T8.
- **Increment 3 is not blocked.** What's open is on-car evidence: hardware,
  calibration and the driven trial. No Increment 3 software depends on it.
  Increment 3 can be designed, built and verified in simulation and replay
  now: traffic lights, roundabouts, parking, sign detection, GraphML
  routing, and the white stop-line and crosswalk perception that Basic on
  the car needs (D8).
- **What Increment 3 can't claim until A6-phys closes:** anything on the
  car, meaning physical driving, the default tracker, measured calibration,
  and stopping and lane keeping on a real surface. Its plan must say so,
  carry the open items below, and keep driving changes behind the same
  physical gates.

## Closing this plan

Added on 2026-12-10, after A6-sim. Updated on 2026-12-10 at the user's
request: the plan is **partially open**. It is done for everything except
the car work (A6-phys Phase B and U4; see
[Status on 2026-12-10](#status-on-2026-12-10-open-and-not-blocking-increment-3)),
and Increment 3 may start now with the context packet below. No Increment 3
plan exists yet, and nothing is archived.

When the car work finishes, close the plan fully with the
[carry-forward rule](README.md#carry-forward-between-plans): move the open
items into the Increment 3 plan, copy this packet into it as its
context-ingestion section, and archive. Until then, the open items stay
here, and an Increment 3 session reads them from this plan.

### Increment 3 context packet

Draft written on 2026-12-10; the user confirmed the three tiers. It replaces
the candidate list that was here. Increment 3 is the Intermediate Navigation
Heat: the selected route through a traffic signal and a roundabout to a
parking bay ([requirements](../../design/system-requirements.md#intermediate-heat)).

**Always read, in every Increment 3 session:**

- the [root README](../../../README.md), the [docs index](../../README.md),
  the [testing guide](../../guides/testing.md) and the
  [workspace README](../../../ros2_ws/src/README.md);
- this plan: the [status](#status-on-2026-12-10-open-and-not-blocking-increment-3),
  this packet, and the [carried-forward open items](#carried-forward-open-items),
  starting with the grouped overview;
- the [design overview](../../design/README.md);
- the [TechFest racetrack reference](../../reference/techfest-racetrack.md),
  the only page that says what each heat rehearses (3 Intermediate,
  4 Semifinal, 5 Grand Finale);
- the newest handoff in the [handoffs index](../handoffs/README.md).

**Read when you touch an area:**

- **Design and interfaces:**
  - [system requirements](../../design/system-requirements.md);
  - [concept of operations](../../design/concept-of-operations.md);
  - [system architecture](../../design/system-architecture.md);
  - [interface control](../../design/interface-control.md);
  - [verification and validation](../../design/verification-validation.md).
- **Mission and tracking:**
  - the [A6-sim decisions](../../wiki/2026-12-09-a6-sim-rpp-decisions.md) and
    [evidence](../../wiki/2026-12-10-a6-sim-rpp-evidence.md);
  - the [Nav2 controller research](../../reference/nav2-jazzy-controller-research.md);
  - the [bringup](../../../ros2_ws/src/uamc_bringup/README.md),
    [mission](../../../ros2_ws/src/uamc_mission/README.md),
    [tracking](../../../ros2_ws/src/uamc_tracking/README.md) and
    [Nav2 host](../../../ros2_ws/src/uamc_tracking_nav2/README.md) READMEs.
- **Perception** (signals, signs, white marks):
  - the [perception README](../../../ros2_ws/src/uamc_perception/README.md);
  - the [camera research](../../reference/camera-driver-and-esc-research.md);
  - A6-phys [D8, Basic on the car](../../wiki/2026-12-10-a6-phys-decisions.md#d8-basic-on-the-car)
    (white stop lines and crosswalks).
- **Anything on the car:**
  - the [car commissioning runbook](../../guides/car-commissioning.md);
  - the [A6-phys plan](2026-12-10-a6-phys-physical-trial.md) and
    [decisions](../../wiki/2026-12-10-a6-phys-decisions.md);
  - the [vehicle inspection](../../reference/dinoco-vehicle-inspection.md);
  - the [firmware README](../../../ros2_ws/src/uamc_firmware/README.md);
  - the on-car pages:
    [A2](../../wiki/2026-12-06-a2-physical-actuator-adapter.md),
    [A3](../../wiki/2026-12-08-a3-sensor-bridge-on-car.md),
    [sensor commissioning](../../wiki/2026-12-08-sensor-commissioning.md),
    [A4](../../wiki/2026-12-09-a4-ekf-on-car.md) and
    [A5](../../wiki/2026-12-09-a5-costmap-on-car.md).
- **Odometry and costmap:** the
  [A4 decisions](../../wiki/2026-12-09-a4-wheel-imu-ekf-decisions.md) and
  [A5 decisions](../../wiki/2026-12-09-a5-rolling-local-costmap-decisions.md).
- **Test speed:** the [test-gate speed](../../wiki/2026-12-09-test-gate-speed.md)
  page.

**History** (open only when a question needs it):

- this plan's task tables and the task plans:
  [A2](2026-12-06-a2-physical-actuator-adapter.md),
  [A3](2026-12-08-a3-sensor-bridge.md),
  [A4](2026-12-09-a4-wheel-imu-ekf.md),
  [A5](2026-12-09-a5-rolling-local-costmap.md),
  [A6-sim](2026-12-09-a6-sim-rpp.md) and the
  [ESP32 sensor streams](2026-12-05-dinoco-esp32-sensor-streams.md);
- the older handoffs, the review rounds and the
  [verification retrospective](../../wiki/2026-12-06-verification-retrospective.md),
  through the [wiki index](../../wiki/index.md);
- outside the repo:
  - `~/uamc-evidence/` (A6-sim benchmark JSON);
  - raw recordings on the Pi (`~/uamc-commission/`,
    `~/uamc-container-home/`);
  - the git-ignored `docs/development/pi-sessions/*.jsonl`.

**Gates Increment 3 inherits.**

- Nothing drives on the ground until the U4 bench test (A6-phys T8) passes
  and the user agrees.
- No Increment 3 result counts as physical evidence until the car work
  closes: physical driving, the default tracker, measured calibration, and
  stopping and lane keeping on a real surface.
- Build and verify in simulation and replay first.

**Known for later increments:**

- **For Increment 3 itself:**
  - The **generic task-state interface:** Intermediate needs mission state,
    so add a generic interface instead of renaming the Basic one (G6).
  - **Basic on the car** needs white stop-line and crosswalk perception
    (G7, A6-phys D8).
  - **Low obstacles:** whether to lower or tilt the LiDAR, or add a camera
    obstacle source (G1).
- **For every heat:** A6-phys T12's tracker comparison on the car sets the
  default tracker (G7).
- **Grand Finale (Increment 5):** overtaking reuses the bypass reference and
  `bypass_tracker:=` (G7). Don't build it before Increments 3 and 4.
- **Semifinal and Grand Finale scope:** rows 4 and 5 of the racetrack
  reference's
  [application table](../../reference/techfest-racetrack.md#application-to-the-uamc-rewrite).

## Carried-forward open items

Collected on 2026-12-09 at `v2` `55ec5a8` from the A1–A4 wiki pages. Each item
names its source. These are dated findings, not a description of the current
code: check the cited page before acting, and tick an item (`☐` → `☑`) with
the closing commit or wiki page.

### Grouped overview

Added on 2026-12-09 at `d41bf53`, after A5. It groups the open (☐) items
below by the problem they share. The detailed items under each task heading
stay the record: each row here names the items, and the details and sources
are under the headings that follow. When you add, close or move an item,
update its row here too.

Updated on 2026-12-10 after A6-sim: the turning radius moved to A6-phys,
sim `odom` error closed, and G7 added for the later heats.

Updated on 2026-12-10 after A6-phys Phase A (branch `A6-phys`): the serial
owner, physical launch and `usb_cam` timestamp bug closed; standstill,
odometry trust and the turning radius done in code but waiting for the car;
car power and calibration added; items with no consumer moved to "Any later
task"; Basic on the car moved to Increment 3.

| Group | Open items (detail below) | Owner | Next step |
| --- | --- | --- | --- |
| **G1. What the LiDAR can see** | **Low obstacles are invisible to the LiDAR**, including the floor-return check about 2–2.5 m ahead (A6-phys); **Scan resolution** (Any later task) | A6-phys, then Increment 3 | Computed on 2026-12-10: a 16 cm obstacle car is in the scan from about 0.17 m to 2 m straight ahead, enough for Qualification. Check floor returns on the course in T11. Lowering or tilting the LiDAR, or a camera obstacle source, is an Increment 3 decision. |
| **G2. Stale or wrong inputs go unnoticed** | **Stale-start guard**; closed for the tracker: **The EKF coasts after input loss**; moved to Any later task: **Costmap keeps its last obstacles when scans stop**, **Wheel slip hides in `odom`** | A6-phys | `odometry_trusted` follows the bridge diagnostics (`9fc1cf5`); `lane_steering` doesn't use odometry. `car_probe` reports the resync counters: watch them in T11. Nothing steers from the A5 costmap yet. |
| **G3. Before the car drives itself** | **A2 bench gates (U4)**; **Drive power**; **Pi power supply**; **No physical standstill source** (done in code); **Costmap CPU load on the Pi**; closed: one serial owner, physical launch, `usb_cam` timestamps | U4, then A6-phys | Charge the 2S drive battery and run T8. Give the Pi a supply that doesn't undervolt. Verify `/feedback/motion` on the car and measure CPU with the full launch in T11. |
| **G4. Odometry accuracy under real driving** | **Encoder in tight turns**; **Gyro scale under drive**; **Encoder speed limit**; **Turning radius on the car** (set in config) | A6-phys | The limit is 0.514 rad and the radius 0.411 m, rounded the safe way. T10's sweep measures the real locks; T10 and T11 recheck the encoder and heading under drive. Trial speed is capped at 0.24 m/s, well under 2.48. |
| **G5. Simulation realism** | **Practice launch loads the physical profile**; **Sim courses don't stress odometry** (closed 2026-12-11, Increment 3 T6 and T5) | Any later task | Sim `odom` error is now injectable (`odom_error:=car_like`, A6-sim). Add a tight-turn sim course if a later benchmark needs the drift to bite. A6-sim didn't need sim-only costmap settings. |
| **G6. Housekeeping and test debt** | **Test debt from A3**; **`ekf_synthetic_test` under parallel ctest**; **`mission_authority_contract_test` under parallel ctest**; **Sim scorer flakes**; **LiDAR stamps mark scan start**; **`nav2_costmap_2d` SIGSEGV on SIGINT**; **`rplidar_node` shutdown**; **Uncommitted raw data on the Pi**; **Generic task-state interface** (closed 2026-12-11, Increment 3 T3a+T3b); **Duplicate yaw helpers** (partly closed 2026-12-11); new from A6-phys: **`physical_adapter` exception path**, **Sweep test runtime**, **Late banner ends the link**, **No car pose in the operator view**, **Camera on the Pi**, **`usb_cam` dependencies on a fresh Pi**, **Leftovers on the Pi**, **Costmap keeps its last obstacles**, **Wheel slip** | Any later task | None blocks a trial. Fix when convenient. Closed in A6-phys: the `mission_nav2_host_test` flake (a test race, `d4811ab`). |
| **G7. Later heats reusing A6-sim and A6-phys** | **Grand Finale overtaking**; **Tracker comparison on the car**; **Basic on the car** | Increment 3 and later (comparison: A6-phys T12) | Reuse the bypass reference and `bypass_tracker:=` for the overtake. Repeat the RPP vs `lane_steering` comparison on the car. Basic on the car needs white stop-line and crosswalk perception (Increment 3). |

**Why G4 isn't the turn geometry.** The encoder reads the rear differential
input. An open differential turns its input at the average of the two rear
wheels, which is the rear-axle-centre speed `odom` assumes. So the inner and
outer wheels' different speeds in a turn cancel out exactly. A4's symmetric
ratios (0.86 left, 0.87 right) confirm it. The remaining shortfall is slip:
front-tyre scrub at full lock, and rear tyres skidding against the unpowered
drivetrain when the car is pushed by hand.

### A5 · Rolling local costmap

- ☑ **Pose covariance grows at rest.** The y variance grows about
  0.008 m² per 5 min at standstill while the pose stays put: dead reckoning
  has no absolute position
  ([A4 on car](../../wiki/2026-12-09-a4-ekf-on-car.md)). Accepted: the
  costmap uses `odom` only for a 3 m rolling window, so slow growth is
  tolerable ([A5 decisions](../../wiki/2026-12-09-a5-rolling-local-costmap-decisions.md)).
- ☑ **Sim has no odometry.** Closed by the sim odometry relay, which turns
  `/sim/odometry` into `odom → base_link` and `/odometry/filtered`
  (`4e2d908`, `2d9b178`;
  [A5 decisions](../../wiki/2026-12-09-a5-rolling-local-costmap-decisions.md)).
- ☑ **Stale design text.** The "lacks wheel odometry" lines in
  `docs/design/` are rewritten as dated statements of what A4 and A5
  delivered (A5 T4 commit).
- ☑ **Mount estimates.** The `laser_link` x offset stays an estimate
  (0.210 m) and the IMU position is hand-measured. The LiDAR x is checked
  in the A5 T5 box test
  ([A5 decisions](../../wiki/2026-12-09-a5-rolling-local-costmap-decisions.md)).
  Closed on 2026-12-09: the taped bumper and puck distances agree with x =
  0.210 m within 5 mm. The user confirmed the 175 mm height. The IMU
  position doesn't matter to the EKF, which uses only yaw rate
  ([A5 on car](../../wiki/2026-12-09-a5-costmap-on-car.md)).

### A6-sim · sim odometry and RPP

- ☑ RPP needs `odom` and TF in sim: provided by the A5 sim odometry relay.
  A6-sim consumes `/odometry/filtered` and `odom → base_link`
  (`4e2d908`, `2d9b178`).
- ☑ **Turning radius, in the sim.** RPP's `regulated_linear_scaling_min_radius`
  is 0.425 m, from the sim's 0.50 rad clamp, which is above the measured 0.410 m
  ([A6-sim evidence](../../wiki/2026-12-10-a6-sim-rpp-evidence.md)). The car's
  value moved to A6-phys (below).
- ☑ **Sim `odom` is ground truth.** Closed by `odom_error:=car_like` in the sim
  odometry relay (`0e48bbb`). Tracking didn't change under it; the courses are
  too gentle for the drift to bite
  ([A6-sim evidence](../../wiki/2026-12-10-a6-sim-rpp-evidence.md)).

### A6-phys and U4 · physical trial

- ☐ **Turning radius on the car.** Hand-measured full lock gives a rear-axle
  radius of 0.341 m left (about 34° virtual steer) and 0.410 m right (about
  30°). The locks are asymmetric; set the physical `max_steering` and RPP's
  minimum radius from the larger radius
  ([A4 on car](../../wiki/2026-12-09-a4-ekf-on-car.md)).
  Set in config on 2026-12-10 (A6-phys `cc1f38a`, rounding fixed in
  `bfe58d7`): `vehicle.max_steering_rad` 0.514 (atan(0.232 / 0.410) rounded
  down), `min_turn_radius_m` and `rpp_car` 0.411 (rounded up). Open until
  T10's sweep confirms the real locks.
- ☐ **Tracker comparison on the car.** A6-sim found RPP and `lane_steering`
  equal on tracking, with RPP smoother on the arc. Repeat on the car before
  choosing a default; feed `TrackerState::odometry_trusted` from the bridge
  diagnostics (always true in the sim), and check the 50 ms transform lead
  tolerance and the steering holds against the Pi's timing
  ([A6-sim evidence](../../wiki/2026-12-10-a6-sim-rpp-evidence.md)).
  `odometry_trusted` now follows the diagnostics (`9fc1cf5`); the runs are
  T12.

- ☑ **One serial owner.** The A2 adapter expects the legacy-PWM firmware and
  locks the port; the A3 bridge owns it with sensors-only firmware. Combine
  telemetry and drive commands in one owner after the U4 bench test
  ([A3 decisions](../../wiki/2026-12-08-a3-sensor-bridge-decisions.md)).
  Closed on 2026-12-10 by `vehicle_link` (`cb5debc`) with the DRIVE firmware,
  its query handshake and the port lock (F1, F2;
  [A6-phys decisions](../../wiki/2026-12-10-a6-phys-decisions.md)). Confirmed
  on the car in T7: one `Q` drew `READY,UAMC,2,DRIVE`.
- ☑ **Physical launch.** A physical mode in `practice.launch.py`, and the
  session consumers (monitor, viewer, replay, scorers), wait for A6-phys
  ([A3 decisions](../../wiki/2026-12-08-a3-sensor-bridge-decisions.md)).
  Closed on 2026-12-10: `practice.launch.py environment:=physical
  task:=qualification` (`94af84a`); scorers refuse a physical session,
  replay plays it.
- ☐ **A2 bench gates (U4).** Cutoff, steering sign, neutral on command
  expiry and serial check on the restrained car. The `/physical/backend`
  status topic needs an explicit authority binding in the physical launch
  ([A2 result](../../wiki/2026-12-06-a2-physical-actuator-adapter.md)).
  The binding is in the physical launch (`94af84a`). The first bench attempt
  on 2026-12-10 ran correctly on the host but nothing moved: no drive power
  (see **Drive power** below).
- ☑ **The EKF coasts after input loss.** `robot_localization` keeps
  predicting at the last velocity and has no input-timeout diagnostic. Gate
  `odom` consumers on the bridge's `sensor_bridge: imu topic status` and
  `sensor_bridge: wheel topic status` diagnostics. Deferred from A5 to the
  first consumer that moves the car
  ([A4 decisions](../../wiki/2026-12-09-a4-wheel-imu-ekf-decisions.md);
  [A5 decisions](../../wiki/2026-12-09-a5-rolling-local-costmap-decisions.md)).
  Closed for A6-phys on 2026-12-10: mission's `odometry_trusted` needs both
  bridge statuses OK and recent (`9fc1cf5`). The EKF itself still coasts;
  any new `odom` consumer must gate the same way.
- ☐ **Costmap keeps its last obstacles when scans stop.** It only logs a
  WARN past `expected_update_rate`. The A6-phys consumer must gate on
  `scan_watchdog` (A6-sim's RPP host uses its own empty costmap, so it doesn't
  read this one)
  ([A5 decisions](../../wiki/2026-12-09-a5-rolling-local-costmap-decisions.md)).
  Moved on 2026-12-10 to the first task that steers from the A5 costmap:
  in A6-phys nothing does (D3).
- ☐ **No physical standstill source.** Nothing publishes
  `/feedback/motion` on the car. The EKF must not be that source
  (IF-FEEDBACK); qualify one before the trial
  ([A4 decisions](../../wiki/2026-12-09-a4-wheel-imu-ekf-decisions.md)).
  Done in code on 2026-12-10: `vehicle_link` publishes `/feedback/motion`
  from the encoder (`cb5debc`, D2). Verify on the car in T11.
- ☐ **Encoder in tight turns.** Hand-pushed at full lock, the encoder read
  about 13 % short of the taped path (straight-line calibration was exact).
  Recheck under motor drive and revisit the wheel speed sigma
  (0.01 m/s + 3 % of speed) ([A4 on car](../../wiki/2026-12-09-a4-ekf-on-car.md)).
- ☐ **Encoder speed limit.** Wheel intervals reach 12 ms, so tracking holds
  only up to about 2.48 m/s. Keep trial speeds below it
  ([sensor commissioning](../../wiki/2026-12-08-sensor-commissioning.md)).
- ☐ **Gyro scale under drive.** `gyro_scale` z 1.07 was measured from hand
  turns. Confirm heading closure on a driven loop
  ([A4 on car](../../wiki/2026-12-09-a4-ekf-on-car.md)).
- ☐ **Stale-start guard.** The serial flush, settle window and resync rule
  were confirmed by one clean run only; the fault was intermittent. Watch the
  bridge's missing-frame and resync counters
  ([A3 on car](../../wiki/2026-12-08-a3-sensor-bridge-on-car.md)).

- ☐ **Low obstacles are invisible to the LiDAR.** The RPLIDAR C1 scans a
  single flat plane about 175 mm above the floor (A3 mount estimate). Anything
  lower never reaches `/scan`, so neither the costmap nor `uamc_assessment`
  sees it. The organiser's
  [other elements page](https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/otherelements.html)
  (read 2026-12-09) gives no heights. It says:
  - obstacle vehicles are "cars similar to the one provided to each team, but
    with different casings". The stock Dinoco body is 160 mm tall, under the
    scan plane.
  - pedestrians are "human-like pedestrian dolls", linked to a Simba "Evi
    Love" doll-and-bike toy (Evi dolls are small, roughly 12 cm; not
    confirmed).
  - fixed traffic lights are 24 cm tall.

  **Measured on 2026-12-09
  ([A5 on car](../../wiki/2026-12-09-a5-costmap-on-car.md)):** the plane
  dips forward, because the chassis sits about 5° nose-down.
  - A 14 cm bag was seen 0.48 m and 1.0 m ahead of the LiDAR, but not 0.30 m
    beside the car. A 20 cm box beside the car was missed too.
  - The plane reaches the floor about 2–2.5 m ahead. In the room, glossy
    tiles gave no floor returns; check the track surface.

  Before the trial, measure or obtain the real obstacle heights and decide:
  lower or tilt the LiDAR, or add a camera-based obstacle source. Raised by
  the user on 2026-12-09 during A5.

- ☐ **Wheel slip hides in `odom`.** On 2026-12-09 a snagged cable made the
  wheels slide during a 31 cm push, and `odom` read 18 cm. The bridge
  reported no fault, and the costmap re-marked a box 13 cm off in `odom`.
  Keep cables clear, and consider a slip check (wheel speed against IMU
  yaw rate) before trusting `odom` for stopping
  ([A5 on car](../../wiki/2026-12-09-a5-costmap-on-car.md)).
  Deferred on 2026-12-10 (A6-phys D3): a slip check can't see straight-line
  slip, and nothing stops on `odom` yet; keep cables clear.
- ☐ **Costmap CPU load on the Pi** wasn't recorded in A5 T5. Measure it
  with the full A6 graph. On 2026-12-10 the sensor graph alone used 15.8 % of
  one core; `car_probe` measures the full launch in T11.
- ☐ **Drive power (2026-12-10).** In the first bench attempt nothing moved.
  The 2S 18650 drive battery behind the cutoff is most likely flat (the car
  last drove in November). Charge it with a 2S balance charger, then run T8
  from step 1. If a charged pack still gives nothing, try the ESC's button
  and check the cutoff's contact block. Unplug the battery whenever the car
  is put away ([A6-phys decisions](../../wiki/2026-12-10-a6-phys-decisions.md),
  "T8 bench attempt").
- ☐ **Pi power supply (2026-12-10).** On a USB power bank the Pi logged
  undervoltage 28 times (5 V input about 4.88 V). A dip can drop the USB
  devices, which stops the car safely but loses the run. Use a supply that
  holds 5 V under load.
- ☐ **Camera calibration board (2026-12-10).** A hand-drawn pencil board
  wasn't detected. The lens photos can use a full-screen board on the laptop;
  the floor photos need a solid 5 cm board, printed or inked, flat, with a
  white margin.
- ☑ **`usb_cam` timestamps (2026-12-10).** The apt `usb_cam` 0.8.1 stamps
  images up to 1 s early, which would have made every lane observation
  stale. F3 pinned upstream `501af3d4`, built on the Pi (`39f4d6a`); the
  measured lag is 36.7 ms.

### U3 · footprint

- ☑ Outline relative to the rear-axle centre: a 330 × 205 mm rectangle from
  the user's measurement, placed from the known geometry (front 0.281 m,
  rear 0.049 m, sides 0.1025 m; about 1.5 cm error)
  ([A5 decisions](../../wiki/2026-12-09-a5-rolling-local-costmap-decisions.md)).
  The LiDAR x offset is checked in A5 T5; the IMU position stays the A3 hand
  estimate.

### Any later task

- ☐ **Test debt from A3.** The decoder parity transcript is hand-written,
  not produced by the firmware emitter; the reader-thread exception catch has
  no direct test; `./scripts/test-replay.sh` wasn't run for A3 or A4
  ([A3 decisions](../../wiki/2026-12-08-a3-sensor-bridge-decisions.md)).
- ☐ **`ekf_synthetic_test` under parallel ctest** failed once in 10 runs
  with `--ctest-jobs` (wall-clock paced). It passes alone, as the clean gate
  runs it ([test-gate speed](../../wiki/2026-12-09-test-gate-speed.md)).
- ☐ **Uncommitted raw data on the Pi.** Commissioning recordings in
  `~/uamc-commission/` and A4 run CSVs in `~/uamc-container-home/a4_*.csv`.
  Archive them if later analysis needs them.
- ☐ **`rplidar_node` shutdown** takes more than 5 s after SIGINT; the launch
  escalates to SIGTERM ([A3 on car](../../wiki/2026-12-08-a3-sensor-bridge-on-car.md)).
- ☐ **LiDAR stamps mark scan start** (about 100 ms before receipt), which
  matches `LaserScan` first-ray time but hasn't been checked against an
  independent clock. A5's synthetic test shows the costmap accepts scans
  stamped 100 ms in the past; the independent-clock check remains
  ([A3 on car](../../wiki/2026-12-08-a3-sensor-bridge-on-car.md);
  [A5 decisions](../../wiki/2026-12-09-a5-rolling-local-costmap-decisions.md)).
- ☐ **Scan resolution.** The C1 publishes 720 rays at 0.0087 rad, under
  `uamc_assessment`'s 0.01 rad limit. Recheck if the LiDAR mode or
  `angle_compensate` changes ([A3 on car](../../wiki/2026-12-08-a3-sensor-bridge-on-car.md)).
- ☐ **`nav2_costmap_2d` SIGSEGV on SIGINT.** Upstream `nav2_costmap_2d`
  1.3.14 exits with SIGSEGV (-11) at SIGINT after cleanup and bond destroy
  have completed, not during deactivate. It reproduces when the binary is run
  directly, with no launch (3 of 3). Harmless for a run, the launch still
  exits 0, but it logs a "process has died" line and may leave core files.
  On 2026-12-09 gdb placed it in `rclcpp::CallbackGroup::~CallbackGroup()`
  from `~Costmap2DROS` after `rclcpp::shutdown()`. Any configured node does
  it, and no shutdown order avoids it. There is no fix in the jazzy or main
  branches, and 1.3.14 is the newest jazzy package.
  - **Mitigated in A5 (`9903fa1`):** the physical launch runs the costmap
    with core dumps off. The Pi container dumped `core` files with an
    unlimited core limit.
  - **Still open:** recheck when a newer `ros-jazzy-nav2-costmap-2d` ships,
    or report it upstream. `practice.launch.py` (dev machine only) has no
    prefix. In A6-sim it failed one `test-sim.sh basic` case at shutdown
    (exit -11). The RPP host's in-process costmap inside mission doesn't hit
    it (10 of 10 clean exits; [A6-sim decisions](../../wiki/2026-12-09-a6-sim-rpp-decisions.md)).
  ([A5 decisions](../../wiki/2026-12-09-a5-rolling-local-costmap-decisions.md))
- ☑ **Sim courses don't stress odometry.** *Closed 2026-12-11 (Increment 3 T6 `c35f454`, T5 `7d8256d`): the connected Intermediate route (junction, roundabout, bays) is driven under `odom_error:=car_like` by `test-sim.sh localize`, and tracking differs (pure pursuit 1.02 m between snaps, RPP 0.154 m). Sim only.* With `odom_error:=car_like`, sim
  `odom` drifts 32 mm on Qualification and 255 mm on Basic but tracking doesn't
  change: the 1.5 m arc and the straight course never reach the tight turns
  where the encoder read 13 % short. Add a tight-turn course if a later
  benchmark needs it ([A6-sim evidence](../../wiki/2026-12-10-a6-sim-rpp-evidence.md)).
- ☐ **Practice launch loads the physical profile.** `practice.launch.py`
  reads the physical profile's `local_costmap` group, so an invalid physical
  profile fails the practice launch. A6-sim didn't need the sim independent
  of it (the RPP host has its own costmap in `trackers.yaml`)
  ([A5 decisions](../../wiki/2026-12-09-a5-rolling-local-costmap-decisions.md)).

- ☑ **Generic task-state interface (2026-12-10).**
  `/mission/basic_state`/`BasicStateV2` and the authority's `basic_` join tie
  mission state to the Basic heat. When the Intermediate heat needs mission
  state, add a generic task-state interface rather than renaming the Basic
  one (naming audit 2026-12-10).
  *Closed 2026-12-11 by Increment 3 T3a (`TaskState`, `DecisionRecord`) and T3b
  (`uamc_task` definitions; authority joins `/mission/task_state` by epoch, no
  `basic_` flag). The Stage A review, half 1, confirmed the port ("Verdict"), and
  its P1 gap (progress could fall across an epoch) was closed in R1. See the
  [review](../reviews/2026-12-11-increment-03-stage-a-review-half-1.md#fixes-applied).*

- ☐ **`mission_authority_contract_test` under parallel ctest** failed
  occasionally with `--ctest-jobs`, like `ekf_synthetic_test`. It passes in
  the clean gate (A6-sim, 2026-12-10).
- ☐ **Sim scorer flakes (2026-12-10).** In `test-sim.sh basic`, `stale` once
  failed `score_basic` because `result_s` is compared for float equality
  (14.475999… against 14.476), and once failed "Fault cannot be attributed to
  the paused stopping perception" (a timing race). Reruns passed
  ([A6-sim decisions](../../wiki/2026-12-09-a6-sim-rpp-decisions.md), review entry).
- ☐ **Duplicate yaw helpers.** Quaternion-to-yaw and yaw-to-quaternion are
  written out in both `practice_mission.cpp` and `nav2_controller_tracker.cpp`;
  use `tf2::getYaw` and `tf2::Quaternion::setRPY` (review finding S4, skipped).
  *Partly closed 2026-12-11 (Increment 3 R1): quaternion-to-yaw and angle wrapping
  now live in `uamc_assessment/angle.hpp`, used by mission, the operator view, the
  odometry relay and `uamc_course`. The yaw-to-quaternion lines in
  `nav2_controller_tracker.cpp` remain.*
- ☑ **`mission_nav2_host_test` flake (2026-12-10).** A race in the test,
  not in mission: it read the run id after the fault handler had cleared it.
  Fixed in the test (A6-phys `d4811ab`).
- ☐ **`physical_adapter` exception path (2026-12-10).** Its `main` doesn't
  send neutral on an escaped exception. It isn't used on the car
  (`vehicle_link` replaced it); fix or retire it.
- ☐ **Sweep test runtime (2026-12-10).** `test_actuator_sweep` takes about
  195 s of its 300 s ctest limit, so it may time out on a loaded machine.
- ☐ **Late banner ends the link (2026-12-10).** If a DRIVE banner reaches the
  host more than about 150 ms after a query, a later query can draw a second
  banner, which ends the session. This fails safe: restart the link.
- ☐ **No car pose in the operator view (2026-12-10).** The view draws the car
  from `/sim/truth`, which the car doesn't have.
- ☐ **Camera on the Pi (2026-12-10).**
  - Recording raw 640 × 480 RGB costs CPU and disk; measure in T11.
  - `usb_cam` throws if the camera disconnects.
  - It measures its clock shift only once, so a clock step after start
    offsets every later stamp.
  - The camera runs at about 14 fps under auto exposure.
- ☐ **`usb_cam` dependencies on a fresh Pi (2026-12-10).** `pi-setup.sh`
  imports the pinned source after `rosdep install`, so on a first run its own
  dependencies aren't resolved (F3).
- ☐ **Leftovers on the Pi (2026-12-10).**
  - The temporary `ros-jazzy-web-video-server`: remove it after T9.
  - A 299 MB `core.3293` from the 2026-12-09 costmap crash: delete it with
    the user's OK.

- ☐ **Grand Finale overtaking.** `BypassReference`, `BypassGeometry` and the
  `bypass_tracker:=` selection are heat-neutral so the finale's overtake of a
  moving obstacle can reuse them; the Basic course state (`basic_course.*`)
  is not ([A6-sim decisions](../../wiki/2026-12-09-a6-sim-rpp-decisions.md), D4b).
- ☐ **Basic on the car (2026-12-10).** Moved to Increment 3 (A6-phys D8).
  The real track marks stop lines and crosswalks in white; the sim's blue,
  green and magenta marks are rehearsal labels, so physical Basic needs
  white-mark perception.
