# Testing and verification

Run only the checks that match what you changed. All commands run from the
repository root.

## What did I change? → What to run

| What you changed | Run |
| --- | --- |
| ROS C++/Python code, nodes, `.msg`/`.srv`/`.action`, or launch assembly | `./scripts/test-ros.sh` |
| Driving, mission, authority, perception, tracking, sim, or live launch | `./scripts/test-ros.sh` then `./scripts/test-sim.sh quick` (`basic`, `qual`, or `all` for broader changes; `course` for the Intermediate scene, truth observer or light scheduler; `localize` for the course matcher or `uamc_course`) |
| Detector dataset, training notebook helpers or offline evaluation (`uamc_sim` `dataset_*`, `accuracy_table`, `uamc_perception` `evaluation_core`) | `./scripts/test-ros.sh`; to see it work, `./scripts/dataset.sh generate OUT --incremental` (one Gazebo, no test mode) then `./scripts/dataset.sh evaluate OUT --mode oracle --incremental` |
| Replay, recording, archive decoding, or operator playback | `./scripts/test-ros.sh` then `./scripts/test-replay.sh` |
| Firmware (`ros2_ws/src/uamc_firmware/`) | `./scripts/test-firmware.sh` |
| Offline scorers (`score_basic`, `score_practice`) or archived `.msg` schemas | `./scripts/test-ros.sh` then `./scripts/test-scorer-compat.sh` |
| Physical vehicle, wiring, calibration, or bench hardware | Manual gates only ([evidence by environment](../design/verification-validation.md#evidence-by-environment)) |

Passing any of the automated scripts above does **not** establish physical
vehicle readiness. Keep physical actuation disabled until the commissioning
gates are verified on the vehicle.

The commands in the table, run **without** development options, are the
authoritative gates and what CI runs. While iterating, the
[fast development loop](#fast-development-loop-opt-in) cuts a
`test-ros.sh` + `test-sim.sh quick` cycle from about 8:40 to about 2:00; run
the clean gates once before you report or merge.

---

## `./scripts/test-ros.sh` (alias `./scripts/verify-jazzy.sh`)

Clean ROS 2 Jazzy build of all 14 ROS packages and full execution of every
registered `gtest` and `pytest` suite in an isolated environment (ignoring
sourced overlays and local colcon defaults). `./scripts/verify-jazzy.sh`
delegates directly to `test-ros.sh` for CI compatibility.

- **Options:** `--help`. Without options this is the clean gate. The
  development options `--incremental [DIR]`, `--packages-select PKG...`,
  `--packages-above PKG...`, `--ctest-jobs N` and `--build-only` are described
  under [Fast development loop](#fast-development-loop-opt-in).
- **What it proves:** Everything compiles cleanly under ROS 2 Jazzy and all
  registered unit, geometry, archive-decoding, launch-assembly, and lock-logic
  tests pass.
- **What it cannot prove:** Live Gazebo simulation, real sensor rendering,
  DDS motion/clock behavior, vehicle trajectory scoring, or ESP32 firmware.
- **Where to inspect failures:** The script prints `Verification output: <dir>`
  (under `${TMPDIR:-/tmp}/uamc-jazzy.XXXXXXXX`) and keeps it for inspection:
  - Full test summary: `<dir>/log/test-result.txt`
  - Per-package build/test logs: `<dir>/log/build_*/` and `<dir>/log/test_*/`

## Optional NCNN for the detector (T8a)

`uamc_perception` builds its NCNN detector backend, `detect_image` and `ncnn_backend_test`
only when `find_package(ncnn)` succeeds; without NCNN everything else, including the
detector node (which then idles) and `detection_core_test`, builds and passes, so the gates
work on a machine with no NCNN. To include NCNN, build it into a user prefix once (commands in the
[perception README](../../ros2_ws/src/uamc_perception/README.md#ncnn)) and export
`UAMC_NCNN_PREFIX=<prefix>` before `test-ros.sh`, `test-sim.sh` or `test-replay.sh`
(the first passes it through its clean environment). The CMake status line says which case
built. CI has no NCNN, so it runs the skipped-NCNN case.

## Detector dataset and offline evaluation (T8c)

`./scripts/dataset.sh` has three subcommands, all sim only and none part of `test-sim.sh quick`/`all`:
`generate OUT` (one Gazebo, the Intermediate scene, randomised labelled frames; about 5 minutes per 600
frames), `check DATASET` (the notebook's no-GPU dataset check) and `evaluate DATASET --mode oracle|model`
(per class and distance band recall, precision, range error and light-state accuracy as a markdown table).
Their pure parts are unit tests in `test-ros.sh` (`uamc_sim` `test_dataset_*`, `test_accuracy_table`,
`test_eval_args`, `test_training_tools`; `uamc_perception` `evaluation_core_test`); the generator, which
needs Gazebo, is run by hand. Steps and the Colab notebook: [training README](../../ros2_ws/src/uamc_sim/training/README.md).

`./scripts/train.sh DATASET` (T8e) trains on Kaggle from the command line; its packaging, metadata, polling and
unpacking are unit tests (`test_kaggle_train`, with the kaggle CLI faked) in `test-ros.sh`. The real upload and GPU run
needs a Kaggle token and is run by hand (`--dry-run` shows the plan; `--smoke` is a 2-epoch trial). `./scripts/train.sh
export-check [--incremental]` runs the recipe's export half on an untrained model on the CPU (about 3 GB for a PyTorch
virtualenv, first run only).

## Increment 3 status in these checks

Increment 3 (Intermediate Heat) is **partial**: stages S and A (course model,
behaviour layer, course matcher, course-driven sim, operator course view) are
done in simulation and replay; stage B has T7 (white marks), T8a (the 2-D detector
node, opt-in with `detector:=true`) and T8b (the camera observation node, opt-in with
`observation:=true`) and T8c (the dataset generator, Colab notebook and offline evaluation, `scripts/dataset.sh`;
no model trained on our classes exists yet); stages C (junction, roundabout,
parking, end-to-end) and D (car checks) are not started. So the checks below
cover the foundations only. There is no `test-sim.sh intermediate` mode yet (T12
adds it), the `course` and `localize` modes run the Qualification task or a
sim-only driver on the Intermediate scene, and nothing in them is physical
evidence. See the [Increment 3 plan](../development/plans/2026-12-10-increment-03-intermediate-heat.md)
and the [stage A handoff](../development/handoffs/2026-12-11-increment-03-stages-s-a.md).

## `./scripts/test-sim.sh`

Runs live headless Gazebo simulation smoke probes sequentially and immediately
scores each fresh recording against ground truth (`score_practice` for
Qualification, `score_basic` for Basic Heat; both are configurations of the
[scorer core](../../ros2_ws/src/uamc_bringup/README.md#scorer-core), as is `score_course`,
which the `course` mode runs on its own recording of the route drive). Prints a per-case `PASS`/`FAIL`
summary table and exits non-zero if any case fails.

```bash
./scripts/test-sim.sh [quick|basic|qual|all|course|localize|observe] [--tracker lane_steering|rpp] [--bypass-tracker lane_steering|rpp] [--odom-error none|car_like] [--marks colour|white] [--detector PARAMS [--observation]] [--install-base DIR | --incremental [DIR]] [--domain ID] [--evidence-dir DIR]
```

- **Modes:**
  - `quick` (default): Qualification `nominal` + Basic `nominal`
  - `basic`: All 6 Basic Heat cases (`nominal`, `uncertain`, `withheld`,
    `prohibited`, `blocked`, `stale`)
  - `qual`: Qualification `nominal`, `operator_stop`, `adjacent`, `input_loss`
  - `all`: `qual` + `basic`
  - `course`: the sim-only Intermediate course scene (`practice_sim.launch.py
    course:=intermediate`): camera publishes, the light scheduler's
    `/sim/signal_truth` names every movement and a lamp visibly changes colour.
    Not scored and not part of `quick`/`all`; see the
    [simulator README](../../ros2_ws/src/uamc_sim/README.md#intermediate-course-scene-sim-only).
  - `localize`: the course matcher's check (T5, sim only). A sim-only route
    driver (no mission, no authority) drives the 77-edge Intermediate route with
    Nav2 RPP (`--tracker lane_steering` is selectable and oscillates in the
    junction corner), `--odom-error` defaults to `car_like`, and the matcher's
    along-route error is scored against `/sim/route_truth`: at most 0.15 m after
    each snap, 0.30 m between (provisional until C4). A second run declares
    `start_junction` for a car placed at `start_route`: its first snap must be
    rejected and the status LOST. About 8 minutes; not part of `quick`/`all`.
    See the [bringup README](../../ros2_ws/src/uamc_bringup/README.md#course-matcher-sim-check-sim-only).
  - `observe`: the camera observation node's check (T8b, sim only): the Intermediate scene
    with `detector:=true observation:=true`, the car placed 0.5 to 2.0 m in front of each sign
    and the junction's light, twice: with an **oracle detector** (boxes projected from the true
    poses, so it measures the vote, range and light state alone) and with the configured model
    (`--detector PARAMS`, default the local COCO smoke model). It writes numbers to
    `<evidence-dir>/observe/{oracle,model}/check.json` and keeps the model run's recording (the
    oracle run keeps none: its boxes come from the true poses, so it is not camera evidence);
    detection is
    reported, not asserted. About 10 minutes; not part of `quick`/`all`. See the
    [perception README](../../ros2_ws/src/uamc_perception/README.md#camera-observation-node-t8b-d5-sim-and-replay-only-until-the-car).
- **Options:**
  - `--detector PARAMS [--observation]`: also run the 2-D detector (`detector:=true
    detector_params:=PARAMS`) and, with `--observation`, the camera observation node, beside
    the quick, basic and qual cases. Off by default; the truth observer stays the source.
  - `--tracker lane_steering|rpp`: Lane tracker for every case of the mode, passed
    to `practice.launch.py` as `tracker:=`. Without it the launch default
    (`lane_steering`) runs, so `quick`, `basic` and `qual` are unchanged.
    `quick --tracker rpp` runs both quick cases with Nav2's Regulated Pure
    Pursuit; the scores are the same scorers' and can differ from the default's.
    The smoke scripts take any launch argument as `--launch-arg NAME=VALUE`.
  - `--bypass-tracker lane_steering|rpp`: Basic bypass tracker, a selection apart
    from `--tracker`, passed as `bypass_tracker=`. Without it the bypass stays pure
    pursuit at its 0.35 m lookahead whatever `--tracker` is. Only the Basic cases
    use it; it is recorded in `session.json`.
  - `--odom-error none|car_like`: Sim-only odometry error in `sim_odom_relay`,
    passed to `practice.launch.py` as `odom_error:=`. Without it (or `none`) the
    relay rebases the measured pose and every mode is unchanged. `car_like`
    dead-reckons a drifting `odom` from a fit to the A4 hand measurements, so
    tracking runs on an odometry that is not ground truth; it combines with
    `--tracker`. The preset is recorded in `session.json`.
  - `--marks colour|white`: Basic paint (T7, D6), passed to `practice.launch.py` as
    `marks:=`. Only with the `basic` mode (the other modes reject it). `colour`, the
    default, is the rehearsal blue stop line and green crosswalk. `white` draws a white
    stop bar and white crosswalk stripes in the same scene and has lane perception detect
    white; the six Basic cases then run as usual, for example
    `./scripts/test-sim.sh basic --marks white --incremental`. The finish stays magenta.
    Recorded in `session.json` (`scene.basic.marks`, `parameters.course_mark_paint`);
    sim and replay only, not physical evidence.
  - `--install-base DIR`: Reuse a prebuilt colcon install directory (for
    example `<jazzy-run-dir>/install`) instead of building a clean temp workspace.
  - `--incremental [DIR]`: Development shortcut. Brings the persistent
    `test-ros.sh --incremental` workspace up to date (build only) and uses its
    install instead of a clean temp build. See
    [Fast development loop](#fast-development-loop-opt-in).
  - `--domain ID`: Localhost `ROS_DOMAIN_ID` (`0..232`, never `97`). By default,
    picks an unused domain starting at `108` with `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.
  - `--evidence-dir DIR`: Keep outputs in a chosen directory instead of
    `${TMPDIR:-/tmp}/uamc-sim.XXXXXXXX`.
- **Reuse one install across modes.** Build once, then pass the same install to
  every mode and to the replay check instead of rebuilding for each gate (the
  stage A gate ran `test-sim.sh all`, `course`, `localize --odom-error car_like`,
  `test-replay.sh` and `test-replay.sh --course` on one clean `test-ros.sh`
  install, about 11 minutes of sim and replay after the 14.5 minute clean build):
  `./scripts/test-ros.sh`, then `./scripts/test-sim.sh all --install-base
  <printed dir>/install`. Run one Gazebo at a time.
- **Tracker benchmark:** `./scripts/benchmark-trackers.sh --out DIR --tracker lane_steering|rpp
  [--bypass-tracker lane_steering|rpp] [--odom-error none|car_like]
  [--mode quick|basic|qual|all] [--repeat N] [--incremental]` runs
  one arm through `test-sim.sh`, keeps every run's directory, writes `benchmark.json` per case
  (`tracker_benchmark run`) and `DIR/comparison.md`. Not part of the gate. See
  [Tracker benchmark](../../ros2_ws/src/uamc_bringup/README.md#tracker-benchmark).
- **What it proves:** End-to-end live launch, Gazebo sensor rendering, driving,
  mission/authority state transitions, fault/stop handling, recording capture,
  and independent ground-truth trajectory/geometry scoring on fresh runs.
- **What it cannot prove:** Isolated replay behavior, ESP32 hardware/wiring, or
  physical vehicle dynamics and stopping distance.
- **Where to inspect failures:** Under `<evidence-dir>/<qual|basic>/<case>/`:
  - `launch.log`: ROS launch, node, and Gazebo output
  - `check.json`: Live probe trace and checks (plus `probe-error.log` on Basic failure)
  - `score.json`: Ground-truth scorer output (`geometry_pass` or `pass`)
  - `<timestamp>-<id>/`: Full saved bag and `session.json`
  - `course` and `localize` modes write `<evidence-dir>/course/` and
    `<evidence-dir>/localize/<nominal|wrong_start>/` with the same kinds of
    files (`score.json` holds the per-event verdicts).

## Running checks (people and agents)

How to call the scripts so the build cache works and a long run shows its
progress. This applies to delegated agents too.

- **Wrap long runs in `run-logged.sh`.** It writes the full output to a log
  file and prints only short timestamped progress lines: `==>` steps, one
  `Finished <<< pkg` line per built package, one
  `==> [3/6] basic uncertain: PASS (58 s)` line per sim case, then the exit
  code and total time. A background task's output then shows how far it has
  got. Do not filter or `tail` its output further.

  ```bash
  ./scripts/run-logged.sh ~/logs/ros.log ./scripts/test-ros.sh --incremental
  ```

- **Let the scripts pick build directories.** Use the clean gate (no options;
  a fresh temporary directory) or `--incremental` with its default directory.
  ccache hashes paths relative to the build directory, so a repeat of either
  layout hits the cache: a second clean build of the same checkout took 80 s
  instead of 403 s (2026-12-12, 89% hits, 3 jobs). An ad hoc directory
  elsewhere, or a different worktree, mostly misses.
- **Build once, then pass that install to the other gates** with
  `--install-base DIR/install` or `--incremental`, instead of letting each of
  `test-sim.sh`, `test-replay.sh` and `test-scorer-compat.sh` build its own.
- **Compile jobs:** `UAMC_BUILD_JOBS` (default 4) sets `make -j`. Each C++
  job can take 1–1.5 GB, so keep jobs × 1.5 GB under the WSL memory limit
  (`memory=` in `%UserProfile%\.wslconfig`; this machine uses 8 GB). A
  build that dies with no compiler error was usually killed for memory: lower
  the jobs.
- **Rendering:** under WSL with a GPU, the sim scripts render Gazebo cameras
  on the GPU through Mesa's d3d12 driver (`UAMC_SIM_RENDER=gpu`, adapter
  `UAMC_SIM_GPU`, default `NVIDIA`). `UAMC_SIM_RENDER=cpu` forces software
  rendering; without `/dev/dxg` the scripts use the CPU. The run prints
  `==> Sim rendering: ...`, and `~/.gz/rendering/ogre2.log` names the
  `GL_RENDERER`. On the Intermediate course the GPU halved the CPU time
  (223 s to 119 s) at about the same wall time, since sims run at real time.
  This is a test-machine setting only; the car does not use it.
- **One heavy job at a time.** Do not run two builds or two Gazebo sessions at
  once on this machine; run gates one after another. Give each concurrent
  ROS run its own `--domain`, never 97.
- **Stop the ROS daemon for your domain afterwards** and leave no background
  processes.

## Fast development loop (opt-in)

Use these options while iterating on a change. They give faster feedback but
do **not** replace the clean gates: before you report verification, open a
pull request or merge, run `./scripts/test-ros.sh` (and `./scripts/test-sim.sh`
if the change needs it) with no development options. CI always runs the clean
gate.

### Where the time goes

Measured on 2026-12-09 at `f3a7566` (WSL2, about 5 GB RAM, 24 cores, builds at
`MAKEFLAGS=-j2` with `--executor sequential`):

| Gate | Total | Clean build | Tests or scenarios |
| --- | --- | --- | --- |
| `test-ros.sh` | 4:24 | 3:29 | 0:54 (517 tests) |
| `test-sim.sh quick` | 4:18 | 2:53 (a second clean build) | 1:24 (qual 26 s, basic 58 s) |

Clean builds are about 73% of a combined run. The slow packages are
`uamc_authority`, `uamc_bringup`, `uamc_mission`, `uamc_operator` and
`uamc_interfaces` (34–40 s each). The tests are dominated by `uamc_bringup`
(41 s run one at a time); its longest single tests are
`test_sensor_bridge_node` (12 s), `test_terminal_continuity` in
`uamc_authority` (12 s) and `mission_authority_contract_test` (11 s). Those
waits are real timing windows (stale timeouts, freshness windows, serial port
reopen), not padding, so they are not shortened. Keep the build sequential
(`--executor sequential`): at `-j2` one build peaked at about 2.5 GB, and
parallel package builds have been OOM-killed on this machine. The compile jobs
inside a package are set by `UAMC_BUILD_JOBS` (see
[Running checks](#running-checks-people-and-agents)).

### Commands

```bash
# Rebuild incrementally into a persistent workspace and run every test.
./scripts/test-ros.sh --incremental --ctest-jobs 4

# Rebuild, then test only the changed package and everything that depends on it.
./scripts/test-ros.sh --incremental --packages-above uamc_mission --ctest-jobs 4

# Run the simulation smoke cases on the same workspace (no second build).
./scripts/test-sim.sh quick --incremental
```

- `--incremental [DIR]` reuses `build/`, `install/` and `log/` in `DIR`
  (default `~/.cache/uamc-ros-ws/<hash of the checkout path>`, so each
  worktree has its own). It keeps the gate's isolated environment, `-j2` and
  sequential build. Every package is rebuilt incrementally, so the install is
  never stale; an unchanged package costs well under a second. Results from
  earlier runs are removed before testing, so `log/test-result.txt` reports
  only this run. A lock stops two runs from sharing one directory.
- `--packages-select PKG...` and `--packages-above PKG...` limit **testing**
  (not building) to those packages, or those packages and everything that
  depends on them. Use `--packages-above` for the package you changed.
- `--ctest-jobs N` runs up to N tests in parallel inside each package (the
  gate runs them one at a time; colcon already runs packages in parallel).
  `4` is enough: the longest single test is then the critical path, and `8`
  was no faster. On `v2` it passed 10 runs at `-j4` and 5 at `-j8`. On `A4`,
  `ekf_synthetic_test` (40 s, wall-clock paced) failed once in 10 parallel runs
  (yaw pose variance over its limit) and passed 6 of 6 runs alone. If a
  wall-clock-paced test fails under `--ctest-jobs`, rerun it without the option
  before treating it as a regression; the clean gate runs it alone.
- `--build-only` updates the workspace without testing; `test-sim.sh
  --incremental` uses it.
- If [ccache](https://ccache.dev/) is installed (`sudo apt install ccache`),
  every build (clean or incremental, in every script) uses it automatically
  (cache in `~/.cache/ccache`, or `$CCACHE_DIR`). See
  [Running checks](#running-checks-people-and-agents) for what makes it hit.
- To start fresh, delete the directory that the script prints as
  `Incremental output:`. Do this after removing or renaming a package, since
  its old install stays in place.

Differences from the clean gates, and why they do not replace them:

- An incremental tree can hide problems that only a clean build shows, such as
  a missing dependency declaration or a stale generated file.
- `--packages-*` skips the tests of packages you did not select.
- `test-sim.sh --incremental` uses an install built with `BUILD_TESTING=ON`;
  the clean simulation gate builds with `BUILD_TESTING=OFF`.
- Parallel ctest runs ROS tests side by side on the same localhost domain,
  which the gate does not.

### Measured times

Same machine and commit, each run passing:

| Run | Time |
| --- | --- |
| Clean `test-ros.sh` (gate) | 4:24 |
| `test-ros.sh --incremental --ctest-jobs 4`, first run (empty directory) | 3:51 |
| `test-ros.sh --incremental`, nothing changed | 0:55 |
| `test-ros.sh --incremental --ctest-jobs 4`, nothing changed | 0:28 |
| `--incremental --packages-above uamc_mission --ctest-jobs 4`, all mission sources touched | 0:35 |
| `--incremental --packages-above uamc_perception --ctest-jobs 4`, all perception sources touched | 0:38 |
| Clean `test-sim.sh quick` (gate) | 4:18 |
| `test-sim.sh quick --incremental`, workspace current | 1:26 |

A typical edit gated by `test-ros.sh` then `test-sim.sh quick` drops from
about 8:40 to about 2:00.

On `A4` (merge `cf878e7`, 658 tests) the clean `test-ros.sh` gate took 5:13
(build 3:25, tests 1:46). An incremental run with nothing changed took 0:55 at
`--ctest-jobs 4` and 1:47 at one job; `ekf_synthetic_test` (40 s) is then the
critical path.

## `./scripts/test-replay.sh`

Verifies read-only isolated replay on domain `97` alongside a separate disarmed
live Gazebo graph (`--live`), checking clock isolation, historical topic
playback, lane recomputation, and absence of live authority leaks.

```bash
./scripts/test-replay.sh [--record PATH | --course | --marks white] [--camera-observations DETECTOR_PARAMS] [--expect N] [--install-base DIR] [--domain ID] [--evidence-dir DIR]
```

- **Options:**
  - `--record PATH`: Closed session directory containing `session.json` and
    `bag/`. If omitted, first runs `practice_smoke.py nominal` to generate a
    fresh closed recording.
  - `--course`: Generate a fresh course-session recording (the Intermediate
    course, a Qualification operator stop, so it sets `--expect 2`) instead of
    the Qualification one, and replay it. Ignored when `--record` is given.
  - `--marks white`: Generate a fresh Basic recording on the white-marked scene
    (`basic_smoke.py nominal`, outcome 1) and replay it. The replay must carry the lane
    node's camera `/perception/landmarks` events (source camera) or it fails.
  - `--camera-observations DETECTOR_PARAMS`: With a generated recording, also run the
    detector (a parameter file that names a model) and the camera observation node, and
    require `/perception/detections` and `/perception/signals` to be recorded and replayed.
    A model-less file is refused at launch in a course session, and an empty topic fails
    the run, so it cannot pass with nothing checked (`replay_smoke.py --require-replayed`).
  - `--expect N`: The terminal outcome the recording must replay (default `1`,
    Qualification success; `2` operator stop, `0` none). A course-session
    recording made by `practice_smoke.py operator_stop` needs `--expect 2`.
  - `--install-base DIR`: Reuse a prebuilt colcon install directory instead of
    building a clean temp workspace.
  - `--domain ID`: Unused localhost `ROS_DOMAIN_ID` for the `--live` Gazebo
    graph (never `97`; default auto-selected starting at `108`).
  - `--evidence-dir DIR`: Output directory (default
    `${TMPDIR:-/tmp}/uamc-replay.XXXXXXXX`).
- **What it proves:** Isolated domain-`97` playback, single replay `/clock`,
  recomputed lane output, and domain isolation from a concurrent disarmed live
  Gazebo session. A recording that carries the course session's lamp truth and
  truth observer topics (`/sim/signal_truth`, `/perception/signs`, `signals`,
  `bays`, `zones`, `landmarks`) also has them replayed, every message still
  marked `source = truth`. `./scripts/test-replay.sh --course` generates such a
  recording (the Intermediate course, a Qualification operator stop, so `--expect 2`)
  and replays it, which also checks `/sim/route_truth`, the matcher's route progress
  and the recorded decision records; the replay check waits for every recorded topic
  or times out.
- **What it cannot prove:** Live closed-loop driving changes, operator Qt GUI
  interactions, or interactive seek/restart. (This mode runs the viewer headless.
  The operator view of a course recording is checked by the `uamc_operator`
  `view_launch_test` against synthetic topics and, by hand, with
  `ros2 launch uamc_bringup replay.launch.py record:=... headless:=false` under
  `QT_QPA_PLATFORM=offscreen` and `UAMC_OPERATOR_SCREENSHOT=<png>`; see the
  [operator README](../../ros2_ws/src/uamc_operator/README.md).)
- **Where to inspect failures:** Under `<evidence-dir>/replay/`:
  - `replay.log`: Isolated replay launch log
  - `live.log`: Concurrent disarmed Gazebo graph log
  - `check.json`: Observed clock publishers, sample counts, recomputed lanes,
    and live isolation counts

## Changing `uamc_interfaces`

A change to a `.msg`, `.srv` or `.action` in `uamc_interfaces` rebuilds that
package and every package that uses it (mission, authority, bringup, operator,
perception, the course matcher and more), because the generated headers change.
The T3a interface set cost a near-full rebuild. Plan an interface change as one commit, run
`./scripts/test-ros.sh --incremental` (not `--packages-select`, which limits
testing only, not building), and then the sim and replay checks that match. A
new topic must also be added to the recorder list and the replay check in the
same ticket.

## Pinned ROS test domains

Tests that start ROS nodes pin a localhost `ROS_DOMAIN_ID` in their
`CMakeLists.txt` so that parallel ctest runs do not meet. Pick a free one for a
new test and add it here. `97` is replay only, never a test. `test-sim.sh`
and `test-replay.sh --live` pick an unused domain from `108` upward unless
`--domain` is given.

| Domain | Test |
| --- | --- |
| 78 | Default of the smoke scripts and of `replay_smoke.py`'s live graph when run alone |
| 80 | `uamc_operator` `view_launch_test` |
| 81 | `uamc_mission` `basic_mission_bypass_test` |
| 82 | `uamc_localization` `course_matcher_node_test` |
| 83 | `uamc_bringup` `mission_authority_contract_test` |
| 84 | `uamc_bringup` `test_sensor_bridge_node` |
| 85 | `uamc_bringup` `test_scan_watchdog` |
| 86 | `uamc_bringup` `ekf_synthetic_test` |
| 87 | `uamc_bringup` `costmap_synthetic_test` |
| 88 | `uamc_bringup` `test_sim_odom_relay` |
| 89 | `uamc_tracking_nav2` `nav2_host_test`, `nav2_host_process_test` |
| 90 | `uamc_mission` `mission_nav2_host_test` |
| 91 | The Pi container (`car_probe`, `pi-setup.sh`), not a test |
| 92 | `uamc_bringup` `trackers_config_test` |
| 93 | `uamc_mission` `bypass_tracking_test` |
| 94 | `uamc_bringup` `test_vehicle_link` |
| 95 | `uamc_perception` `lane_perception_node_test` |
| 96 | `uamc_bringup` `camera_scripts_test` |
| 97 | Isolated replay only |

Check before adding: `grep -rn ROS_DOMAIN_ID ros2_ws/src --include=CMakeLists.txt`.

## Timing tests that can fail under load

Three tests wait on wall-clock windows and each failed once on a busy machine
while passing alone: `PacedRun.QEndsTheRunCleanlyAtAPause` (actuator sweep; its
prompt wait is now 60 s), `mission_nav2_host_test` `DoesNotHoldOnAStaleLane`
(180 ms and 230 ms windows against a 310 ms lane limit) and
`mission_authority_contract_test` `test_sustained_basic_bypass_past_freshness_window`.
Rerun a failing one alone before treating it as a regression. `replay_smoke.py`
once lost an early landmark message; it now waits for every recorded topic.

## `./scripts/test-firmware.sh`

Runs the host C++17 firmware simulation tests (both `UAMC_ENABLE_DRIVE=0`
and `UAMC_ENABLE_DRIVE=1`) and Python decoder/transcript/PTY tests via
`ros2_ws/src/uamc_firmware/test/run_tests.sh`, then compiles both ESP32 sketch
variants for `esp32:esp32:esp32` when `arduino-cli` is available.

```bash
./scripts/test-firmware.sh [--skip-arduino] [--require-arduino]
```

- **Options:**
  - `--skip-arduino`: Run host C++17 + Python tests only; skip `arduino-cli`.
  - `--require-arduino`: Fail instead of warning if `arduino-cli` is not found
    (checks `$ARDUINO_CLI`, `PATH`, and `/tmp/uamc-arduino-toolchain/bin/arduino-cli`).
- **What it proves:** Firmware state machine, CRC-16/CCITT-FALSE framing,
  decoder baseline safety, watchdog/I2C retry logic under mocks, and clean
  ESP32 Arduino compilation for both build variants.
- **What it cannot prove:** Physical I2C clock-stretching, real BNO055/AS5600
  wiring/magnet alignment, USB serial latency on the Pi, or restrained bench PWM
  behavior (see [the firmware README](../../ros2_ws/src/uamc_firmware/README.md)).

## `./scripts/test-scorer-compat.sh`

Narrow compatibility wrapper around `scorer_regression compare` for the frozen
13-recording S6/S7 archive matrix. **Use ONLY when changing offline scorers
(`score_basic`, `score_practice`) or archived `.msg` schemas.**

```bash
./scripts/test-scorer-compat.sh --archive-root /path/to/increment-02-evidence --baseline /path/to/checkpoint.json [--install-base DIR]
```

- **Options & env:** `--archive-root` (or `UAMC_ARCHIVE_ROOT`), `--baseline`
  (or `UAMC_SCORER_BASELINE`), `--install-base DIR`.
- **What it proves:** Offline scorer reports and `.msg` bag decoding remain
  byte/value-compatible with the baseline across the retained S6/S7 bags.
- **What it cannot prove:** Live runtime driving code (`uamc_mission`,
  `uamc_authority`, `uamc_perception`, `uamc_tracking`, `uamc_sim`, `uamc_sim_guard`,
  `uamc_operator`) — archived bags never execute live nodes.
- **How to capture a baseline:** See the
  [archived scorer regression guide](../archive/scorer-regression.md).

## Physical vehicle and bench commissioning

Automated scripts cannot test wiring, sensor mounting, battery protection,
emergency cutoff, steering/ESC calibration, or real traction and braking.
Follow [Verification and validation — evidence by environment](../design/verification-validation.md#evidence-by-environment)
for output-disabled sensor capture, restrained bench checks, and commissioned
physical trials.
