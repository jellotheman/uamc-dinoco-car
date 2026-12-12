# Project instructions

## Workspace

Use the task's Git worktree in the `Ubuntu-24.04` WSL distribution. The
competition rewrite checkout is `/home/sreer/projects/uamc-v2`. The Windows
folder at `C:\Users\sreer\Documents\ChatGPT\uamc` is a local pointer, not a
source checkout. At the start of work, verify the root with
`git rev-parse --show-toplevel`, check `git status --short --branch`, and
preserve unrelated changes. Work on the branch requested for the task.

## Read first

In every session, including delegated workers and read-only reviewers, read
both the [root README](README.md) and the [documentation index](docs/README.md)
before task-specific work. Then read all that apply:

- **ROS, launch, or scorer work:** Read the
  [workspace README](ros2_ws/src/README.md) and each affected package README.
  Check relevant documented run commands against the package launch files.
- **Design decisions:** Read the [design overview](docs/design/README.md).
- **Continuation:** Read the [handoffs index](docs/development/handoffs/README.md).
- **Earlier task results:** Start with the [wiki](docs/wiki/index.md).

## Verify changes

Read the applicable plans before editing and follow the
[testing guide](docs/guides/testing.md). Run the checks that match what
changed; report results and explain any checks that could not run.

- **ROS C++/Python code, nodes, messages, build, or launch assembly:** Run
  `./scripts/test-ros.sh` (aliased as `./scripts/verify-jazzy.sh`) from the
  repository root. See
  [Clean build and test](ros2_ws/src/README.md#clean-build-and-test).
- **Driving, mission, authority, perception, tracking, simulation, or live
  launch changes:** Run `./scripts/test-ros.sh` and `./scripts/test-sim.sh quick`
  (or `basic`, `qual`, or `all` for broader runtime changes). Also check the
  [simulator launch checks](ros2_ws/src/uamc_sim/README.md#bag-free-launch-coverage)
  when modifying simulator assets or launch files.
- **Replay, recording, archive decoding, or operator playback changes:** Run
  `./scripts/test-ros.sh` and `./scripts/test-replay.sh`.
- **Firmware (`ros2_ws/src/uamc_firmware/`) changes:** Run
  `./scripts/test-firmware.sh`.
- **Physical-car code (ESP32 adapter, sensor bridge, vehicle link, actuator
  sweep, car probe) or firmware protocol changes, and before a physical
  trial:** Run `./scripts/test-ros.sh --with-car`. These tests are skipped
  by default (see the
  [testing guide](docs/guides/testing.md#physical-car-tests)).
- **Offline scorers (`score_basic`, `score_practice`) or archived `.msg`
  schema changes ONLY:** Run `./scripts/test-ros.sh` and
  `./scripts/test-scorer-compat.sh` (see the
  [archived scorer regression guide](docs/archive/scorer-regression.md)).
  Archived scorer comparison checks frozen S6/S7 bags only; it does **not**
  test live driving code.

Passing the Jazzy check, CI, simulation, replay, or firmware checks does not
establish physical readiness.

## Documentation

### Write documentation

- When starting a new task or initializing its context, first build an
  understanding of the current documentation tree: list the folders and
  files under `docs/` (an agent-parseable tree or
  `find docs -name '*.md' | sort` view), and learn each folder's purpose
  and file-naming structure from its README, not only where new files go.

### Save documentation

- **Handoffs:** Save project continuation notes in
  [`docs/development/handoffs/`](docs/development/handoffs/README.md) as
  `YYYY-MM-DD-topic.md` (add `-part-NN` for a series), and add a row to its
  index. Link earlier handoffs and record the checkpoint, verification and next
  action. This project destination takes precedence over a generic handoff
  skill's temporary-directory default. Use a temp-only copy when explicitly
  requested. Keep credentials and raw transcripts out of handoff notes.
- **Dated results and decisions:** Save in [`docs/wiki/`](docs/wiki/index.md)
  as `YYYY-MM-DD-topic.md`, cite the commit or checkpoint, and link the new
  page under the relevant section of the wiki index.
- **Development:** Put plans in `docs/development/plans/` and reviews in
  `docs/development/reviews/`. When an umbrella plan closes, carry its open
  items and context packet forward as the
  [plans README](docs/development/plans/README.md#carry-forward-between-plans)
  describes. Use the [development index](docs/development/README.md)
  for navigation and its instructions for ignored local Pi session exports.
- **Current documentation:** Keep package documentation in its package
  README, system contracts in `docs/design/`, runbooks in `docs/guides/`,
  and source/reference material in `docs/reference/`. Put superseded material
  in `docs/archive/`. Keep top-level navigation in `README.md` and
  `docs/README.md`, and update the relevant indexes and links when adding,
  moving, or renaming docs.

## Project conventions

- Target ROS 2 Jazzy and Gazebo Harmonic. Put ROS packages under `ros2_ws/src`
  and use the `uamc_` prefix for team packages. Write team-owned runtime code
  in straightforward C++17 with `rclcpp`, `ament_cmake`, and conventional
  headers and `.cpp` files.
- Prefer maintained packages and their documented integration patterns.
  Validate their fit for an actual use case before writing a local substitute.
- Treat geometry and calibration as provisional until measured. Keep physical
  actuation disabled until the controller, firmware, feedback, emergency
  cutoff, calibration, and wiring are verified on the vehicle. Use simulation
  and replay evidence for the properties those environments can demonstrate.
- Before committing, inspect the staged diff and group related edits. Push
  only to the requested branch and report commit IDs when publishing changes.
