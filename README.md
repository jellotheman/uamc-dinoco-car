# UAMC

UAMC is an autonomous RC car for marked, controlled courses. It targets the
full urban driving competition, from lane following and controlled stopping
through route following, parking and interactions with moving traffic.
Practice, simulation and replay support the same driving system. The target
platform is ROS 2 Jazzy, C++17 and Gazebo Harmonic.

- [Documentation](docs/README.md) lists the guides, design and project records.
- [Testing guide](docs/guides/testing.md) lists which script to run for each
  change (`test-ros.sh`, `test-sim.sh`, `test-replay.sh`, `test-firmware.sh`).
- [Practice simulation](docs/guides/practice-simulation.md) walks through the
  first run. The [ROS 2 workspace](ros2_ws/src/README.md) covers build, setup,
  and the [clean Jazzy check](ros2_ws/src/README.md#clean-build-and-test).
- [System design](docs/design/README.md) maps the competition milestones to
  requirements and verification.
- [Development handoffs](docs/development/handoffs/README.md) and the
  [wiki](docs/wiki/index.md) record earlier work and where to resume.

**Status (2026-12-13):** Qualification and Basic Heat run in simulation and
replay. Increment 3 (Intermediate Heat) is partial, on branch `increment-3`
(pushed): stages S and A (course model, behaviour layer, route
localization, course-driven sim, operator course view) and stage B (white
marks, the 2-D detector node, the camera observation node, the dataset
generator, Kaggle training and the offline evaluation) are built and gated in
simulation. The detector's verified training run meets the provisional simulated hold-out
targets. Closed-loop detector evidence remains open. Junction, roundabout, parking and the end-to-end
Intermediate run are built in simulation. T12 closed in simulation on a reduced
gate; the skipped checks are being run in steps B1 and B14 of the
[current plan](docs/development/plans/2026-12-13-post-t12-task-architecture.md#current-plan-overhaul-2026-12-13),
which the post-T12 work follows. Car commissioning is in progress: the U4
bench test and car check C1 (ESC reverse) have passed; the other car checks
remain open.
Nothing is physical evidence. See the
[Increment 3 plan](docs/development/plans/2026-12-10-increment-03-intermediate-heat.md),
the [stage B decisions log](docs/wiki/2026-12-10-increment-03-decisions.md) and
the [stage B remaining](docs/development/handoffs/2026-12-12-increment-03-stage-b-remaining.md),
[stage C](docs/development/handoffs/2026-12-12-increment-03-stage-c.md) and
[stage C close](docs/development/handoffs/2026-12-13-increment-03-stage-c-close.md) handoffs.
