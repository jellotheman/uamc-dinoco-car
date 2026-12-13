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

**Status (2026-12-12):** Qualification and Basic Heat run in simulation and
replay. Increment 3 (Intermediate Heat) is partial, on branch `increment-3`
(not pushed): stages S and A (course model, behaviour layer, route
localization, course-driven sim, operator course view) and stage B (white
marks, the 2-D detector node, the camera observation node, the dataset
generator, Kaggle training and the offline evaluation) are built and gated in
simulation. The detector's verified training run meets the provisional simulated hold-out
targets. Closed-loop detector evidence remains open. Junction, roundabout and
parking are built in simulation, with T12 integration checks still open. The
car checks (stage D) remain open.
Nothing is physical evidence. See the
[Increment 3 plan](docs/development/plans/2026-12-10-increment-03-intermediate-heat.md),
the [stage B decisions log](docs/wiki/2026-12-10-increment-03-decisions.md) and
the [stage B remaining](docs/development/handoffs/2026-12-12-increment-03-stage-b-remaining.md)
and [stage C](docs/development/handoffs/2026-12-12-increment-03-stage-c.md) handoffs.
