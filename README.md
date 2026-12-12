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

**Status (2026-12-11):** Qualification and Basic Heat run in simulation and
replay. Increment 3 (Intermediate Heat) is partial: stages S and A (course
model, behaviour layer, route localization, course-driven sim, operator course
view) are done in simulation on branch `increment-3`; white-mark and camera perception (stage B) is built in simulation as of
2026-12-12, with the detector's accuracy still to be recorded; junction,
roundabout and parking (stage C) and the car checks (stage D) are not started. Nothing is physical evidence. See the
[Increment 3 plan](docs/development/plans/2026-12-10-increment-03-intermediate-heat.md)
and the [latest handoff](docs/development/handoffs/2026-12-11-increment-03-stages-s-a.md).
