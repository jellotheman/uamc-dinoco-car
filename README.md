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
