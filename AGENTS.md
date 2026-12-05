# Project instructions

## Workspace

Use the task's Git worktree in the `Ubuntu-24.04` WSL distribution. The
competition rewrite checkout is `/home/sreer/projects/uamc-v2`. The Windows
folder at `C:\Users\sreer\Documents\ChatGPT\uamc` is a local pointer, not a
source checkout. At the start of work, verify the root with
`git rev-parse --show-toplevel`, check `git status --short --branch`, and
preserve unrelated changes. Work on the branch requested for the task.

## Read first

Read the [root README](README.md) before changing project files. Use the
[documentation index](docs/README.md) to find current guides and references.
For design decisions, read the [design overview](docs/design/README.md).
For earlier task results, start with the [wiki](docs/wiki/index.md). For a
requested continuation note, use the [handoffs](docs/development/handoffs/README.md).
For ROS package work, read the workspace and affected package READMEs. Check
documented run commands against the package launch files.

## Project conventions

- Target ROS 2 Jazzy and Gazebo Harmonic. Put ROS packages under `ros2_ws/src`
  and use the `uamc_` prefix for team packages. Write team-owned runtime code
  in straightforward C++17 with `rclcpp`, `ament_cmake`, and conventional
  headers and `.cpp` files.
- Prefer maintained packages and their documented integration patterns.
  Validate their fit for an actual use case before writing a local substitute.
- Keep package documentation with its package and user navigation in the root
  and documentation index. Update links when moving or renaming files.
- Treat geometry and calibration as provisional until measured. Keep physical
  actuation disabled until the controller, firmware, feedback, emergency
  cutoff, calibration, and wiring are verified on the vehicle. Use simulation
  and replay evidence for the properties those environments can demonstrate.
- Run checks appropriate to the change and report what was verified. Before
  committing, inspect the staged diff and group related edits. Push only to
  the requested branch and report commit IDs when publishing changes.
