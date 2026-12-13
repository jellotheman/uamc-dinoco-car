# ROS 2 workspace

The qualification practice workspace targets ROS 2 Jazzy, Gazebo Harmonic and
C++17. On Ubuntu 24.04, install [ROS 2 Jazzy from deb packages][jazzy-debs]
(ROS Base is sufficient), plus the colcon and rosdep tools:

```bash
sudo apt install python3-colcon-common-extensions python3-rosdep
```

If rosdep has not been initialized on the machine, run `sudo rosdep init` once.
From the repository root, install the workspace dependencies:

```bash
rosdep update --rosdistro jazzy
rosdep install --from-paths ros2_ws/src --ignore-src --rosdistro jazzy -y
```

## Clean build and test

Run the clean ROS 2 Jazzy build and test check (the same check as
[GitHub Actions](../../.github/workflows/verify-jazzy.yml) via
`./scripts/verify-jazzy.sh`) from the repository root:

```bash
./scripts/test-ros.sh
```

The script uses only the Jazzy underlay, not any sourced workspace or local
colcon defaults. Each run creates fresh `build`, `install` and `log` bases
in a new directory under `${TMPDIR:-/tmp}`. It prints that directory and keeps
it for inspection, including verbose test results in `log/test-result.txt`
when testing was reached. Remove the printed directory when done. A build
failure stops the run; a test failure still produces the available report and
fails the check. CI attaches the colcon logs and test XML even on failure when
those files are available.

This check builds the ROS packages and runs their registered tests. It does
not run live Gazebo simulation (`./scripts/test-sim.sh`), isolated replay
(`./scripts/test-replay.sh`), ESP32 firmware (`./scripts/test-firmware.sh`),
[archived scorer compatibility][archived-checks], or physical hardware checks.
See the [testing guide][testing-guide] for which check to run after a change;
passing CI does not commission the car.

While iterating, `./scripts/test-ros.sh --incremental` reuses a persistent
build directory and can limit tests to changed packages; see the testing
guide's [fast development loop](../../docs/guides/testing.md#fast-development-loop-opt-in).
It does not replace the clean check above.

## Build an overlay to run the system

From a fresh shell at the repository root with dependencies installed:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

For a workspace previously built with `uamc_practice`, use fresh colcon build
and install directories. Source the new setup from a fresh shell to use the
current package index.

Use [practice bringup](uamc_bringup/README.md) for the live launch and replay.
The [simulator](uamc_sim/README.md) owns the provisional vehicle and scene.
The practice graph combines [perception](uamc_perception/README.md),
[mission](uamc_mission/README.md), in-process [tracking](uamc_tracking/README.md) (with the
[Nav2 controller host](uamc_tracking_nav2/README.md) as a selectable tracker),
and independent [motion authority](uamc_authority/README.md) through the
typed [ROS interfaces](uamc_interfaces/README.md).
The [assessment library](uamc_assessment/README.md) computes swept stopping coverage.
The [sim guard](uamc_sim_guard/README.md) (`uamc_sim_guard`) is the one check that a sim-only node (truth observer, light scheduler, route driver) runs in a Simulation session.
The [course library](uamc_course/README.md) loads the route graph and overlay and plans routes (ROS-free; read by the sim truth observer, the course matcher and the sim world writer).
The [course matcher](uamc_localization/README.md) (`uamc_localization`) localizes the car on the declared route from odometry and landmark events and publishes `RouteProgress` and `map` to `odom`.
The [task definitions](uamc_task/README.md) (ROS-free) hold each task's required inputs, reference sources, finish rule and reverse flag; motion authority and the stopping assessment read them.
The [operator view](uamc_operator/README.md) shows the course and run. Find
the operating scenarios and acceptance criteria in the [design overview](../../docs/design/README.md).

## Increment 3 packages (partial)

Increment 3 (Intermediate Heat) added four packages and extended several. It is
**partial**: stages S, A and B are done in simulation and replay (stage B: white
marks, the 2-D detector node, the camera observation node, the dataset generator and
the Kaggle training script; the [verified detector hold-out](../../docs/wiki/2026-12-13-verified-detector-training.md) meets its provisional targets; closed-loop detection remains open); the junction,
roundabout, parking and end-to-end Intermediate run (T9–T12) are built in sim with open items, and the car checks are not built. None of it is
physical evidence. See the
[plan](../../docs/development/plans/2026-12-10-increment-03-intermediate-heat.md).

| Package | Role | Sim only? |
| --- | --- | --- |
| [`uamc_course`](uamc_course/README.md) | ROS-free course model, route planning and reference builder; the one reader of the GraphML and overlay. | No |
| [`uamc_task`](uamc_task/README.md) | ROS-free task definitions and the registry read by mission and authority. | No |
| [`uamc_localization`](uamc_localization/README.md) | `course_matcher`: route progress and `map` to `odom`. | No (a sim check drives it with truth-observer landmarks) |
| [`uamc_sim_guard`](uamc_sim_guard/README.md) | The one refusal for sim-only nodes outside a Simulation session. | Guards sim-only nodes |

New run and check commands: `practice.launch.py course:=intermediate
obstacle:=absent`, `./scripts/test-sim.sh course` and `localize`
(`--odom-error car_like`), `signal`, `roundabout`, `parking` and `intermediate`, and `./scripts/test-replay.sh --course`; see the
[testing guide](../../docs/guides/testing.md). Build notes:

- Build the workspace sequentially on a 5 GB machine (`MAKEFLAGS=-j2`,
  `--executor sequential`), as `test-ros.sh` does.
- An edit to `uamc_interfaces` rebuilds nearly everything; see
  [Changing `uamc_interfaces`](../../docs/guides/testing.md#changing-uamc_interfaces).
- `uamc_operator` builds with `QT_NO_KEYWORDS` because
  `SignalObservation.signals` collides with Qt's `signals` macro.
- Tests that start nodes run on an isolated ROS domain picked per run; see
  [ROS test domains and parallel runs](../../docs/guides/testing.md#ros-test-domains-and-parallel-runs).

Build the [Dinoco ESP32 sensor firmware](uamc_firmware/README.md) separately
with Arduino IDE for physical commissioning. Follow the
[physical verification gates](../../docs/design/verification-validation.md#evidence-by-environment)
before enabling actuation.

[jazzy-debs]: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
[testing-guide]: ../../docs/guides/testing.md
[archived-checks]: ../../docs/archive/scorer-regression.md
