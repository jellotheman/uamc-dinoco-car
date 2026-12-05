# ROS 2 workspace

The qualification practice workspace targets ROS 2 Jazzy, Gazebo Harmonic and
C++17. Build from `ros2_ws` on Ubuntu 24.04 after sourcing Jazzy.

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

For a workspace previously built with `uamc_practice`, use fresh colcon build
and install directories. Source the new setup from a fresh shell to use the
current package index.

Use [practice bringup](uamc_bringup/README.md) for the live launch and replay.
The [simulator](uamc_sim/README.md) owns the provisional vehicle and scene.
The practice graph combines [perception](uamc_perception/README.md),
[mission](uamc_mission/README.md), in-process [tracking](uamc_tracking/README.md),
and independent [motion authority](uamc_authority/README.md) through the
typed [ROS interfaces](uamc_interfaces/README.md).
The [assessment library](uamc_assessment/README.md) computes swept stopping coverage.
The [operator view](uamc_operator/README.md) shows the course and run. Find
the operating scenarios and acceptance criteria in the [design overview](../../docs/design/README.md).

Build the [Dinoco ESP32 sensor firmware](uamc_firmware/README.md) separately
with Arduino IDE for physical commissioning.
