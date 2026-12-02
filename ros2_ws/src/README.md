# ROS 2 workspace

The qualification practice workspace targets ROS 2 Jazzy, Gazebo Harmonic and
C++17. Build from `ros2_ws` on Ubuntu 24.04 after sourcing Jazzy.

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Use [practice bringup](uamc_bringup/README.md) for the live launch and replay.
The [simulator](uamc_sim/README.md) owns the provisional vehicle and scene.
The [practice graph](uamc_practice/README.md) uses the typed [ROS interfaces](uamc_interfaces/README.md).
The [assessment library](uamc_assessment/README.md) computes swept stopping coverage.
The [operator view](uamc_operator/README.md) shows the course and run. Find
the operating scenarios and acceptance criteria in the [rewrite index](../../docs/rewrite/README.md).
