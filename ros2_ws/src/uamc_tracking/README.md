# Lane reference tracking

The C++17 lane-steering interface takes forward-ordered reference points
in rear-axle coordinates and returns a bounded steering angle in radians
when a target is available. The caller supplies the position accessor,
wheelbase, lookahead and steering limit and checks the reference freshness.

The [practice mission](../uamc_mission/README.md) calls the ROS-free tracker
in process through the exported CMake target
`uamc_tracking::lane_steering`. Run its deterministic fixtures from the
built [workspace](../README.md) with `colcon test --packages-select uamc_tracking`.
