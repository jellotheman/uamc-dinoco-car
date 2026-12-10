# Lane reference tracking

`uamc_tracking` holds the tracker seam: the interface the
[practice mission](../uamc_mission/README.md) steers through, and its
baseline implementation. It has no `rclcpp` dependency; `pluginlib` is the
only ROS package it uses.

## The seam

`uamc/Tracker` (`tracker.hpp`) takes a `ReferencePath` (stamped list of 2D
poses with an `id` and a `Direction`), a speed setpoint in m/s and a
`TrackerState` (pose, twist, stamp and an `odometry_trusted` flag) and returns
a `TrackResult`: either a `Steering` (rad, positive left, already clamped,
with its curvature in 1/m and a `saturated` flag) or a `CannotTrack` with a
`TrackFailure` and a reason. A tracker declares the `ReferenceFrame` it wants
(`Body`, the rear-axle frame, or `Odom`) and judges reference age as
`state.stamp_ns - reference.stamp_ns` against
`TrackerConfig::max_reference_age_s`. A reverse reference is refused, not
driven forwards. Mission chooses speed and holds; a tracker supplies steering
only.

`load_tracker(class_name, config)` loads an implementation by its pluginlib
class name (`uamc_tracking/PurePursuitTracker`) and throws a
`std::runtime_error` that names the unknown class and the known ones. The
mission parameters `tracker` (lane following) and `bypass_tracker` (the Basic
bypass, a selection of its own) carry the class names; each gets its own
instance (`TrackerConfig::name` is `lane` or `bypass`).
`TrackerConfig::parameters_file` is a ROS parameters file for a tracker that is
made of ROS nodes; mission passes its parameters `tracker_parameters_file` and
`bypass_tracker_parameters_file`. Pure pursuit ignores it. The launch picks the
classes from `uamc_bringup/config/trackers.yaml`
([Trackers](../uamc_bringup/README.md#trackers)). The [Nav2 host](../uamc_tracking_nav2/README.md) is the
second implementation.

## Pure pursuit

`PurePursuitTracker` wraps the header-only `lane_steering` unchanged: it
takes forward-ordered body-frame points in rear-axle coordinates and returns
a bounded steering angle for the configured lookahead. It is the baseline
(0.60 m lookahead in lane following, 0.35 m in the Basic bypass).

The `lane_steering` template remains exported as the CMake target
`uamc_tracking::lane_steering`; callers use `uamc_tracking::tracker_loader`.

The contract suite lives in the header
`uamc_tracking/testing/tracker_contract.hpp`; every implementation's tests
include it and add a `TrackerCase` (a name and a factory).

Run the deterministic fixtures (the contract suite, equivalence with direct
`lane_steering` calls and the loader) from the built [workspace](../README.md)
with `colcon test --packages-select uamc_tracking`.
