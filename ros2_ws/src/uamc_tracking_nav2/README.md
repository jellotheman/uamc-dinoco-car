# Nav2 controller host

`uamc_tracking_nav2` hosts any `nav2_core::Controller` plugin behind the
[tracker seam](../uamc_tracking/README.md). It provides the tracker class
`uamc_tracking_nav2/Nav2ControllerTracker`; the
[practice mission](../uamc_mission/README.md) loads it by class name, like any
tracker, and does not know it is Nav2. The Regulated Pure Pursuit (RPP)
controller is the first one. Another controller is a new entry in
`uamc_bringup/config/trackers.yaml`, not new code. The launch selects it with
`tracker:=rpp` (lane) and `bypass_tracker:=rpp` (Basic bypass); the default is
pure pursuit, and nothing here has run on the car. See
[Trackers](../uamc_bringup/README.md#trackers).

## What the host does

- **Frame.** `reference_frame()` is `Odom`: it takes a path in `odom` and the
  state in `odom`, which mission produces with its reference adapter.
- **Two ROS nodes, one thread of its own.** A `rclcpp_lifecycle::LifecycleNode`
  `/tracker/<name>` (the plugin's `parent`: RPP reads its parameters and
  creates its publishers on it) and an in-process `nav2_costmap_2d::Costmap2DROS`
  `/tracker/<name>_costmap` with no layers: RPP dereferences its costmap
  unconditionally and throws if the robot is outside it, so it needs a live
  costmap around the robot but not obstacles. Both are spun on one executor
  thread owned by the host, as `controller_server` does. `<name>` is
  `TrackerConfig::name`: mission runs two instances, `lane` (`/tracker/lane`,
  `/tracker/lane_costmap`) and `bypass` (`/tracker/bypass`,
  `/tracker/bypass_costmap`, Basic only), so they cannot collide. A host named
  `tracker` gets the costmap `/tracker/tracker_costmap`. The costmap is empty
  unless the host parameter `costmap_mirror_topic` names an `OccupancyGrid`
  topic. It is then one `StaticLayer` copy of that grid. Route tasks set it to
  `/local_costmap/costmap` for the RPP lane tracker, with
  `use_collision_detection: true` (B7). A collision is reported as
  `ControllerError` ("... detected collision ahead!"). It is not A5's
  (`/local_costmap/local_costmap`). The
  host is not Nav2's `controller_server`: it runs in the mission process and
  mission, not a Nav2 action, chooses when to track.
- **Start-up never waits.** The costmap needs `odom -> base_link` to activate.
  The host activates it from its own thread once that transform exists and
  answers `PoseUnavailable` ("tracker costmap not ready") until then.
- **Speed.** Mission chooses speed. The host gives the plugin the setpoint
  floored at `min_tracking_speed` through `setSpeedLimit`, so RPP's speed is
  never zero, and reads only the curvature `omega / v`. RPP computes
  `omega = v * curvature`, so every speed regulation cancels out of steering.
- **One conversion.** `steering_from_twist` (`nav2_controller_tracker.cpp`)
  is the only place that turns a Twist into steering:
  `delta = atan(L * omega / v)`, clamped to +-`max_steering`, with `saturated`
  set when the clamp acted. A speed that is not positive and finite, or a
  non-finite yaw rate, is a `ControllerError`.
- **Cannot track.** A reverse reference is `Unsupported`; empty or non-finite
  poses are `NoReference`; a reference older than `max_reference_age_s` is
  `StaleReference`. Distrusted odometry (`odometry_trusted == false`), a
  non-finite state, an `odom -> base_link` transform older than
  `max_reference_age_s` (the session's `sensor_timeout_s`) at `state.stamp_ns`, or a plugin TF error is
  `PoseUnavailable` and never a steering angle. Any other plugin exception is
  `ControllerError` with its message.
- **Pose.** The plugin gets the pose and twist from the `TrackerState` but
  transforms the path into `base_link` with the latest `odom -> base_link` in
  the costmap's TF buffer (the pose is stamped zero, so the call never waits for
  a transform at a future time). In the simulator they are the same source.
- **No end.** A goal checker that never reports the goal reached is passed to
  the plugin: mission owns completion, and a controller reaching the end of its
  path must not end tracking.
- **Threads.** `track()` is called by one thread at a time (mission's lane
  callback and timer share one mutually exclusive group). The plugin locks its
  own parameters and the costmap while computing, so the host's executor thread
  (updating the costmap, serving parameters) never races it.

## Parameters

`TrackerConfig` carries the wheelbase, `max_steering`, the lookahead and the
reference age (which is also the odometry timeout), and one more field, `parameters_file`: a ROS 2 parameters file
for the host's two nodes. Mission takes it from its parameter
`tracker_parameters_file`. The host builds both nodes with only that file as
arguments (`use_global_arguments(false)`), so the process's own command line
never reaches them. The file has a section per node:

```yaml
/tracker/lane:                      # the host node, /tracker/<TrackerConfig::name>
  ros__parameters:
    controller_class: nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
    controller_name: FollowPath     # the plugin's parameter prefix
    controller_frequency: 33.3      # the plugin reads it from its parent node
    min_tracking_speed: 0.05        # m/s
    use_sim_time: true
    FollowPath:                     # the plugin's own parameters, `FollowPath.<name>`
      use_rotate_to_heading: false
      ...
/tracker/lane_costmap:              # the empty costmap
  ros__parameters:
    global_frame: odom
    robot_base_frame: base_link
    rolling_window: true
    width: 3
    height: 3
    resolution: 0.1
    footprint: "[[-0.1,-0.125],[0.3,-0.125],[0.3,0.125],[-0.1,0.125]]"
```

- `<controller_name>.lookahead_dist` is set from `TrackerConfig::lookahead_m`
  whatever the file says (`trackers.yaml` rejects it), so a second instance (the
  Basic bypass, 0.35 m) differs by configuration only.
- The odometry timeout is `TrackerConfig::max_reference_age_s`, the session's
  `sensor_timeout_s`; a file has no `odometry_timeout_s` and `trackers.yaml`
  rejects one.
- The host sets the costmap's `plugins` to none (or, with `costmap_mirror_topic`, to the one
  mirror layer); a ROS parameters file cannot hold an empty list.
- `use_sim_time` must be in the file for both nodes when the session runs on
  simulated time; the nodes do not inherit it from mission.
- `uamc_bringup/config/trackers.yaml` holds the entries in a shape a launch turns
  into this file (`uamc_bringup.tracker_params.write_parameters_file`). The RPP
  values are the A6-sim plan's table, pinned by
  `uamc_bringup/test/test_trackers_config.py`, which also runs the host on the
  generated file and compares the parameters it ends up with.

A second instance, or another controller, is a new file with another
`TrackerConfig::name`, `controller_name` or `controller_class`. The launch writes
one file per selected host instance from the `trackers.yaml` entry,
`tracker_lane.yaml` and `tracker_bypass.yaml`, into the session's evidence
directory (`bypass_tracker_parameters_file` is the second mission parameter).
The costmap footprint in `trackers.yaml` is a literal copy of the sim profile's
outline, not read from the profile.

## Shutdown

The costmap is a Nav2 lifecycle node, and `nav2_costmap_2d` 1.3.14 segfaults at
exit when its standalone node is destroyed after `rclcpp::shutdown()` (see the
[bringup README](../uamc_bringup/README.md#local-costmap)). The host does not
reproduce it: 10 of 10 SIGINTs to a `practice_mission` process hosting the
costmap, and 8 of 8 to `tracker_probe --hold`, exit 0, so no mitigation (core dumps
off, leaking the node) is needed. Two details matter. The plugin's library must
outlive the host node (the plugin creates lifecycle publishers whose code lives
there), so the loader is destroyed last; the other order segfaulted in
`~LifecycleNodeInterfaceImpl` 6 of 6 times. And a SIGINT has already deactivated
and cleaned up the costmap through Nav2's pre-shutdown hook, so the host checks
the state before each transition. `test_host_process.py` keeps watching the exit
status.

## Tests

- `nav2_host_test` (isolated ROS domain): the tracker contract suite of
  `uamc_tracking` against the host, the arc conversion, the clamp, a zero
  setpoint, no rotate in place, the endless goal checker, distrusted and stale
  odometry, non-finite input, a second instance name, an unknown class, teardown
  and the not-ready start. It uses the installed RPP plugin, a real in-process
  costmap and a synthetic `odom -> base_link`.
- `nav2_host_process_test` (isolated ROS domain): `tracker_probe` in a child process
  (`PR_SET_PDEATHSIG`): 100 cycles, the effective RPP parameters against the plan
  table, and the exit status after SIGINT.
- Mission with the host runs in `uamc_mission` (`mission_nav2_host_test`, including a Basic mission with both instances selected). The bypass
  through the seam is `bypass_tracking_test`: RPP at 0.35 m is
  within 0.02 rad of pure pursuit on the bypass points, and the two instances
  run as separate nodes. `trackers_config_test` (bringup) pins
  `trackers.yaml`. Every one of these runs on an ROS domain the isolated test runner
  picks per run (see the testing guide).

`tracker_probe PARAMS_FILE [--lookahead M] [--cycles N] [--dump] [--hold]` is
the child process those tests use.

Neither the simulator nor these tests show anything about the car: the host's
steering has not met wheel slip, a tilted scan plane or a real `odom`.
