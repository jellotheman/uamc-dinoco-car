# Nav2 Jazzy 1.3.14 controller research

Researched on 2026-12-09 for A6-sim against the upstream `navigation2` tag
`1.3.14` (commit `58e4019`) and the Jazzy apt packages. File and line
references are relative to that tag. Legend: [SRC] confirmed in the 1.3.14
source, [DOC] docs or README only, [INF] inference.

A6-sim used this to host RPP in-process in mission with an empty costmap
(`uamc_tracking_nav2`), not `controller_server`. The decisions and their
reasons are in the
[A6-sim decisions page](../wiki/2026-12-09-a6-sim-rpp-decisions.md). This
page keeps the wider facts for later work: `controller_server` and
`FollowPath`, goal and progress checkers, lifecycle and bond, MPPI and the
Smac planners. Recheck against the installed version before relying on a
line number. At the time of research the Nav2 controller packages were not
installed; A6-sim installed `ros-jazzy-nav2-controller` and
`ros-jazzy-nav2-regulated-pure-pursuit-controller` (section 6).

## 1. RPP parameters (defaults from nav2_regulated_pure_pursuit_controller/src/parameter_handler.cpp:36-110) [SRC]
desired_linear_vel 0.5; lookahead_dist 0.6; min_lookahead_dist 0.3; max_lookahead_dist 0.9; lookahead_time 1.5;
rotate_to_heading_angular_vel 1.8; transform_tolerance 0.1; use_velocity_scaled_lookahead_dist false;
min_approach_linear_velocity 0.05; approach_velocity_scaling_dist 0.6 (README example says 1.0; code is 0.6);
max_allowed_time_to_collision_up_to_carrot 1.0; use_regulated_linear_velocity_scaling true;
use_cost_regulated_linear_velocity_scaling TRUE (README example shows false; code default true);
cost_scaling_dist 0.6; cost_scaling_gain 1.0; inflation_cost_scaling_factor 3.0 (must equal costmap inflation factor; our A5 uses 8.0);
regulated_linear_scaling_min_radius 0.90; regulated_linear_scaling_min_speed 0.25;
use_fixed_curvature_lookahead false; curvature_lookahead_dist 0.6; use_rotate_to_heading TRUE; rotate_to_heading_min_angle 0.785;
max_angular_accel 3.2; use_cancel_deceleration false; cancel_deceleration 3.2; allow_reversing false;
max_robot_pose_search_dist = costmap_size_x/2; interpolate_curvature_after_goal false (needs fixed curvature lookahead);
use_collision_detection true; stateful true.
NOT in 1.3.14 (appear in rolling docs only): min_distance_to_obstacle, use_dynamic_window, allow_obstacle_checking_beyond_goal, max_linear_vel/accel. Don't copy rolling YAML. Jazzy doc URL for the config page 404'd via WebFetch; Context7 serves rolling docs.

Ackermann-relevant:
- use_rotate_to_heading: must be false. Default true; shouldRotateToGoalHeading/ToPath return false only if false (regulated_pure_pursuit_controller.cpp:305-338). If true it commands linear 0, angular +-1.8 (rotateToHeading :340) = rotate in place, impossible for the car.
- allow_reversing false (keep). Docs: cannot combine with rotate_to_heading [DOC].
- NO minimum turning radius / steering limit / wheelbase anywhere in RPP [SRC; grep]. Output is Twist: angular = linear * curvature (:271), curvature = 2*y/d^2 of the carrot (:148-162). regulated_linear_scaling_min_radius only SLOWS: v *= r/min_r when r<min_r (regulation_functions.hpp:42-51). So command radius can be < 0.41 m; the Twist->steering adapter must clamp to +-0.5 rad (and decide what to do with omega/v when v is small).
- Speed floor: linear = max(min(cost,curv), regulated_linear_scaling_min_speed) (:472-474) then approach scaling then clamp to [0, desired_linear_vel] (:482). With desired 0.24 and min_speed default 0.25 the floor is harmlessly clamped, but set min_speed <= desired (e.g. 0.10) so curvature regulation has any effect.
- use_regulated_linear_velocity_scaling: curvature slowdown (above). use_cost_regulated...: uses cost at robot pose (costmap needs inflation layer; needs inflation_cost_scaling_factor to match). Set false initially.
- Lookahead: fixed by default (lookahead_dist); velocity-scaled = clamp(|v_odom|*lookahead_time, min, max) (:133-146). With a 0.35-1.0 m lane path use fixed ~0.4-0.6 so the carrot exists; if no path point is >= lookahead, the LAST path point is used (:407-433), no interpolation unless interpolate_curvature_after_goal.
- use_fixed_curvature_lookahead/curvature_lookahead_dist: separate point for regulation curvature only (:216-223).
- use_interpolation: does not exist in 1.3.14 [SRC grep]. Carrot is interpolated on the segment by circleSegmentIntersection (:361-453).
- max_robot_pose_search_dist: bounds the closest-pose search by integrated path length (path_handler.cpp:67-79). Irrelevant for ~1 m paths.
- transform_tolerance: tf tolerance in PathHandler::transformPose (path_handler.cpp:142). controller_server's own costmap tolerance is separate.
- use_collision_detection: if true, throws nav2_core::NoValidControl when the footprint at robot pose or along the projected arc (up to max_allowed_time_to_collision_up_to_carrot, capped at carrot distance) hits cost>=LETHAL (collision_checker.cpp:48-153). Off-costmap queries return false with a throttled warn (:134-141).
  IMPORTANT: even with collision detection off, costAtPose() is called every cycle (:250) and THROWS ControllerException if the robot pose is outside the costmap (collision_checker.cpp:160-168). So RPP always needs a live Costmap2DROS covering the robot.

### Path-end / approach slowdown (critical)
regulation_functions.hpp:93-134: remaining = calculate_path_length(transformed_path); if remaining < approach_velocity_scaling_dist, scale = hypot(last pose in base frame)/approach_velocity_scaling_dist; approach_vel = v*scale floored at min_approach_linear_velocity; result min(v, approach_vel).
- Applied only in the non-rotate branch via applyConstraints (:477). Per-cycle, stateless, based on the transformed (pruned) path length.
- For our ~1 m path: scaling is INACTIVE while the transformed path length >= approach_velocity_scaling_dist (default 0.6), i.e. normally at 1.0 m. But the lane path ranges 0.35-1.0 m; any path shorter than 0.6 m would be slowed proportional to its end distance (0.35 m end -> 0.58*v, floor 0.05). Parameter handler only warns when approach dist > costmap_x/2 (parameter_handler.cpp:127-131 "permanent slowdown").
- Pruning: global plan is pruned to the closest pose each cycle, so a path not re-sent shortens as the car advances; with the re-sent receding path this stays ~constant.
- Mitigation [INF, follows from the formula]: set approach_velocity_scaling_dist to a tiny value (e.g. 0.05, must be >0: it is a divisor) or set min_approach_linear_velocity >= desired_linear_vel (then approach_vel >= v and min() returns v). Either disables the feature. Do not rely on defaults.
- Note the path end is NOT a goal for lane following; also keep goal checker from triggering (below).

## 2. Hosting
RPP configure() signature (nav2_core/include/nav2_core/controller.hpp:60-90; rpp.cpp:39-81) [SRC]:
  configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name, std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
- parent must be a rclcpp_lifecycle::LifecycleNode held by shared_ptr (ParameterHandler takes LifecycleNode::SharedPtr; node->get_parameter, add_on_set_parameters_callback, lifecycle publishers). Plugin parameters are declared on that node as "<name>.<param>". It also reads "controller_frequency" from the parent (:72), silently keeps 20.0 if undeclared.
- costmap_ros is dereferenced unconditionally (:51 getCostmap, :59 size, PathHandler, CollisionChecker). No null/no-costmap option [SRC]. A Costmap2DROS must live IN-PROCESS; it cannot be the separate-process A5 node. (nav2_costmap_2d has CostmapSubscriber/Costmap2DClient in nav2_costmap_2d_client, but those give Costmap2D, not Costmap2DROS, so RPP can't use them.)
- RPP also needs a nav2_core::GoalChecker* (non-null; computeVelocityCommands:177 calls getTolerances). A trivial custom GoalChecker or nav2_controller's SimpleGoalChecker/PositionGoalChecker works.
- Publishes (relative to parent node): received_global_plan, lookahead_point, curvature_lookahead_point, is_rotating_to_heading, lookahead_collision_arc. Must call activate()/deactivate()/cleanup() on the plugin.
- Load via pluginlib::ClassLoader<nav2_core::Controller>("nav2_core","nav2_core::Controller"), type "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController" (as controller_server.cpp:45,199-208; plugin xml nav2_regulated_pure_pursuit_controller.xml). Calls: setPlan(path), computeVelocityCommands(pose_in_costmap_global_frame, current_twist, goal_checker) -> TwistStamped; throws NoValidControl/InvalidPath/ControllerTFError.
- So a custom node can host it WITHOUT controller_server, but it must (a) be a LifecycleNode, (b) create, configure(), activate() and spin its own Costmap2DROS (controller_server does this on a NodeThread, controller_server.cpp:135-137,267), (c) supply current twist, robot pose (costmap_ros->getRobotPose) and goal checker itself.
- Costmap without obstacles is possible: set Costmap2DROS 'plugins' to an empty string array (blank costmap, collision detection becomes a no-op but RPP still wants the robot inside the window). [INF; empty-array param typing not tested]
- Embedded costmap in controller_server: constructs Costmap2DROS("local_costmap", ns, "local_costmap") (controller_server.cpp:71-73). In root namespace this is node /local_costmap/local_costmap, i.e. the SAME fully qualified name as A5's standalone node (practice.launch.py:264, local_costmap.py NODE_NAME/NAMESPACE). Both cannot run. Options: replace A5's node with controller_server (params nested as nav2 does: `local_costmap: local_costmap: ros__parameters`, [INF]) or run controller_server in another namespace (second costmap, duplicate /scan subscription; cells are tiny: 3x3 m @0.05 = 3600 cells, so RAM is not the issue but duplication is).

## 3. controller_server + FollowPath
- Action name "follow_path" (relative; controller_server.cpp:241-247), nav2_msgs/action/FollowPath: goal {nav_msgs/Path path, string controller_id, string goal_checker_id, string progress_checker_id}; result {std_msgs/Empty result, uint16 error_code, string error_msg} with codes UNKNOWN=100, INVALID_CONTROLLER=101, TF_ERROR=102, INVALID_PATH=103, PATIENCE_EXCEEDED=104, FAILED_TO_MAKE_PROGRESS=105, NO_VALID_CONTROL=106, CONTROLLER_TIMED_OUT=107; feedback {float32 distance_to_goal, speed} [SRC nav2_msgs/action/FollowPath.action]. Empty ids work if exactly one plugin of each kind is loaded (findXId, :367-459).
- Preemption: SimpleActionServer keeps one pending slot; a new goal while one runs replaces any older pending goal (nav2_util simple_action_server.hpp:197-222). Loop calls updateGlobalPath() each cycle: accept_pending_goal() and setPlannerPath() (controller_server.cpp:724-768), so re-sending at camera rate works, effective path update at <= controller_frequency. Per-goal cost: action handshake (goal+result+feedback traffic). On preempt: controller->setPlan (resets RPP has_reached_xy_tolerance_), goal checker reset, progress checker NOT reset unless the progress-checker id changed (:751-758). Old goal is terminated as preempted.
- controller_frequency default 20 Hz (:52); WallRate loop.
- Goal checker: after each updateGlobalPath, isGoalReached() compares robot pose to path.back() transformed to global frame (:801-824). SimpleGoalChecker defaults xy 0.25, yaw 0.25, stateful true (simple_goal_checker.cpp:55-93): with a lane path whose end is ~0.35-1 m ahead it normally isn't reached, but if the end is within 0.25 m AND yaw within 0.25 rad the action SUCCEEDS and zero velocity is published (:536-539,619). Mitigation: nav2_controller::PositionGoalChecker with tiny xy_goal_tolerance (plugins.xml:22-26) or huge yaw tolerance; keep paths >0.3 m. [INF] Path end orientation only matters for the goal checker (and rotate-to-heading), RPP otherwise uses positions only [SRC].
- Progress checker: SimpleProgressChecker aborts with FAILED_TO_MAKE_PROGRESS if the robot moved < required_movement_radius (0.5) in movement_time_allowance (10 s) (simple_progress_checker.cpp:55-70, controller_server.cpp:654-658). A hold/stop by motion_authority >10 s aborts the goal. Option: configure no progress checker: when progress_checker_plugins resolves to zero checkers and the goal id is empty, progress checking is bypassed (:423-436) [SRC; empty-array param typing untested]. Else raise movement_time_allowance, and re-sending goals does not reset it.
- Other failure modes: costmap must be current within costmap_update_timeout (0.30 s) else ControllerTimedOut abort (:524-532) (isCurrent depends on obstacle-layer observations arriving, i.e. /scan stalls abort control); NoValidControl (collision) aborts unless failure_tolerance > 0 (default 0.0) in which case zero cmd + abort after tolerance (:675-694); empty path -> InvalidPath (:630); robot pose TF failure -> TF_ERROR. Every abort publishes zero cmd_vel then terminates the action (client must resend).
- Path frame: the plan is NOT transformed upfront. Each cycle RPP transforms robot pose (costmap global frame, odom) into path.header.frame_id, picks nearest pose, then transforms the near poses into base_link (path_handler.cpp:48-129) using tf. A path in base_link is therefore treated as fixed in the moving base_link frame (identity if the path frame equals base frame, :136-139): it works frame-wise but ignores camera latency and motion since capture [INF]. Best: publish the path in odom, stamped at capture. Poses beyond costmap_max_extent (half of the larger window, 1.5 m here) from the robot are dropped.
- Odometry: OdomSubscriber default topic "odom", param odom_topic (nav_2d_utils odom_subscriber.hpp:62-77); we would set /odometry/filtered. Only twist.twist.linear/angular used.
- Output: vel_publisher_ = nav2_util::TwistPublisher(node, "cmd_vel", 1) (controller_server.cpp:227), relative name "cmd_vel". Param enable_stamped_cmd_vel DEFAULT FALSE (nav2_util/twist_publisher.hpp:62-66): publishes geometry_msgs/Twist; true -> TwistStamped. Publishes only if the publisher is active AND has >=1 subscriber (:771-777). Controller's computed TwistStamped has frame base_link.
- speed limit: subscribes nav2_msgs/msg/SpeedLimit on param speed_limit_topic (default "speed_limit", QoS 10) (:63,254-257); calls plugin setSpeedLimit, which rewrites desired_linear_vel (absolute m/s or percentage) (rpp.cpp:492-510). NO_SPEED_LIMIT (0.0) restores base.
- Lifecycle node: configure builds goal/progress/controller plugins, embedded costmap, odom sub, action server; activate creates the bond. Default controller_plugins ["FollowPath"] type is dwb_core::DWBLocalPlanner (not installed), so params must set FollowPath.plugin.

## 4. Ackermann output
- Nav2 1.3.14 has NO Twist->Ackermann adapter [SRC: grep for ackermann/steering/wheelbase across tree only hits MPPI AckermannMotionModel (outputs Twist with min_turning_r constraint, mppi README:75-78), SmacPlannerLattice/Hybrid, nav2_graceful_controller control law, README mentions]. RPP README states it's suitable for ackermann (README:9) and recommends use_rotate_to_heading off [DOC].
- Conversion is our code: delta = atan(L*omega/v) (L=0.232), clamp |delta|<=0.5 rad; handle v~0 (RPP only emits v=0 with omega=0 in non-rotate branch except via cancel).
- Apt Jazzy options: ros-jazzy-ackermann-steering-controller (ros2_controllers; consumes TwistStamped reference inside ros2_control, requires hardware_interface; not a standalone adapter), ros-jazzy-ackermann-msgs, ros-jazzy-ackermann-nlmpc (separate MPC). No maintained standalone Twist->AckermannDrive converter in apt for Jazzy found by apt-cache search.

## 5. Lifecycle / bond
- nav2_util::LifecycleNode (base of controller_server and Costmap2DROS): param `autostart_node` (default false) makes the node configure+activate itself from a timer (nav2_util/src/lifecycle_node.cpp:45-50, 88-100); A5 already uses it. So controller_server can run with no lifecycle manager. [SRC]
- Bond: createBond() on activate (controller_server.cpp:284) with bond_heartbeat_period 0.1 (lifecycle_node.cpp:42,71-84); server side disables its own heartbeat timeout (:36-39), so with no manager nothing kills it. A5's standalone costmap shows this works in practice.
- nav2_lifecycle_manager (installed): params node_names, autostart (false), bond_timeout 4.0, attempt_respawn_reconnection true (lifecycle_manager.cpp:42-61). On bond loss it deactivates/cleans all managed nodes and (if configured) reconnects. Not needed for a single autostarted node.
- If controller_server runs alone without autostart_node or manager it stays unconfigured and /follow_path doesn't exist.
- Shutdown crash: controller_server owns a Costmap2DROS member and its thread (controller_server.hpp / :76-82), so it would run the same ~Costmap2DROS path as the A5 SIGSEGV; whether it crashes identically is UNTESTED [INF]. Reuse local_costmap.NO_CORE_DUMP_PREFIX.

## 6. Install (apt-get install -s, no root needed for simulation)
`sudo apt install ros-jazzy-nav2-controller ros-jazzy-nav2-regulated-pure-pursuit-controller` -> 7 new packages, 0 upgrades:
ros-jazzy-behaviortree-cpp 4.11.0 (3.2 MB inst), ros-jazzy-nav-2d-msgs, ros-jazzy-nav-2d-utils, ros-jazzy-nav2-behavior-tree (14 MB inst; pulled via nav2_core depends), ros-jazzy-nav2-core, ros-jazzy-nav2-controller (1.7 MB), ros-jazzy-nav2-regulated-pure-pursuit-controller (0.4 MB). All 1.3.14 except behaviortree.
- SimpleGoalChecker, StoppedGoalChecker, PositionGoalChecker, SimpleProgressChecker, PoseProgressChecker are all in nav2_controller (nav2_controller/plugins.xml). Lifecycle manager, nav2_msgs, nav2_util, nav2_costmap_2d already installed.
- Hosting RPP in a custom node needs only nav2_core + RPP (+ nav2_controller only if using its checkers), but nav2_core pulls nav2_behavior_tree/BT.CPP anyway.
- Custom-node build deps: nav2_core, nav2_costmap_2d, pluginlib, rclcpp_lifecycle, tf2_ros (headers installed except nav2_core).

## 7. Other
- MPPI (nav2_mppi_controller): Ackermann motion model with min_turning_r, still outputs Twist; heavier CPU (sampling). Smac Hybrid/Lattice planners: kinematically feasible Ackermann paths. nav2_graceful_controller: steering-angle-style control law, Twist output. nav2_rotation_shim: not useful (rotates in place). nav2_velocity_smoother README says applicable to Ackermann "with some interpretations of Twist".
- GitHub: issue #4757 (RPP + Ackermann skips reverse maneuvers: closest-pose search matched later path segments; fixed by PR #5446 merged Dec 2025, i.e. after the 1.3.14 tag [state from web page, not in tag]). Not relevant to a forward-only short lane path.
- RPP docs/README: "Recommended on for all robot types except ackermann" for use_rotate_to_heading.
