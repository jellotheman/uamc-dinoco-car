# Course matcher (`uamc_localization`)

Route-relative localization for course tasks (Increment 3, T5,
[D3 and D12](../../../docs/wiki/2026-12-10-increment-03-decisions.md)). It estimates where the car is
on the course's reference route and publishes it; it makes **no behaviour decisions** (the
behaviour layer reads the result). It runs the same in simulation and on the car.

| Part | What it is |
| --- | --- |
| `route_localizer.hpp` (`RouteLocalizer`, ROS-free) | The estimator. State is `s` along the route's **one arc-length parameterisation** (T2's `uamc_course::ArcLengthPath`, never a second copy) plus the sideways offset `d` and heading error `psi` where they are measured. A `LandmarkIndex` places every overlay stop line, crosswalk, sign and bay on each pass of its edge. |
| `course_matcher` (node) | Odometry in, landmark events in, `RouteProgress` and `map` to `odom` out. |

It lives in its own package, not in `uamc_course` (data and planning only, no estimation) and not
in `uamc_mission` (which does not estimate position); its dependencies are the course library and
the interface messages.

## Estimator

- **Start (D12).** Initialised from a declared start pose (overlay `starts`, chosen by the task
  definition's `start_id`, see [uamc_task](../uamc_task/README.md)): the first pass of the route
  within 0.15 m and 0.6 rad of it, else the start is refused and the status stays UNINITIALISED
  with the reason. The car is placed by hand.
- **Prediction.** `s` advances by the signed distance odometry says the rear axle moved. While
  `d` and `psi` are valid (briefly after the declared start or a landmark that measures them) the
  advance follows the path projection; otherwise the car is assumed to be in its lane. Heading
  drift of the odometry therefore does not leak into `s`; only its distance scale does.
- **Snaps.** A `LandmarkEvent` with a known overlay position corrects `s` by a Kalman gain from
  the uncertainty (starts at 5 cm, grows 5 % of the distance since the last correction) and the
  event's `ahead_variance_m2`. It is measured **at the event's stamp** (odometry history), so
  latency does not matter. `EVENT_CROSSED` fixes the rear axle on the landmark; `EVENT_OBSERVED`
  uses `ahead_m`. Positions come from the overlay (edge and offset, bays by projection), never
  from the event, so a camera detector snaps the same way as the truth observer. A route that
  drives an edge twice uses the pass nearest the estimate. A line across the lane (stop line,
  crosswalk, finish) also gives `d` and `psi` from `lateral_m` and `yaw_rad`; they stay valid for
  1 m of travel. Corrections are applied at once (D3's spread over 0.3 to 0.5 m is not done: the
  tracker does not read `s`, and a heading or offset change is small for a line; open item).
  A landmark is placed by `uamc_course` (`landmarks()` and `ArcLengthPath::s_of_edge_offset`, every pass); the one nearest the estimate is used.
- **Start at Arm.** The run starts, and `map` to `odom` is initialised from the declared start, when
  `/authority/status` shows a new armed run (a new `identity.arm_id`); a second run in the same session
  starts again, and odometry before Arm is not counted. `start_on_arm:=false` starts at the first odometry
  sample instead, for the sim checks that have no authority (`localize_sim.launch.py`).
- **Jump gate.** A snap whose innovation exceeds `clamp(4 sqrt(P + R), 0.30, 1.5)` m is rejected
  and recorded (`records()`, `RouteProgress.snaps_rejected`, `reason`). Events that cannot be used
  (unknown landmark, not on this route, invalid, frozen) are ignored with a recorded reason, not
  rejected.
- **Status.** ACQUIRING from the start until the first accepted snap; LOCALISED; DEAD_RECKONING
  after 10 m of travel without an accepted snap; LOST when the first snap is rejected, or three
  in a row are (an accepted snap clears it). **A wrong start shows as a rejected first snap and
  LOST, never a silent jump**; a start that is off by less than the gate (about 0.3 m) is not
  detectable by one snap.
- **Correction age.** `correction_stamp`, `correction_age_s` (odometry time since the last applied
  snap), `correction_size_m` and `correction_landmark_id`. `frozen` ignores corrections (parking
  runs bay-relative, T11; nothing sets it yet).
- **Not done (open).** No lane-tracker input for `d` and `psi` yet; no random-start search
  (D12's later increment); no second `robot_localization` instance.

## Node

```bash
ros2 run uamc_localization course_matcher --ros-args -p use_sim_time:=true \
  -p graph_file:=... -p overlay_file:=... -p task:=<task id> -p route_via:="['318','333']" -p route_to:=227
```

| Parameter | Meaning |
| --- | --- |
| `graph_file`, `overlay_file` | The course (only T1 parses them). |
| `task` | Task ID or alias: its definition's `start_id` is the declared start (D12). |
| `start_id` | Overrides the task's start (a simulation check placing the car elsewhere; the sim course session, whose Qualification task declares none). |
| `route_start_id` (default: the declared start), `route_via`, `route_to` | The route, planned with `plan_route_reference` (the same call the truth observer makes) from the node of that start. |
| `odometry_topic` (`/odometry/filtered`), `publish_tf`, `route_id` | |
| Estimator bounds | `start_sigma_m`, `odom_scale_sigma`, `gate_sigmas`, `min_gate_m`, `max_gate_m`, `default_ahead_sigma_m`, `beside_lane_sigma_m` (0.25 m added to a sign's or bay's range sigma), `lateral_valid_travel_m`, `dead_reckoning_after_m`, `lost_after_rejections` (defaults above, all provisional until C4). |

| Topic | Type | |
| --- | --- | --- |
| `/odometry/filtered` | `nav_msgs/Odometry` in | The EKF output (physical) or `sim_odom_relay` (simulation): pose in `odom`. The EKF keeps `odom` to `base_link`. |
| `/perception/landmarks` | `LandmarkEvent` in | From any source: lane image, detector (T7, T8), truth observer. |
| `/localization/route_progress` | `RouteProgress` out | At the odometry rate, stamped with the odometry. `frame_id` `map`. `edge_id`/`s_m` along the edge, `route_s_m` along the whole route. Mission turns it into `RouteCursor` with `route_cursor_from_progress`. |
| `/tf` | `map` to `odom` out | The route point at `s` (shifted by `d` and turned by `psi` while valid) composed with the inverse of the odometry pose. It is held between snaps and steps only at an accepted snap (and at the start), as REP-105 allows for `map`; odometry carries the car in between, so the pose from `map` to `base_link` is smooth. |

A start that cannot be resolved (no task start and no `start_id`, an unknown ID, off the route)
leaves the matcher publishing status UNINITIALISED with the reason; it does not stop the node.

## Tests

`route_localizer_test` (synthetic: straight and curved route, drifting and scaled odometry, noise,
latency and dropout, gate, wrong start, lost and recovery, edge transitions, correction age, an edge
driven twice, `d` and `psi` from a line) and `course_matcher_node_test` (ROS domain 82, the real
graph and practice overlay). The sim check, `./scripts/test-sim.sh localize`, is described in the
[bringup README](../uamc_bringup/README.md#course-matcher-sim-check-sim-only).

```bash
./scripts/test-ros.sh --incremental --packages-select uamc_localization
```
