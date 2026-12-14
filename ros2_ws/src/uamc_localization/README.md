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
  1 m of travel. `yaw_rad` is the line's yaw relative to the car. The line is drawn at its own
  heading, so `psi` is measured against the route's heading where the car is, not the line's
  (T12: `sl_junction_south` is drawn 0.054 rad off the route, and reading it as the route's heading
  had put the car 0.37 m off the route 7 m later). The route estimate (`s`, `d`, `psi` in `RouteProgress`) takes a correction **at once**, so
  holds and stop lines use the best estimate; only the published `map` to `odom` is smoothed (below).
  A landmark is placed by `uamc_course` (`landmarks()` and `ArcLengthPath::s_of_edge_offset`, every pass); the one nearest the estimate is used.
- **Start at Arm.** The run starts, and `map` to `odom` is initialised from the declared start, when
  `/authority/status` shows a new armed run (a new `identity.arm_id`); a second run in the same session
  starts again, and odometry before Arm is not counted. `start_on_arm:=false` starts at the first odometry
  sample instead, for the sim checks that have no authority (`localize_sim.launch.py`).
- **Jump gate.** A snap whose innovation exceeds `clamp(4 sqrt(P + R), 0.30, 1.5)` m is rejected
  and recorded (`records()`, `RouteProgress.snaps_rejected`, `reason`). Events that cannot be used
  (unknown landmark, not on this route, invalid, frozen, or a landmark seen ahead while the route turns by
  more than `max_sighting_turn_rad`, 0.35 rad, between the estimate and it: its straight distance cuts
  the bend and is not a route distance, T8g) are ignored with a recorded reason, not rejected.
- **Status.** ACQUIRING from the start until the first accepted snap; LOCALISED; DEAD_RECKONING
  after 10 m of travel without an accepted snap; LOST when the first snap is rejected, or three
  in a row are (an accepted snap clears it). **A wrong start shows as a rejected first snap and
  LOST, never a silent jump**; a start that is off by less than the gate (about 0.3 m) is not
  detectable by one snap.
- **Correction age.** `correction_stamp`, `correction_age_s` (odometry time since the last applied
  snap), `correction_size_m` and `correction_landmark_id`. `frozen` ignores corrections (parking
  runs bay-relative in mission (T11); nothing sets it yet).
- **Correction smoothing (D3).** At an accepted snap `map` to `odom` does not step: the published
  transform blends from its current value to the new target over `correction_blend_m` (default
  0.4 m, D3 says 0.3 to 0.5 m) of **odometry travel**, not time, so a stopped car keeps the blend
  paused. x and y blend linearly, the yaw along the short way round (`wrap_angle` from
  `uamc_assessment/angle.hpp`). A snap during a blend restarts it from the current blended value
  to the new target; corrections never stack. A rejected snap changes nothing; a new run at Arm
  resets the blend. `correction_blend_m:=0` steps at the snap as before. The ROS-free core owns the
  blend (`map_from_odom()` is the published value, `target_map_from_odom()` where it is heading); the
  node publishes what the core gives. Since `map` to `base_link` (what the operator draws) goes
  through this transform, the car's drawn pose slides over about 0.4 m instead of jumping. This
  was checked in the simulation (`test-sim.sh localize`, odometry error injected); the 0.4 m is a
  simulation-chosen starting value, not measured on the car.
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
| `route_start_id` (default: the declared start), `route_via`, `route_to`, `route_min_radius_m` (required), `route_spacing_m` | The route, planned by `uamc_course::build_course_route` from the node of that start: the same setup, radius and spacing as the truth observer, the lane and observation nodes and the sim route driver ([one route setup](../uamc_course/README.md#one-route-setup)), so every `route_s` is on one arc length. The node does not start without `route_min_radius_m`. |
| `odometry_topic` (`/odometry/filtered`), `publish_tf`, `route_id` | |
| Estimator bounds | `start_sigma_m`, `odom_scale_sigma`, `gate_sigmas`, `min_gate_m`, `max_gate_m`, `default_ahead_sigma_m`, `beside_lane_sigma_m` (0.25 m added to a sign's or bay's range sigma), `max_sighting_turn_rad`, `lateral_valid_travel_m`, `dead_reckoning_after_m`, `lost_after_rejections` (defaults above, all provisional until C4). The `intermediate` launch sets `dead_reckoning_after_m` to 13 m, because the route's longest stretch without a landmark is 12.2 m; no other task changes it. |
| `correction_blend_m` (0.4) | Odometry travel over which `map` to `odom` blends to an accepted snap (D3). 0 steps it. Provisional until C4. |

At start the matcher refuses a route whose longest stretch without a landmark pass exceeds `dead_reckoning_after_m`, naming the stretch (S-23). In a run, DEAD_RECKONING still faults; the car does not continue on the lane alone.

| Topic | Type | |
| --- | --- | --- |
| `/odometry/filtered` | `nav_msgs/Odometry` in | The EKF output (physical) or `sim_odom_relay` (simulation): pose in `odom`. The EKF keeps `odom` to `base_link`. |
| `/perception/landmarks` | `LandmarkEvent` in | From any source: lane image, detector (T7, T8), truth observer. |
| `/localization/route_progress` | `RouteProgress` out | At the odometry rate, stamped with the odometry. `frame_id` `map`. `edge_id`/`s_m` along the edge, `route_s_m` along the whole route. Mission turns it into `RouteCursor` with `route_cursor_from_progress`. |
| `/tf` | `map` to `odom` out | The route point at `s` (shifted by `d` and turned by `psi` while valid; after a sign or bay snap with neither valid, by the car's current offset and heading, since a sign or bay measures `s` only, T12 bypass) composed with the inverse of the odometry pose. It is held between snaps and moves only after an accepted snap (and at the start), blending to the new value over `correction_blend_m` of travel (D3), so the pose from `map` to `base_link` stays smooth. `RouteProgress` is not smoothed. |

A start that cannot be resolved (no task start and no `start_id`, an unknown ID, off the route)
leaves the matcher publishing status UNINITIALISED with the reason; it does not stop the node.

### Detector bootstrap (B11a, inactive in practice launch)

The opt-in [observation node](../uamc_perception/README.md#measured-route-landmarks-b11a-inactive-by-default)
can use matching ACQUIRING progress after Arm to find a candidate, but only a confirmed,
independently ranged sign or painted bay can supply a camera snap. The matcher rejects
camera sign/bay events without a nonzero Arm acquisition stamp, strictly post-Arm image
stamp, `base_link` measured geometry, and odometry history that covers the acquisition.
The image may be at most 0.50 s old and not from the future. Camera stamps must advance
per landmark ID; Arm clears that state. `start_on_arm:=false` retains standalone
startup on the first odometry. Truth and Basic-white lane events keep their contracts.

The estimator still uses the known overlay ID and measured `ahead_m`. Sign/bay events
correct only longitudinal progress and include the existing beside-lane uncertainty;
association does not become a lateral or heading measurement and does not relax the
matcher gates. B11b owns publisher selection and detector-in-loop acceptance (sim only).

## Tests

`route_localizer_test` (synthetic: straight and curved route, drifting and scaled odometry, noise,
latency and dropout, gate, wrong start, lost and recovery, edge transitions, correction age, an edge
driven twice, `d` and `psi` from a line, the correction blend: spread over the distance, paused when
stopped, restart mid-blend, no snap and rejected snap, reset at a new run, `s` jumping while the frame
blends) and `course_matcher_node_test` (isolated ROS domain, the real
graph and practice overlay). The sim check, `./scripts/test-sim.sh localize`, is described in the
[bringup README](../uamc_bringup/README.md#course-matcher-sim-check-sim-only).

```bash
./scripts/test-ros.sh --incremental --packages-select uamc_localization
```
