# Plans

Implementation plans under `docs/development/plans/`. Plans are dated
`YYYY-MM-DD-topic.md` at the time they are written. Completed plans move
to the [archive](../../archive/README.md).

## Carry-forward between plans

An umbrella plan (one per increment, or a pre-increment plan such as
[pre-Increment 3](2026-12-06-pre-increment-03-physical-navigation.md)) holds
two sections that outlive it:

- **Carried-forward open items:** a grouped overview, then the detailed
  items under the task that owns them. Each item names its source page.
- **Context ingestion:** what every session on the plan reads first.

When an umbrella plan closes:

1. Copy every open (☐) carried-forward item into the next umbrella plan, in
   its owner's group, with a link back to the source. In the closed plan,
   mark the item "moved to" that plan. An open item lives in one plan only.
2. Write the next plan's context packet. This is its context-ingestion
   section, in three tiers:
   - **always read**;
   - **read when you touch an area** (for example tracking, odometry,
     costmap, firmware);
   - **history:** dated pages to open only when a question needs them.
3. Add **known for later increments:** a short list of what will matter
   beyond the next plan, each with its source.
4. Then archive the closed plan and its finished task plans.

| Plan | Purpose |
| --- | --- |
| [2026-12-13-post-t12-task-architecture.md](2026-12-13-post-t12-task-architecture.md) | Post-T12 plan. **Current plan at the top (2026-12-13):** Track A (car: commissioning, GK safety and CLI, Basic on the car) and Track B (sim: B1 baseline to B14 integrated gate, then B15 Finale), with every D-1–D-11, AR0–AR9 and scenario-trace gap S-1–S-38 assigned to one step. Older sections kept as history. |
| [2026-12-14-b8a-lane-source.md](2026-12-14-b8a-lane-source.md) | Step B8, first half (group GL; D-4, AR7): the lane source on route tasks. `lane_following` overlay spans (three measured painted runs, paint-checked); authority requires the course reference itself on a route task; one source choice (lane inside a span with margins while fresh and valid, else the course reference with a reason; three new route rules); the signal, roundabout and Intermediate tasks declare the lane; the mission steers by it and records source and reason in each decision record; a new `intermediate lane_dropout` sim case. Seven tickets, test-first, rescore-checked; sims `signal`, `roundabout`, `intermediate nominal` and `lane_dropout`, nominal with `--tracker rpp`, `qual`, `basic`. |
| [2026-12-14-b8b-route-estimate-and-latches.md](2026-12-14-b8b-route-estimate-and-latches.md) | Step B8, second half (S-8, S-21, S-22, S-23), after B8a: a yield-line entry is not committed by a snap while held (S-21); the matcher refuses a route whose longest landmark gap exceeds its dead-reckoning limit, and dead reckoning still faults (S-23); the matcher corrects `d` and `psi` from the lane on spans for tasks that declare it (S-8); the camera stop-line distance is wired to the route handlers and off until D10 (S-22). Six tickets; two user decisions listed (S-22 activation, continuing on the lane while dead reckoning). |
| [2026-12-14-b9a-crosswalk-rule.md](2026-12-14-b9a-crosswalk-rule.md) | Step B9 (a) (group G7; Q-1, D-5, S-10, S-11), after B8b: Basic reads zones through `zone_observation` (B4's moved item c); crosswalk zones widened to the kerb (0.30 m half-width, visibility-tested); a recorded route rule `crosswalk_full_stop` makes every route crosswalk a stop first, released by the window's whole clear view (the strict "clear view after the stop" would deadlock `cw_east_road`, seen at 0.40 coverage from its hold); a stop-first crosswalk verdict; a new `intermediate kerb_pedestrian` sim case. Six tickets; user decisions on the strict rule and the kerb width. |
| [2026-12-14-b9b-speed-zones.md](2026-12-14-b9b-speed-zones.md) | Step B9 (b) (Q-5, D-1, AR5, S-18, S-32 speed), after B9a: route speed spans from the overlay; non-narrating proposals and standing handlers in `TaskRunner`; a standing `speed_zone` cap (front bumper in, guarded rear bumper out, never above cruise, data-gated); a speed-zone verdict on every course scorer (five B1 rescores gain a passing `z_ring_speed` event); a practice 0.12 m/s zone over the `sl_bottom_road` stop and the bypass. Six tickets; the arena zone and tolerance are user decisions. |
| [2026-12-14-b9c-authority-bay-finish.md](2026-12-14-b9c-authority-bay-finish.md) | Step B9 (c) (Q-7, D-8, AR6, S-34 part), any time after B3′: authority proves a bay finish itself from the session's `parking_bay`, its own `map → base_link` TF lookup (current, after the epoch) and an independent `bay_pose_proven` rule; wrong bay, out of the lines, turned, stale pose and broken dwell refuse. Three tickets; sims `parking` and `intermediate nominal`. |
| [2026-12-13-b7a-steering-seam.md](2026-12-13-b7a-steering-seam.md) | Step B7, first half (group G6): one steering choice for route tasks (a hold, finish or fault publishes the steering frozen when it began; travel the path owner's, else the lane's; no usable steering holds with "Cannot track course", a reason that was never shown before) and the maneuver seam (Q-4, AR3): parking and the route bypass hand one `ManeuverPath` to one tracking call, `track_maneuver`, with holds, single path ownership, missing-path behaviour and parking's standstill gate kept in the handlers. Two tickets, test-first; the seam is neutral (rescore of the 22 B1 recordings); sims `intermediate nominal`, `parking free`, `signal red_green`, `roundabout wait`. |
| [2026-12-13-b7b-costmap.md](2026-12-13-b7b-costmap.md) | Step B7, second half (group GC; S-16, S-29, S-37), after B7a: a 6 m shared costmap window (car profile `physical-2026-12-13-11`) recorded on sim route tasks; the route bypass reads its departure and return clearance from `/local_costmap` (clear, occupied, unknown or stale); the RPP lane tracker of a route task checks collisions against a mirror of it; authority keeps its scan check; a new `intermediate bypass_blocked` sim case and scorer branch; a mission hold with a reason for an obstacle outside a bypass stretch (S-16); an S-29 guard against bypassing a car that cannot be classed as static, off until B10. Seven tickets, test-first, rescore-checked where neutral; sims `intermediate nominal`, `bypass_blocked`, nominal with `--tracker rpp`, `quick` and a replay. |
| [2026-12-13-b6-repeat-visits.md](2026-12-13-b6-repeat-visits.md) | Step B6 (group G5): repeat visits. A guard first (mission and scorer refuse a route that passes a signal or roundabout twice), then one binding and handler per visit in mission and one scored verdict per visit (`<id>` for the first, `<id>@<n>` after), a refusal of a crossing or stop line inside a bypass stretch (S-17) and a ring zone per roundabout entry (S-20); S-19 is covered by the first three. Five tickets, each test-first on real-route identity cases and two-pass fixture routes, identity-checked by rescoring the 22 B1 recordings; the fallback is the guard alone. |
| [2026-12-13-b3b-session-settings.md](2026-12-13-b3b-session-settings.md) | Step B3b (group G2, second half): seven mission numbers the scorers re-state (crosswalk release window, route bypass hold, offset and length, return tolerance, route margin, stop distance) get one source, `uamc_bringup/config/route_rules.yaml`. The launch passes it to the mission as parameters with no code default and records it in `session.json` as `route_rules`, which the scorers read; older recordings use today's values. Four neutral tickets, identity-checked by rescoring the 22 B1 recordings. |
| [2026-12-13-b5-sim-props.md](2026-12-13-b5-sim-props.md) | Task B5 (GS-a): zones occupied from a sim time in the truth observer (S-13) and a pedestrian with a body placed in a crosswalk (S-12), both data-gated; two tickets. |
| [2026-12-13-b4-mission-moves.md](2026-12-13-b4-mission-moves.md) | Step B4 (group G4): behaviour-neutral mission moves, as six tickets: route evidence and route binders, one `TaskState` helper, Basic zones via `zone_observation`, shared bypass departure, `TaskRunner::live_as<T>()`, stale scorer comment. Done except (c), stopped: it changes Basic behaviour. |
| [2026-12-10-increment-03-intermediate-heat.md](2026-12-10-increment-03-intermediate-heat.md) | Increment 3 umbrella plan. **Partial (2026-12-11):** stages S and A done in simulation (S3 waits for the Pi), B–D not started. Spikes S1–S3, foundations T1–T6 and the operator course view O1 (course model, reference builder, interfaces T3a and task-neutral authority T3b, behaviour layer, course matcher, course-driven sim with a truth observer), perception T7–T8, capabilities T9–T12, car checks C1–C5. |
| [2026-12-06-pre-increment-03-physical-navigation.md](2026-12-06-pre-increment-03-physical-navigation.md) | Common checklist and task briefs (`U1–U4`, `A1–A6`) for pre-Increment 3 physical navigation. Partially open (car work only). |
| [2026-12-08-a3-sensor-bridge.md](2026-12-08-a3-sensor-bridge.md) | Task A3: Pi sensor bridge, physical sensors launch and `/tf_static`, as four tickets. |
| [2026-12-09-a4-wheel-imu-ekf.md](2026-12-09-a4-wheel-imu-ekf.md) | Task A4: standstill gyro bias, `robot_localization` EKF in the sensors launch, synthetic test and on-car drift check. |
| [2026-12-09-a5-rolling-local-costmap.md](2026-12-09-a5-rolling-local-costmap.md) | Task A5 with U3: measured footprint, `nav2_costmap_2d` rolling costmap in the sensors launch and the practice graph, sim odometry relay, synthetic test and on-car box check. |
| [2026-12-09-a6-sim-rpp.md](2026-12-09-a6-sim-rpp.md) | Task A6-sim: tracker seam in `uamc_tracking`, in-process Nav2 controller host with Regulated Pure Pursuit, lane-path adapter, sim odometry error injection, tracker benchmark and bypass through the seam, as eight tickets. |
| [2026-12-10-a6-phys-physical-trial.md](2026-12-10-a6-phys-physical-trial.md) | Task A6-phys with U4: one serial owner, standstill source, odometry trust, camera on the car, actuator sweep, physical launch (car-free T1–T6), then bench test, calibrations and the supervised Qualification trial (T7–T12). |
| [2026-12-06-a2-physical-actuator-adapter.md](2026-12-06-a2-physical-actuator-adapter.md) | Task A2: the v2 physical actuator serial adapter and its offline verification. |
| [2026-12-06-basic-bypass-live-evidence.md](2026-12-06-basic-bypass-live-evidence.md) | Restore Basic bypass live evidence without losing departure proof. |
| [2026-12-05-thermo-nuclear-review-fixes.md](2026-12-05-thermo-nuclear-review-fixes.md) | Order the nine 2026-12-05 review findings into Chief of Staff delegation rounds. |
| [2026-12-05-dinoco-esp32-sensor-streams.md](2026-12-05-dinoco-esp32-sensor-streams.md) | ESP32 BNO055 IMU and AS5600 encoder sensor-stream firmware plan. |
