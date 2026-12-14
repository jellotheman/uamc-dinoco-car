# Motion authority

The [practice launch](../uamc_bringup/README.md) runs motion authority in
its own process. This process owns the final authorized motion output.

Motion authority independently checks the live arm, run, intent, lane, scan,
matched request, assessment, backend, recorder and motion feedback before it
issues a bounded command. It revokes authority on Stop or fault and requires
explicit fault reset with restored inputs and measured standstill. Expired
input or clock advancement is checked with wall time as well as ROS time.
Simulator evaluator pose stays on the scoring and display paths.

Qualification completion requires a continuous `standstill_dwell_s` of fresh,
advancing motion feedback from the active backend while authority holds neutral
and confirms request-bound obstacle evidence in range. Authority discards this
dwell when the relevant inputs lapse or the hold stops qualifying. COMPLETE
must carry the authority revision for that dwell. The revision changes when
authority establishes or invalidates a qualified dwell. If an otherwise
eligible assessment arrives before its matching request, scan or lane, a
still-fresh proven pair can sustain the dwell while authority awaits the
matching sources. COMPLETE waits for the latest pair to be confirmed.
The current backend or recorder can report a readiness loss while the clock
stamp holds. Restoring readiness requires a newer fresh stamp from the same
source. Direct Stop remains available regardless of the dwell or revision.

The [interface control document](../../../docs/design/interface-control.md)
defines authority and provenance requirements. See the
[practice mission](../uamc_mission/README.md) for run registration and completion.

## Source navigation

- [Process entry](src/main.cpp) creates and spins the node through the private
  [factory](src/motion_authority.hpp).
- [ROS wiring and run control](src/motion_authority.cpp) sets up parameters,
  endpoints and the timer, handles Arm, Reset, Stop, Register and Cancel, and
  publishes authorized commands and status.
- The [private node declaration](src/motion_authority_node.hpp) holds the state
  and clocks shared by those callbacks.
- [Input and permission checks](src/motion_authority_checks.cpp) qualify and
  join sources, expire permission and bound motion on each timer tick.
- [Finish proof](src/motion_authority_finish.cpp) tracks the measured dwell,
  checks Qualification obstacle or Basic marker evidence, and handles Complete
  and Fault requests.
- [Task-neutral rules](src/authority_rules.hpp): epoch order for task states,
  the reverse gate and the reference-source gate, tested without a node in
  [test_authority_rules.cpp](test/test_authority_rules.cpp).
- [Terminal continuity tests](test/test_terminal_continuity.cpp) exercise
  completion proof, source ordering, clock and Stop behavior.

## Task-neutral behaviour (T3b)

The `task` parameter selects a definition from [`uamc_task`](../uamc_task/README.md)
(`obstacle_stop` for Qualification, `basic_heat` for Basic); there is no Basic
flag. The definition decides which inputs a run needs, which `/mission/task_state`
sources are joined, which reference sources may steer, how the run finishes
and whether reverse can ever be requested. Behaviour for the two existing tasks
is unchanged. What differs from before: a state is ordered by `epoch`, not by
phase, so a revisit at a higher epoch is accepted (progress still never falls, in
any epoch; a task that must restart progress needs an explicit flag in `TaskState`,
which authority would read, not just a higher epoch); at least one declared
reference source must be current, a route task's course reference must be current itself (B8: a current lane never stands in for it), and a request is bound to the source it names;
a negative-speed request is refused unless the definition and the live state allow
reverse (only the sim-only `parking` and `intermediate` tasks do: the request's magnitude is then judged exactly like forward travel against a stopping assessment of the rear arc, the direction changes only through measured standstill, and any other task still refuses a negative speed). The authority joins an intent to a task state: it keeps the last intent that matched the state, at the lower of the two speed caps (a newer hold applies at once), so an intent that arrives before its state no longer gives a one-tick neutral (T12; expected, not measured). The finish dwell was already continuous in authority
(`finish_dwell_since`, reset by any motion, stale or lost evidence), which closes the
Increment 2 "inherited Qualification gate" note.

A bay finish (`parking`, `intermediate`) is proven by authority: the session's `parking_bay`, the car's `map → base_link` pose (current and after the task epoch) and the task's bay tolerances (B9, D-8). The pose is the localisation's; the check is authority's own.

## Route admission and run deadline (B10)

Authority qualifies the registry's required provider tokens against the
launch-owned graph. Truth is permitted only in explicit `Simulation`;
placeholder, missing, oracle, unknown, wrong or duplicate typed endpoints do
not qualify. Zone/bay envelopes and camera-adapter signal envelopes must be
valid and current; an event publisher need not already have seen an item. This
is provenance and liveness, not proof of detection coverage. Route raw images
must be well formed and current within 0.50 s in both acquisition and advancing
receipt age from Ready through motion; loss latches a neutral fault. A healthy
raw stream does not require the lane observation to be available.

For truth-off Intermediate simulation, admission expects the sole root
`observation_node` on these typed endpoints:

| Capability | Topic | Type / envelope source |
| --- | --- | --- |
| `route_landmarks` | `/perception/landmarks` | `LandmarkEvent`; endpoint only |
| `signal_state` | `/perception/signals` | `SignalObservation`; `SOURCE_CAMERA` |
| `conflict_occupancy` | `/perception/zones` | `ZoneObservation`; `SOURCE_FUSED` |
| `bay_occupancy` | `/perception/bays` | `BayObservation`; `SOURCE_LIDAR` |

The state envelopes must be valid, advancing and current (0.50 s), with source ID
`observation_node`. Healthy empty/Unknown can qualify admission, not a maneuver.
`camera_frames` still uses `camera` and raw frames even during the run. Legacy
truth is Simulation-only; oracle is never a qualified provider. No active DDS
polling, additional time allowance, or change to authority's reverse/finish proof.

`run_deadline_s` is finite 0–3600, default 0 (off). Authority starts one steady
clock budget at accepted registration, including holds and reservation; it is
not renewed by activation or travel. Due expiry revokes FAULTED with `Run
deadline expired`, outputs neutral and requires reset plus a fresh arm. A due
expiry beats a matching Complete; an earlier serialized Stop stays CANCELLED.
Neutral authorization is not measured standstill. This mechanism and its
simulation tests do not establish physical latency or readiness.
