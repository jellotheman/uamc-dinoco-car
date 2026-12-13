# B4 mission moves plan

2026-12-13. Task plan for step **B4** (group G4, "mission moves with no
behaviour change") of the
[post-T12 task-architecture plan](2026-12-13-post-t12-task-architecture.md),
based on `increment-3` at `61a191b`. Branch `b4-mission-moves`, worktree
`/home/sreer/projects/uamc-b4`. Sources: review
[D-3, D-5, D-6, D-9, D-11 and section 7.3](../reviews/2026-12-13-increment-03-task-architecture.md)
and [analysis group C](../reviews/2026-12-13-architecture-review-analysis.md).
The car is not needed. Gazebo is not run here: the coordinator runs qual,
basic and intermediate after merging and compares them with the B1 baseline.

## Rules

- **No behaviour change.** Every item is a move, a merge of duplicates or a
  comment. If an item turns out to change behaviour, or is much bigger than
  described, stop that item and report it.
- **One commit per item**, so each is reverted alone (`git revert <commit>`
  is the fallback of every ticket). Item (a) is three commits.
- **Checks match the change.** Each item runs the one build and test line
  below. Known red: `route_reference_config_test`. Known flakes, recorded and
  not chased: `test_terminal_continuity`, `mission_authority_contract_test`,
  `ekf_synthetic_test` under load.
- Every run goes through `./scripts/run-logged.sh` into
  `~/.local/state/uamc/runs/HHMM-B4-<item>.log`.

Test command for every item unless stated:

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B4-<item>.log \
  ./scripts/test-ros.sh --incremental --packages-above uamc_mission --ctest-jobs 2
```

## Design (codebase-design vocabulary)

The shared idea: **locality**. Each fact lives in one **module** with a small
**interface**, instead of being copied into each caller.

- **Route evidence** is the one interface between the task adapter (ROS side)
  and every route handler. It sits in its own header, so a handler that only
  reads evidence does not include the signal handler's implementation.
- **Route binding** is one module: "given the course and the route, name the
  features the route passes". Today four binders sit in four handler files;
  deleting the module would bring the zone-refusal rule back into each, so it
  earns its place. Handlers keep only their rule.
- **Bypass departure** is a seam between the Basic and route bypass handlers:
  the departure test and the speeds are one definition. Two adapters (Basic,
  route) use it, so the seam is real.
- **`TaskRunner::live_as<T>()`** replaces a downcast of "the first live
  handler" that each caller wrote, and searches every live handler.

## Tickets

Status: `[ ]` open, `[~]` in progress, `[x]` landed.

### (a) Route evidence and route binders (review D-3, D-5)

Status: `[x]` landed.

Three commits:

- [x] **a1. `route_evidence.hpp`.** Move `SignalAspect`, `ZoneEvidence` and
  `RouteEvidence` out of `signal_handler.hpp`. Files: new
  `include/uamc_mission/route_evidence.hpp`; `signal_handler.hpp`;
  `yield_handler.hpp`, `route_bypass.hpp`, `signal_observations.hpp`,
  `src/route_obstruction.hpp` (include only the evidence).
  Identity check: a pure move; the diff of the struct text is empty.
- [x] **a2. `route_binding.{hpp,cpp}`.** Move `signal_route`,
  `roundabout_route`, `crosswalk_routes`, `stop_line_routes`, `parking_route`
  and their result structs, plus the shared `require_zone`. The handlers'
  wording constants and release window stay in their headers, which include
  `route_binding.hpp`. Files: new `include/uamc_mission/route_binding.hpp`,
  `src/route_binding.cpp`; delete `src/crosswalk_route.cpp`; edit
  `signal_handler`, `roundabout_handler`, `parking_handler`,
  `crosswalk_route.hpp`, `CMakeLists.txt`, package README. Identity check:
  function bodies move unchanged (`git diff --color-moved` shows only moves);
  the existing binder cases in `test_signal_handler`, `test_roundabout_handler`,
  `test_yield_handler` and `test_parking_handler` pass unchanged.
- [x] **a3. Drop `RouteEvidence::stop_line_m`.** Allowed only if no path sets
  it. Grep of every writer found: production code never sets
  `RouteEvidence::stop_line_m` (the live writers at `basic_course.cpp` set
  Basic's own `BasicEvidence::stop_line_m`); only
  `test_signal_handler.cpp` sets it, in a case about a missing route that
  does not read it. `SignalHandler` then passes `std::nullopt` to
  `decide_stop_target`, which is what it receives today. Identity check: the
  grep above and `signal_handler_test` unchanged apart from the one line. If a
  writer turns up, keep the field and say so.

Done when: the three commits build and the `uamc_mission` suite is green.

### (b) One `TaskState` base helper (review D-6)

Status: `[x]` landed. `base_task_state` in `task_state_publisher.hpp` fills handler, phase, the
state code with its hold flag, progress and reason; the caller sets the rest
(identity, `phase_id`, finish status, route cursor, sources). Basic replaces
the state code afterwards, because its fault phase reads the outcome
differently. Used at the three fill sites (`practice_mission.cpp` route and qualification,
`basic_course.cpp`). Document `phase_id` in `TaskState.msg` comments only: no
field change. Identity check: `task_state_publisher_test` and the practice
mission node tests see identical messages; the msg change is comment-only, so
the test line is `--packages-above uamc_interfaces`. Fallback: revert.

### (c) Basic reads zones through `zone_observation` (review 7.3 item 5)

Status: `[!]` stopped, not done: it changes behaviour. Basic casts a
zone's `occupancy` straight to `Coverage` (a Clear zone with coverage below 1,
a zero or invalid confidence or a duplicated zone ID stays Clear or Occupied),
while `zone_observation` reports those as Unknown. Moving Basic onto it makes
Basic stricter, which needs a decision (and a Basic gate run), not a move.
Original intent: Replace `find_zone` in `basic_course.cpp` by the shared
`zone_observation`, as the route tasks do. First add a unit case in
`test_signal_observations.cpp` pinning the `Unknown` result for a missing,
stale or partly observed zone and for the stamp it carries, and run it
against the old path to prove the two agree. Identity check: that case passes
before and after. Fallback: revert.

### (d) Shared bypass departure test and speeds (review D-9)

Status: `[x]` landed. New header `include/uamc_mission/bypass_departure.hpp` with
the departure-contact test (finite, above zero, within hold distance plus
0.10 m), the observed-clear-after-hold test (length within 0 to 3 m, finite
steering), and the bypass 0.10 and return 0.06 m/s constants. `basic_handlers.cpp`
and `route_bypass.cpp` call them; each keeps its own refusal text and its own
extra checks. Identity check: `basic_handlers_test`, `route_bypass_test`,
`basic_mission_bypass_test` unchanged; a short new case pins the shared
functions at their edges. Fallback: revert.

### (e) `TaskRunner::live_as<T>()` (review 7.3 item 3)

Status: `[x]` landed. Add `HandlerStack::find<T>()` and `TaskRunner::live_as<T>()`,
a `dynamic_cast` over every live handler that returns null once the run has
faulted. Replace the two `dynamic_cast` of `live()` in `practice_mission.cpp`
(parking and bypass). Identity check: both callers already required "no
fault" and one handler; a new `test_task_runner` case with two joined live
handlers shows the search finds the second. Fallback: revert.

### (f) Stale scorer comment (review 7.3)

Status: `[x]` landed. `src/route_obstruction.hpp` says the sim scorer's return
tolerance is 0.08 m; since B3a it is 0.06 m. Comment-only edit, built with (e)
or alone. Fallback: revert.

## Close

Test results (log names in `~/.local/state/uamc/runs/`): `1400-B4-a1-evidence`
for a1, `B4-a2a3-binding` for a2 and a3, `B4-bcdef` for b, d, e and f (built
and run once together; each item is a separate commit). Only the known red
`route_reference_config_test` failed in all three runs.


Tick each ticket as it lands, record commit IDs in the report to the
coordinator, and leave Gazebo runs to the coordinator.
