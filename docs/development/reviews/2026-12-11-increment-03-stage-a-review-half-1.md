# Increment 3 Stage A review, half 1 (T3b and T4)

**2026-12-11 | Range `2f70ae1..43f5ced` (605eed7 T3b, 43f5ced T4) on `increment-3`**

The first half of Stage A's two-part Opus review, as the
[Increment 3 plan](../plans/2026-12-10-increment-03-intermediate-heat.md#definition-of-done-every-ticket)
asks. It covers the regression-critical tickets: T3b (task-neutral authority and
stopping) and T4 (behaviour layer and task registry). T3a (`98cb3f9`) is the
message base and was read only where T3b and T4 use it. This was a read-only
review: no code was changed, and no build or sim was run.

## Method

The `code-review` skill ran two fresh sub-agents in parallel:

- **Standards:** AGENTS.md, the root and docs READMEs, the workspace README,
  the testing guide, `docs/design/` (architecture, interface control), the
  touched package READMEs, and the skill's smell baseline. The user asked for
  extra weight on elegance and simplicity.
- **Spec:** plan rows T3b and T4, the scope rules and definition of done;
  decisions D1, D4, D10 and D12 and the T3a/T3b/T4 implementation-log entries
  on the [decisions page](../../wiki/2026-12-10-increment-03-decisions.md); and
  the Stage A ownership page (one owner per idea).

The lead reviewer checked the highest-ranked claims against the code:
`authority_rules.hpp` against the old `motion_authority_checks.cpp` at
`2f70ae1`, the early returns in `practice_mission.cpp`, the `uamc_sim` import
in `physical_practice.py`, and the unused definition fields. The findings in
the two axes are kept separate, as the skill requires. Within each axis they
are ranked **must-fix** (bugs, behaviour changes, contract breaks),
**should-fix** (design or simplicity problems later tickets would fight) and
**nit**. Paths are under `ros2_ws/src/` at `43f5ced`.

**Worker gate evidence (not rerun here).** On `43f5ced`, `test-sim.sh all`
passed 10 of 10 and `test-replay.sh` passed (671 and 1696 decision records
replayed). At T3b, `test-scorer-compat.sh` matched 13 of 13. There is a known
flake, `PacedRun.QEndsTheRunCleanlyAtAPause` in the `uamc_bringup` actuator
sweep, in code these tickets did not touch. Evidence is under
`~/.local/state/uamc/rewrite-delivery/increment-03-evidence/{T3b,T3b-recheck,T4}/`.

## Verdict

No change to Qualification or Basic shows in today's scenes. The per-task
inputs reproduce the old `basic_` branches exactly. Epoch bumps track the old
`reference_since` changes. The handler port matches the old `switch` line by
line. Reverse is still refused for both tasks. The bypass defaults to the left
and mirrors exactly. The recording and replay lists carry
`/mission/task_state` and `/mission/decision_record` in the sim and physical
launches, and `/mission/basic_state` is kept for archived recordings.
`score_basic` reads both topics, and `score_practice` is untouched. The
ownership rule held: there is one `TaskDefinition`, which T4 grew;
`tasks.json` is generated from it; and the only task-name strings left are the
ones the log names.

There is one acceptance-rule loosening in authority. It cannot be reached
today, but it should be closed before T9–T11. The main simplicity cost is that
T4 builds more structure than Qualification and Basic use: a run and route
machine with no reader, six overlapping notions of "state", and two copies of
the state/record publisher. T5, T6 and T9–T11 would inherit all three.

## Standards

### Must-fix

None.

### Should-fix

- **S1. The car launch imports the simulator package.**
  `uamc_bringup/uamc_bringup/physical_practice.py:35` (`from uamc_sim import tasks`)
  and `uamc_bringup/package.xml:33` (`exec_depend uamc_sim`).
  - **What:** the Python view of the registry lives in `uamc_sim`, so the
    physical launch now needs the sim package installed.
  - **Why:** `uamc_task` owns task definitions (ownership page; plan lines
    231–235). The dependency also points the wrong way, from car to sim.
  - **Fix:** ship the reader as an `ament_cmake_python` module of `uamc_task`
    (beside `tasks.json`), or put it in `uamc_bringup`. `uamc_sim` imports it
    from there.
- **S2. The run and route machine is write-only.** `uamc_mission/include/uamc_mission/run_machine.hpp:59-80`;
  `src/run_machine.cpp:15,28`; `src/practice_mission.cpp:542,576`.
  - **What:** `RunMachine::state()` and `RouteCursorTracker::cursor()` have no
    production reader. `set_route` and `observe_route` are never called, and
    `HandlerInput::route` is always `std::nullopt`. `observe_route` also
    accepts skipped edges ("first match at or after"), which is the course
    matcher's matching policy.
  - **Why:** this is speculative generality. It also overlaps T5, which owns
    cursor estimation; the ownership page says "T4 does not estimate position".
  - **Fix:** keep only the `RouteCursor` struct as the T5 hook. Delete
    `RouteCursorTracker` and `RunMachine`, or record the run state in
    `TaskState` or `DecisionRecord` so it has a reader (see Spec P4).
- **S3. Overlapping notions of state.** The run now has six: `RunState`, the
  hold engine's `TaskState`, `BasicPhase`, `Proposal::phase` (a string),
  `state_.phase` ("stopping"/"driving", `practice_mission.cpp:568-573`) and the
  phase and state fields of `TaskState.msg`.
  - **What:** Basic handlers share one mutable `BasicRunState`. A handler is
    "done" when `!owns(run_.phase)` (`basic_handlers.hpp:20`), so handlers hand
    over by writing a phase that another handler owns. The old switch is still
    there, only split into pieces.
  - **Why:** T9–T11 must choose between their own state and this shared enum.
    Two styles of handler would then sit under one arbiter.
  - **Fix:** note on the decisions page that the Basic handlers are a port-only
    shape, and say that new handlers keep their own state and report `done()`.
    Delete `RunState` with S2.
- **S4. Two copies of TaskState and decision-record publishing.**
  `uamc_mission/src/practice_mission.cpp:596-628` and `src/basic_course.cpp:575-645`.
  - **What:** each copy keeps its own epoch counter, maps hold-engine states to
    `STATE_*` the same way, calls `make_decision_record`, and then patches
    `record.course_revision`.
  - **Why:** this is duplicated code. T6, and every task T9–T11 add, would make
    a third copy, and the "epoch equals TaskState epoch" invariant lives in two
    places.
  - **Fix:** one small `TaskStatePublisher` (or a builder) that owns the epoch
    and builds both messages, with `course_revision` as a parameter of
    `make_decision_record`.
- **S5. Arbitration and narration run only in unit tests, and narration has
  two channels.** `uamc_mission/src/basic_policy.cpp:104-114,142`;
  `src/qualification_policy.cpp:59`.
  - **What:** Basic adds the next handler only when the stack is empty, and
    Qualification's single handler never finishes. So combining proposals,
    tie-breaks, path conflicts and the "narrator" never run live.
    `Settlement::narrative` can also override the narrator after `settle`.
  - **Why:** two paths decide what the record says. T9 will be the first live
    multi-handler case and will have to untangle them.
  - **Fix:** keep the arbiter, which the plan names. Drop
    `Settlement::narrative` and `narrator`, and let the handler's next
    `propose` carry the narrative (or document the one-tick lag).
- **S6. Qualification bypasses the definition's handler list.**
  `uamc_mission/src/qualification_policy.cpp:59`;
  `src/practice_mission.cpp:95-100`.
  - **What:** `stack_.add(std::make_unique<ObstacleStopHandler>(limits))` is
    hard-coded. The header (`qualification_policy.hpp:44`) says the policy "runs
    the handler list of the task definition". Meanwhile `has_handler` picks the
    policy class, which works as a task-type switch under another name.
  - **Fix:** build both policies' stacks from `task_->handlers` through one
    factory (the existing `make_basic_handler`, generalised).
- **S7. Fields in the task definition that nothing reads.**
  `uamc_task/include/uamc_task/task_definition.hpp:21-49`.
  - **What:** `FinishRule::needs_finish_state` is read only by its own test,
    while authority gates on `requires_input(TaskState)`
    (`motion_authority_checks.cpp:465`). `Freshness` and `Input::Scan` are set
    but never consulted, so the timeouts and the scan requirement are still
    hard-coded in authority.
  - **Why:** the data shows a contract that the code does not enforce. The
    next task author will trust the table.
  - **Fix:** make authority read them, or delete them until a reader exists.
- **S8. Source names as bare strings.**
  - **What:** the definition says the lane is "the first" reference source
    (`task_definition.hpp:72`). `"lane_tracker"` is a literal at
    `practice_mission.cpp:684`, and `"camera"`/`"scan"` are hard-coded at
    `basic_course.cpp:598-600` although `basic.state_sources` already holds
    them. `DriveRequestV2.lane_source` now means any source.
  - **Why:** this is primitive obsession. T2 and T5 add a course-reference
    source, and every literal is a place where it will be missed.
  - **Fix:** take the names from the definition, give the lane source a named
    constant, and rename `lane_source` when the T3a messages are next revised.

### Nit

- **S9.** A duplicate yaw helper remains in a touched file:
  `uamc_operator/src/practice_view.cpp:117` (`heading`). Plan G6 says to
  consolidate where the code is touched. Use `tf2::getYaw`, or list this copy
  next to the `uamc_bringup` one.
- **S10.** `uamc_operator/README.md` was not updated for titles that come from
  the registry (definition of done, item 4). The include at
  `practice_view.cpp:33` is out of order.
- **S11.** `uamc_bringup/test/replay_smoke.py:199` checks decision records only
  `if decision_records_recorded:`, so a new recording that lacks the topic
  passes silently. Assert the topic for recordings made at or after T4.
- **S12.** Session parameter names sit inside the definition
  (`FinishRule::near_param`/`far_param`). `title` is exported to `tasks.json`
  but nothing reads it. Drop `title`, or give it a reader.
- **S13.** `rule_handler.hpp:12` includes `run_machine.hpp` only for
  `RouteCursor`. Move `RouteCursor` into its own small header (this follows
  from S2).
- **S14.** `ReferenceSources` (`authority_rules.hpp:136`) iterates a
  `std::map`, so `missing_reason` lists sources alphabetically, not in
  definition order.

Layout and CMake match the existing packages: the private
`authority_rules.hpp` in `src/`, public mission headers in `include/`, and
gtests in `test/`.

## Spec

### Must-fix

- **P1. Authority now accepts a task state whose progress fell, if the epoch
  rose.** `uamc_authority/src/authority_rules.hpp:46-52`.
  - **What:** `progress_m >= previous` is checked only inside one epoch. At
    `2f70ae1`, `motion_authority_checks.cpp:120` refused any progress drop
    (`message.progress_m < old.progress_m`), whether or not the epoch changed.
  - **Spec:** D4 says "Drop 'phase may not go down' in favour of 'epoch may
    not go down'". That relaxes the phase rule only and says nothing about
    progress.
  - **Impact:** Basic faults if progress falls below the phase start, so
    neither mission sends such a state and no sim case shows the change. It is
    still a loosening of the authority gate, which the scope rules say must
    stay as it was.
  - **Fix:** keep `next.progress_m >= previous->progress_m` across epochs, and
    add a rule test. Relax it only in T11 if reverse parking needs it, and
    record the decision there. The old check on the upper bound of `phase`
    (`phase > FAULT`) is also gone; now only `state` is bounded. Either restore
    a bound on `phase_id` from the definition, or note that it was dropped on
    purpose.

### Should-fix

- **P2. The decision record skips the ticks where the car holds before the
  handlers run.** `uamc_mission/src/practice_mission.cpp:512-532` (Basic
  tracker-startup hold and startup-deadline fault) and `:553-556`
  (Qualification with no steering).
  - **What:** these paths return before any `TaskState` or record is
    published.
  - **Spec:** D1 says "Every tick records each live handler, its proposal and
    the winning reason". The ownership page says "One record per tick".
  - **Fix:** publish a record on these paths with a `run` proposal and the
    reason.
- **P3. The task parameter reaches the nodes only for course-mark tasks.**
  `uamc_bringup/launch/practice.launch.py:298-299`
  (`if basic: standard_parameters['task'] = ...`).
  - **What:** a new registry task without course marks would run silently as
    `obstacle_stop` in authority, mission and stopping assessment. The code is
    unchanged from before, but it now contradicts the registry the plan asked
    for.
  - **Fix:** always pass `task` to the nodes, and keep the
    `settings['parameters']` condition so archived session files compare the
    same.
- **P4. The run machine is computed but never recorded.** This is S2 seen from
  the spec side.
  - **What:** T4 asks for a "run and route machine", but nothing reads or
    publishes `RunMachine`, so a recording cannot show it.
  - **Fix:** carry the run state in `DecisionRecord` (for example as the
    winning reason's context), or log it as a T5 stub.
- **P5. The per-task input table is only partly used.** This is S7 seen from
  the spec side.
  - **Spec:** T3b says "Per-task required-input table replacing `basic_`".
  - **What:** freshness classes and the scan input are data that authority
    never reads.
  - **Fix:** the same as S7.
- **P6. Basic reports `FINISH_IN_BAND` outside the band.**
  `uamc_mission/src/basic_course.cpp:600-602`.
  - **What:** any stop-at-finish hold reports in-band, including the
    fault-when-stopped case. The message contract says "in band awaiting
    dwell". Authority behaves the same either way, but the T6 scorer core will
    read this field.
  - **Fix:** report `IN_BAND` only when the marker is inside the window.
- **P7. Definition-of-done gaps.**
  - **Tests first:** the T3b log says the tests were "written alongside the
    refactor, not red first", and the T4 log doesn't say.
  - **G6:** "Closes G6 *Generic task-state interface*" is still ☐ in
    `docs/development/handoffs/2026-12-06-pre-increment-03-physical-navigation.md:635`.
  - **T3b done-check:** `test-sim.sh all` passing was met by offline rescoring
    and a 6-case recheck, and later by T4's 10 of 10.
  - **Fix:** tick G6. Record the test-first exception, and that the stage-end
    clean gate covers T3b's done-check.

### Nit

- **P8.** The log entries say "see the `T3b:` commit" instead of the hashes
  (`605eed7`, `43f5ced`).
- **P9.** There is no `uamc_sim` README note for `tasks.py`. This becomes moot
  if S1 moves it.
- **P10.** The Qualification window title changed to "UAMC Qualification
  practice". The change is disclosed, but it is outside the no-change scope.
  Accept it on the decisions page or revert it.
- **P11.** `state_sources` names `"lane"`, but `source_history("lane")` can
  never resolve, because the reference is named `lane_tracker`
  (`uamc_authority/src/motion_authority_checks.cpp:117-123`). Use one name.

### Checked and clean

- **Authority inputs:** the lane gate, the course-features and task-state
  joins, the blocker and wait strings, and requests bound to `lane_tracker`.
  Qualification keeps `stop_near_m`/`stop_far_m`. Basic keeps 0.44–0.62 m and
  the 0.35 rad yaw limit, with inclusive bands.
- **Epochs:** a new epoch resets the finish hold and the dwell as before.
  Same-epoch phase or hold changes are refused. A new epoch must begin after
  the last state.
- **`TaskState.handler`:** the owner is fixed per phase, and a fault is a new
  phase (`run`), so the rule that an epoch keeps its handler never trips.
  Neither `score_basic` nor replay reads `handler`.
- **Finish:** `finish_awaited` matches the old
  `phase == STOP_AT_FINISH && hold`, and the dwell stays continuous.
- **Reverse:** still refused at `receive_request` for both tasks. The
  "held neutral" branch can't be reached by either task.
- **Decision record:** one per active tick for both tasks, apart from P2, and
  its `epoch` equals the `TaskState` epoch. T4's done-check, "the decision
  record appears in a recording", is met.
- **Bypass side (D10):** left by default, and the right side is an exact
  mirror.
- **Recording and replay:** the lists are updated, and archived Basic
  recordings still decode and score through `BasicStateView`
  (scorer-compat 13 of 13 at T3b).

## Summary

- **Standards:** 14 findings: 0 must-fix, 8 should-fix, 6 nits. The worst is
  the write-only run and route machine, plus the overlapping state notions
  that T5 and T9–T11 would inherit (S2 and S3).
- **Spec:** 11 findings: 1 must-fix, 6 should-fix, 4 nits. The worst is P1:
  authority accepts a fall in progress across an epoch, which the old gate
  refused.

## Fixes applied

**2026-12-11, R1 (`increment-3`).** Every finding below is fixed, skipped with a reason, or
noted. The decisions page has the matching entry
("Review half 1 fixes"); the user's brief was elegance and simplicity (fewer, clearer
concepts, no speculative generality), so structure with no reader was deleted, not wired up.

| Finding | Outcome |
| --- | --- |
| **P1** progress across epochs | **Fixed.** `order_task_state` refuses a fall in progress in any epoch (`ANewEpochMayNotLowerProgress`, red then green). A task that must restart progress needs an explicit `TaskState` flag authority reads; a higher epoch alone does not excuse a fall. The old `phase > FAULT` bound was dropped on purpose: `phase_id` is task-defined and authority is task-neutral, and `state` (still bounded) is the generic guard. Noted in the rule's comment. |
| **S1** car launch imports `uamc_sim` | **Fixed.** `tasks.py` moved to `uamc_task` (`ament_python_install_package`, `from uamc_task import tasks`). The car launch no longer imports `uamc_sim`. (`uamc_bringup` keeps its `exec_depend` on `uamc_sim` for the sim and replay launches.) |
| **S2, P4** run and route machine | **Deleted** (`RunMachine`, `RouteCursorTracker`, their test). Only `RouteCursor` (edge ID, `s`) remains, in `route_cursor.hpp`, as the input T5 feeds through `HandlerInput::route`. |
| **S3** overlapping state | **Fixed.** Handlers own their phase and state; none writes another's. `BasicPolicy::activate_next` is the one place the course sequence lives, driven by the definition's list. `BasicRunState` shrank to the limits and the conflict area handed from one handler to the next. `BasicDecision::bypass_progress_m` (no reader) and `RunState` are gone. Before and after is in the mission README. |
| **S4** two publishers | **Fixed.** `TaskStatePublisher` publishes `TaskState` and `DecisionRecord` for both tasks and owns the epoch. `course_revision` is a parameter of `make_decision_record`. |
| **S5** narration | **Fixed.** One path: a handler's narrative lives in its proposal; `apply_settlements` revises it there; the tick's line is the narrator's. Qualification's status line now reads it too (its two literals in mission are gone), so the arbiter's combining and narrator choice run in live code for both tasks. |
| **S6** Qualification handler list | **Fixed.** `QualificationPolicy` builds its stack from the definition's list through `make_qualification_handler` and refuses an unknown or empty list. The `has_handler` policy choice in mission stays: it picks which policy class, which two different evidence types need. |
| **S7, P5** unread fields | **Deleted:** `RequiredInput`, `Freshness`, `Input`, `FinishRule::needs_finish_state`. Authority reads `state_sources.empty()` and `course_marks` instead. The Scan input was required of every task already. |
| **S8** source strings | **Fixed.** `uamc::task::Source` (`LaneTracker`, `Camera`, `Scan`) with `to_string`/`parse_source` at the ROS boundary; the definition, authority, the stopping assessment, mission and `BasicCourse` use it. `lane_source` **not renamed**: `DriveRequestV2` and `StoppingAssessmentV2` are decoded by name in archived recordings (`archive.py`), so a rename needs a V3 message. Both `.msg` files now say what the field means. |
| **P2** record on hold ticks | **Fixed.** `publish_run_record`: a `run` proposal with the reason, on the tracker-startup hold, the startup-deadline fault and Qualification's no-steering hold. Test: `FaultsWhenTheStartupHoldReachesItsDeadline`. No `TaskState` is published for those ticks (authority's join sees none, as before). |
| **P3** `task` parameter | **Fixed.** Every node gets `task`; `session.json` keeps `parameters` for course-mark tasks only. Test in `test_effective_session.py`. An unknown task already failed in `load()` before any session is created (test added). |
| **P6** `FINISH_IN_BAND` | **Fixed.** `finish_status()`: `IN_BAND` only while holding at the finish with the marker inside the window, `PROVEN` when finished, else `NOT_REACHED` (unit tests). |
| **P7** definition of done | **G6 ticked** in the [pre-Increment 3 plan](../plans/2026-12-06-pre-increment-03-physical-navigation.md) (the finding named the handoff file; the checklist and grouped overview are in the plan), with a dated note; the review confirms T3a+T3b closed it. The test-first exception for T3b and the clean-gate coverage of its done-check are recorded on the decisions page. |
| **S9** yaw helper | **Fixed with G6 consolidation:** `uamc_assessment/angle.hpp` (`wrap_angle`, `yaw_from_quaternion`) replaces mission's `yaw_of` body, the operator's `heading`, bringup's `yaw_from_quaternion` and `wrap_pi`, and T2's `wrap`. `uamc_assessment` has no dependencies, so `uamc_course` can depend on it without a cycle. The yaw-to-quaternion lines in `nav2_controller_tracker.cpp` remain (listed on the plan). |
| **S10** operator README, include order | **Fixed.** |
| **S11** replay smoke | **Fixed.** `--require-decision-records`; `test-replay.sh` passes it for the recording it generates. A caller-supplied archive may predate the topic. |
| **S12** `title` | **Kept in the definition** (authority prints it in status texts, so the review's "nothing reads it" was wrong); dropped from `tasks.json`, where nothing read it. |
| **S13** `RouteCursor` header | **Fixed** with S2. |
| **S14** source order | **Skipped.** One source today; the order is the enum order, deterministic, and the single-source message does not change. |
| **P8** hashes in the log | **Fixed** (`605eed7`, `43f5ced`, `42a7c93`). |
| **P9** `uamc_sim` README | **Moot** (S1). |
| **P10** window title | **Accepted** on the decisions page: "UAMC Qualification practice" stays. |
| **P11** `"lane"` source name | **Fixed** by S8: one `Source::LaneTracker`; the stale comment is gone. |
