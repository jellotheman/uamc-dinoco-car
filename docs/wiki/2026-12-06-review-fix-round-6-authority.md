# Review fix round 6 on 2026-12-06

On 2026-12-06, the Chief of Staff worker, read-only reviewer, and supervisor
verified the
[Run control B round](../development/plans/2026-12-05-thermo-nuclear-review-fixes.md#round-6--run-control-b--finding-7-large-alone),
covering
[motion authority run-phase ownership (finding 7)](../development/reviews/2026-12-05-v2-thermo-nuclear-review.md#7-medium--motion-authority-stores-one-run-phase-in-many-fields).
The base was `67d5c4b` on `v2`. At acceptance, Round 6 was unstaged.

## Decisions

- **Recorded pre-refactor callback and revision invariants:**
  - `revision_` starts at `1` in `Disarmed`, increments once on `Arm`
    (`Disarmed -> Armed`), `Reset` (`Faulted -> Disarmed`), `Register`
    (`Armed -> Reserved`), intent activation (`Reserved -> Active`),
    completion of `standstill_dwell_`, invalidation of a completed dwell,
    and `revoke()` (single increment even when `finish_dwell_complete` was
    true).
  - `Stop` (and `Cancel`) while `Faulted` keeps `phase_` in
    `Faulted{reason}`, increments `revision_`, and publishes neutral
    `(0.0, 0.0)` with `Faulted::reason`.
  - `tick()` preserves callback ordering: `recheck_finish_dwell` → clock /
    `dt` checks → `blocker(ros_now, !is_active())` → `ready_` → armed
    blocker / backend-session fault → reservation expiry → disarmed
    `backend_session_id` sync → reserved neutral → disarmed / faulted /
    armed neutral → `authorize_run`.
- **Explicit phase variant (`ros2_ws/src/uamc_authority/src/`):**
  Replaced the split `armed`, `faulted`, `fault_reason_`, `pending_run_id_`,
  `reservation_deadline_`, `activated_at_`, `backend_session_changed_`,
  `intent_`, `basic_state_`, `candidate_`, `proven_finish_`, `requests_`,
  and dwell/hold/unmatched timers with
  `std::variant<Disarmed, Faulted, Armed, Reserved, Active>`.
  - `Reserved` owns `deadline` and any early `BasicStateV2` arriving before
    the activating `DriveIntentV2`, transferring `basic_state` into `Active`
    on activation or discarding it automatically on revoke/expiry.
  - `Active` owns all active-run evidence, requests, candidate/proven finish
    assessments, and dwell/hold timers; ending the phase replaces `phase_`
    with `Disarmed{}` or `Faulted{reason}`, discarding all per-run data.
  - `AuthorityStatusV2`, `AuthorizedDriveV2`, and `AuthorityReply` contracts
    are preserved and derived directly from `phase_` on publication.
    Retained terminal result (`revoked_run_id_`, `revoked_outcome_`,
    `revoked_reason_`) is stored separately, updated only when ending a
    `Reserved` or `Active` run, and preserved across `Reset`, `Arm`, and
    `Stop` without a run.
  - Separate checks for source age, receipt age, and clock advancement
    remain unchanged.
- **Expanded authority unit/continuity tests
  (`ros2_ws/src/uamc_authority/test/test_terminal_continuity.cpp`):**
  Added 8 deterministic gtests (`RunPhaseStateMachine` and
  `BasicRunPhaseStateMachine`) covering Stop during registration,
  reservation expiry, readiness blocking and faulting across phases,
  Reset preconditions and Stop while Faulted, retained result survival,
  immediate neutral publication on termination and drive transitions, and
  per-run state disposal across ended runs.

## Evidence

- **Clean ROS Jazzy check (`./scripts/test-ros.sh`):** All 9 ROS packages
  built cleanly; **261 tests passed** (0 errors, 0 failures, 0 skipped),
  including all **25 tests** in `uamc_authority`
  (`test_terminal_continuity`) and all **3 tests** in
  `uamc_bringup` (`mission_authority_contract_test`).
- **Live Gazebo simulation + ground-truth scoring (`./scripts/test-sim.sh all`):**
  - **Qualification (4/4 PASS):** `nominal` (`geometry_pass=true`,
    clearance `0.212m`), `operator_stop` (`outcome=2`), `adjacent`
    (`progress=3.91m`, no obstacle completion), `input_loss` (`outcome=3`).
  - **Basic Heat (5/6 PASS in batch; `blocked` passed probe on retry):**
    `nominal` (`pass=true`, `5.48m`), `uncertain` (`pass=true`, `5.48m`),
    `withheld` (`pass=true`, `0.62m`), `prohibited` (`pass=true`, `2.79m`),
    `stale` (`pass=true`, `1.77m`). `blocked` hit a transient
    `Recorder missing, stale or blocked` startup timeout during the batch
    run; on immediate retry `basic_smoke.py blocked` passed
    (`probe_pass=true`, `outcome=2`, `progress=2.78m`).
- **Independent read-only review (`reviewer`,
  `google-flex/gemini-4-hydrogen-flex:medium`):** Verdict **PASS** —
  verified phase ownership, automatic disposal, ROS contracts, revision and
  callback invariants, and C++ `std::variant` reference lifetime safety.

## Remaining gaps

- Physical vehicle commissioning and actuation remain out of scope; passing
  ROS and simulation checks does not establish physical readiness.
- Round 8 (Operator, finding 9) and Round 7 (Scoring, finding 6, deferred
  until last) remain open.
