# Post-T12 task architecture plan

> **Read this whole file, literally and in its entirety, before acting on any
> part of it.** Do not skim or stop at the first relevant section: the working
> method below, the Current plan, and every dated record after it (step
> results, user decisions, known reds and flakes) all bind the work. A
> compaction summary or handoff that has not read the whole file is not
> enough. Where sections disagree, the newest dated text wins, and the
> Current plan wins over the history below it.

## Working method for Track B (2026-12-13)

The user's standing instructions for working on this plan, collected in one
place so a compaction or handoff carries them. Newer instructions are added
here with a date.

**Roles.**

- The main session is the coordinator (chief of staff). It briefs subagents,
  reviews their branches, merges, runs the sims and records results. It never
  nests a coordinator inside a worker.
- **Each B step has two subagents** (2026-12-13):
  1. **A planner on Opus** writes the step's task plan:
     `docs/development/plans/YYYY-MM-DD-bN-topic.md`, in the style of the
     A3 to A6 task plans. It covers tickets, the files each touches, the
     failing test or identity check written first, the exact test command,
     and the fallback. It adds a row to the plans README table and commits
     the plan on its own.
  2. **An implementer on Sonnet** follows that plan. It ticks each item as
     it lands and stops to report if an item turns out to change behaviour
     or to be bigger than planned.
- Opus is also used for code reviews. Docs passes and fixers use Sonnet.
- **Every brief tells the subagent to read this whole file first**, top to
  bottom, not only its own row (2026-12-13).
- **Every brief** gives context pointers and lets the worker find the
  details itself:
  - AGENTS.md, README.md, docs/README.md and the package READMEs;
  - this plan's Current plan row and its group row;
  - the review and scenario-trace entries.

  It names the skills (`codebase-design`, `tdd`, `diagnosing-bugs`,
  `writing-for-agents`) and Context7 for library APIs. It names the exact
  test command for the change.

**Branches and the shared worktree.**

- Each worker gets its own git worktree and branch from `increment-3`. The
  coordinator merges it into `increment-3`, then removes the worktree and the
  branch.
- Steps that edit the same files run one after another (rule 3). Disjoint
  steps run in parallel.
- `/home/sreer/projects/uamc-increment-3` is shared with the car
  commissioning session (Track A). Never stage, revert, stash or reformat its
  files. Commit with explicit paths only.
- If its uncommitted files block a merge, ask the user to have them
  committed. Then rerun the step's identity test on the merged result.
- Never push without the user's approval. Approval covers one push only.

**Machine and runs.**

- At most one build or one Gazebo at a time:
  - Parallel workers build only their own packages, with `UAMC_BUILD_JOBS=2`
    and `--ctest-jobs 2`.
  - A Python-only worker reuses an existing install
    (`~/.cache/uamc-ros-ws/<hash>/install`), puts its source first on
    `PYTHONPATH`, and does not build.
  - Workers never run Gazebo. The coordinator runs the sims after merging,
    one at a time, on ROS domain 50 (never 97), and stops the daemon after.
- **Every run is visible to the user:**
  - Every build, test, sim, rescore and pytest goes through
    `./scripts/run-logged.sh LOG COMMAND...`, with LOG at
    `~/.local/state/uamc/runs/HHMM-<step>-<what>.log`.
  - The user watches with `tail -F ~/.local/state/uamc/runs/*.log`.
  - Never start watcher, polling or `until pgrep` loops. Use one background
    task per run, which notifies when it exits.
- **Checks match the change size:**
  - a change's own unit test first;
  - then `--incremental` tests of the touched packages;
  - then the step's named sim cases on one reused install;
  - the full gate only at B14.
- **Failures:**
  - Run a failing case alone once to tell load from a real failure. The user
    may waive this rerun.
  - Record known flakes without chasing them:
    - `ekf_synthetic_test` under load;
    - `test_terminal_continuity` and `mission_authority_contract_test` in
      the parallel pass;
    - Basic `stale` and `prohibited` receipt timing;
    - the authority join blip;
    - the recorder starting without the perception topics ("Recorder
      missing, stale or blocked"), which still needs an owner before B14.
  - Resolved (2026-12-14): `route_reference_config_test` is green again.
    The car's physical radius is re-measured at 0.486 m (±750 µs span);
    `reference.yaml` stays at 0.411 m by user decision (accepting saturation
    on the four tightest Intermediate turns) and the test checks that contract.
- **Evidence and identity checks:**
  - Evidence goes in
    `~/.local/state/uamc/rewrite-delivery/increment-03-evidence/<step>/`.
  - The B1 `score.json` files are the identity baseline. Rescore a recording
    offline with the speed-wiki recipe (§2) instead of rerunning a sim
    whenever the question is about the scorer.

**Records and reports.**

- Each step's result is appended to this file as a dated section, with its
  commits, checks and anything unverified. Earlier text is never deleted;
  superseded text is marked.
- Reports to the user are short: the outcome first, then any decision
  needed, in plain words. They say what is sim-only and what is on the car,
  and end with a list of every check run and its result.
- Qualification and Basic behaviour do not change, the speed does not
  increase, and nothing in Track B counts as physical evidence.


**Status (2026-12-13).** Planned follow-up. Stage C T12 fixes are underway.
The planning snapshot is `inc3-stage-c` at `10e604e`, with the architecture
review update in the worktree. Use the eventual T12 closeout checkpoint to
start implementation.

*Superseded 2026-12-13: the status above is history; see [Current plan](#current-plan-overhaul-2026-12-13).*

## Current plan (overhaul, 2026-12-13)

**This section is the plan.** Written at `7fdb9e8` on `increment-3`. Every
section below it is the history that led here and stays as written. Where
they disagree, this section wins. Sources: the
[architecture review](../reviews/2026-12-13-increment-03-task-architecture.md)
(D-1 to D-11, sections 6 to 8), the
[scenario trace](../reviews/2026-12-13-scenario-trace.md) (gaps S-1 to S-38)
and the user's answers recorded at the end of this file (Q-1 to Q-10). All
groups are accepted by the user; no question is open.

### Two tracks

- **Track A, the car, for the event (16 to 18 December 2026).** It runs in
  the car commissioning session. The car runs a **tagged commit**; sim work on
  `increment-3` reaches the car only when the tag is moved after a car
  re-check of what changed.
- **Track B, simulation, on `increment-3`.** It fixes the shortcuts left by
  the increments and builds what the Semifinal needs, so the Semifinal
  increment is mostly running the whole circuit and proving it. Its last
  car-facing groups (GP, GV-b) bring route tasks to the car.

The order is by dependency. It is not a promise about dates: Track A has
priority for car time before the event.

### Rules (unchanged, from "How the plan is made not to fail" below)

1. Green start. 2. Proof chosen by kind of change (identity check for a
neutral move, failing test first for a behaviour change). 3. One group, one
commit series, one revert; groups that edit the same files run one after
another. 4. Stated fallback: run a failing case alone once, then fix within
the group or revert it. 5. No group waits silently on a decision. 6. New
features are data-gated, so tasks that do not declare them run today's path.

**How to work on these steps** (who plans, who builds, logging, merging, shared worktree): see [Working method for Track B](#working-method-for-track-b-2026-12-13) at the top of this file. Read it before starting or resuming any step.

Checks follow the [cheap-check ladder](../../wiki/2026-12-13-sim-feedback-speed.md):
a change's own unit test first, then `--incremental` package tests, then the
named sim cases on one reused install. The full gate runs once, at B14.

### Track A: the car

| Step | Group | What | Gaps | Check | Fallback | After |
| --- | --- | --- | --- | --- | --- | --- |
| A1 | Commissioning | A6-phys T9 camera calibration, T10 actuator sweep, calibrations into the repository, T11 Qualification, T12 RPP ([runbook](../../guides/car-commissioning.md)). | — | As in the runbook. | As in the runbook. | U4, C1 (done) |
| A2 | **GK** car run safety and operation | (a) Confirm S-25 first. If it is real, authority faults a run whose measured motion does not follow the command for a set time, so releasing the cutoff cannot restart a run. (b) Command-line Arm, Start and Stop on the Pi (S-26). (c) Placement aid and an event-day section in the runbook: launch, Arm, Start, turnaround, cutoff ownership (S-31, walkthrough gap 7). (d) Tag the car's commit. | S-25, S-26, S-31 | Unit test first for (a): commanded forward, measured zero, fault after the window; cutoff released with no new Arm gives no motion. Then wheels lifted on the bench. CLI launch test. | Revert (a) and keep the runbook rule: cutoff stays pressed until a fresh Arm. | A1 T11 |
| A3 | **GV-a** Basic on the car | Allow `basic_heat` in the physical launch with its white marks and LiDAR zones (S-35). | S-35 | Launch tests, then a supervised Basic run on the taped course: stop line, crosswalk with the doll, obstacle bypass. | Qualification only at the event. | A2 |
| A4 | Car checks | C2 slowest speed forward and reverse, C3 camera on real props, C5 detector on the Pi CPU, as car time allows. C3 and C5 feed B11. | S-7 (latency) | As in the umbrella plan. | Record and carry. | A1 |

### Track B: simulation, in order

Sizes: S under a day, M one to three days, L more.

| Step | Group | What | D / AR / S | Kind | Check (pass) | Fallback | After · alongside |
| --- | --- | --- | --- | --- | --- | --- | --- |
| B1 | **G0** baseline | Clean `test-ros.sh`; on that install `test-sim.sh qual`, `basic`, `signal`, `roundabout`, `parking`, `intermediate`; save and rescore each recording to a baseline `score.json`. Docs pass: stale `verification-validation.md:158-161`, the README status. | AR0; stage C close §2 | Evidence | Every case passes, or a failure reproduces alone and gets its own diagnose ticket. | A real failure is fixed first if a later group touches its path. | — · M |
| B2 | **G1** permission loss | Commit to entry at the stop point (Q-2), for signals and stop lines held short of a crosswalk. | review 7.2; S-14 | Behaviour | Failing unit cases first; then `signal` all cases and `intermediate nominal`. | Revert; the overlay places no hold short of a crosswalk on scored routes. | B1 · S |
| B3 | **G2** scorers | Shared scorer geometry in `scorer_core.py`; mission numbers recorded in the session settings and read by scorers; one return tolerance of 0.06 m (Q-6); a lane-departure verdict on route tasks, "wheels fully outside the lane" (S-32). | D-10; S-32 | Neutral, then one new verdict | Rescore of every B1 recording is byte-identical before the new verdict; the new verdict has its own fixture. | Revert (no runtime effect). | B1 · alongside B2 to B4; S |
| B3' | **G3** launch by table | One table per task; `route` flag from `tasks.json`; bay and matcher gap in the manifest; registry `start_id` as the default; stale comment fixed. | D-7; AR1 | Neutral | Characterisation test written first passes unchanged; `test-sim.sh course`. | Revert. | B1 · alongside B3; S |
| B4 | **G4** mission moves | Route types to `route_evidence.hpp`; one `TaskState` helper; Basic reads zones through `zone_observation`; one bypass-departure test; `TaskRunner::live_as<T>()`. One commit each. | D-3, D-5 reader, D-6 part, D-9, D-11; AR4 part | Neutral | Mission and authority unit tests; `qual`, `basic`, `intermediate` rescores match B1. | Revert per item. | B2 · M |
| B5 | **GS-a** sim props | A pedestrian with a body that the scan sees; zones that become occupied *from* a time. Needed by B7 to B9 checks. | S-12, S-13 | Sim only | `uamc_sim` pytest; `test-sim.sh course`. | Revert. | B1 · alongside B4; S |
| B6 | **G5** repeat visits | Guard in mission and scorer first; then one handler and one verdict per visit (Q-3). Guards for a crosswalk or stop line inside a bypass stretch (S-17); a ring zone per roundabout entry (S-20). | D-2; AR2; S-17, S-19, S-20 | Behaviour on new data | Two-pass fixture route: ordered steps and distinct verdicts; a missing second pass fails. Current routes unchanged (unit case). | Revert to the guard alone. | B4 · M |
| B7 | **G6 + GC** one steering choice, the maneuver seam and the costmap | Publish the arbiter's steering with the hold freeze; one path interface for bypass and parking (Q-4); the bypass reads clearance from `/local_costmap` and RPP checks collisions against it; authority keeps its own scan check; mission holds with a reason for an obstacle outside a bypass stretch (S-16); no bypass of a detected car until the Finale's overtake (S-29 guard). | D-6; AR3; S-16, S-29, S-37 | Behaviour | Failing unit tests first (freeze, no-steering hold, costmap clear, blocked and stale); then `intermediate nominal`, `parking`, `signal`, `roundabout`, the bypass blocked-return case, and one run with `tracker:=rpp`. | Revert; stage C steering and scan test stay. | B6 · L |
| B8 | **GL** lane source on route tasks | Lane camera on painted edges, course reference in junctions, the ring and bays; recorded handoff; stale lane falls back to the course reference with a reason. Lane correction of the sideways position in the matcher (S-8). Roundabout entry latch checked against snaps (S-21). Camera stop-line distance wired on routes, used once the stop-bar answer is in (S-22). Policy for dead reckoning on long gaps (S-23). | D-4; AR7; S-8, S-21, S-22, S-23 | Behaviour on new data | Unit tests first; `signal`, `roundabout`, `intermediate nominal` with the lane source declared and one case with the lane observation dropped; `qual` and `basic` unchanged. | Revert; route tasks keep the course reference. | B7 · M |
| B9 | **G7** rules | (a) Crosswalks stop first, then go on a fresh clear view; zones widened to the kerb (Q-1; D-5; S-10, S-11). (b) Speed zones from the overlay: an always-active speed handler, front bumper in, rear bumper out, authority's limit as the ceiling, and a speed-zone scorer verdict (Q-5; D-1; AR5; S-18, S-32 part). (c) Authority checks the bay finish itself (Q-7; D-8; AR6; S-34 part). | D-1, D-5, D-8; AR5, AR6 | Behaviour | Each item: failing test first; (a) `intermediate` all cases with the pedestrian of B5; (b) a zone spanning a hold and a bypass, held through both; (c) right bay passes, wrong bay, pose out of band, stale pose and broken dwell refuse; `parking` and `intermediate`. | Revert per item. | (a), (b) after B8; (c) after B3' · M each |
| B10 | **GR** run limits and readiness | Tasks declare the capabilities they need; authority refuses Ready when only a placeholder or the sim truth observer provides one (scenario trace §5). Camera required on route tasks (S-24). Run deadline (S-27). Give-up rules for holds that never end (S-15). Unknown overlay rule types refused (S-38). Start light bound once the officials answer (S-33). | S-15, S-24, S-27, S-33, S-38 | Behaviour | Unit tests per refusal; `qual` and `basic` unchanged; one route case per new refusal. | Revert per item. | B9 · M |
| B11 | **GP** car perception adapters | Sign and bay landmarks for the matcher (S-3); detected pedestrians and cars turned into crosswalk, ring, junction and bay occupancy (S-4 to S-6); one writer per observation topic (S-9). Then the detector-in-the-loop Intermediate run with the truth observer off. | S-3 to S-6, S-9; stage C skipped run | Behaviour | Unit tests per adapter; `intermediate` with `detector:=true observation:=true` and no truth producer. | Revert per adapter; the task refuses Ready (B10) on the car. | B10; uses C3 and C5 data · L |
| B12 | **GV-b** route tasks on the car | Physical launch allows route tasks and starts the matcher, detector and observation node; the Pi adapter allows reverse during parking (S-1, S-2, S-7, S-34). Then car checks C4 (route drive) and parking on the car. | S-1, S-2, S-7, S-34; AR8 | Car | Launch tests; then C4 on the taped course with the user present. | Car keeps the tag; route tasks stay sim-only. | B11, A2 · M |
| B13 | **GS-b** full course | Overlay for the whole arena, checked against the paint; a Semifinal loop route run twice back to back (S-36, scenario 14). | S-36 | Data and sim | Paint checks; one loop run twice with one result each. | Revert the overlay. | B9 · M |
| B14 | **G8** integrated gate | Clean `test-ros.sh`; every sim mode the groups touched plus `qual` and `basic`; replay; scorer compatibility if archived scorers changed. Tick the coverage table below with commits. | AR9 | Evidence | All pass, or each failure reproduced alone with an owner. | Revert the failing group. | B1 to B13 |
| B15 | **GF** Finale | Mid-run closures and detours (S-28), a random start (S-30), following and overtaking through the B7 seam. | S-28, S-30, S-29 rest | Behaviour | Its own plan. | — | Increment 5 |

### Questions for the officials (16 December practice slot)

Traffic side and where the stop bars are painted (D10, S-22); whether the car
must wait for a pedestrian standing beside a crossing; the start procedure and
start light (S-33); the time limit; whether Stop or the cutoff counts as an
intervention; speed-zone positions and limits; the bus-lane and fog rules.

### Optional

The overhead map draws the real paint under the graph (operator display only).

### Coverage: every finding has one owner

| Finding | Owner |
| --- | --- |
| D-1 | B9 (b) (done in sim) |
| D-2 | B6 |
| D-3 | B4 |
| D-4 | B8 (sim), B12 C4 (car) |
| D-5 | B4 (reader), B9 (a) (rule, done in sim; separate handlers/scorers remain) |
| D-6 | B4 (`live_as`), B7 |
| D-7 | B3' |
| D-8 | B9 (c) (done in sim; shared localisation pose) |
| D-9 | B4 |
| D-10 | B3 |
| D-11 | B4 |
| AR0 · AR1 · AR2 · AR3 | B1 · B3' · B6 · B7 |
| AR4 | B4, B7, B9 (a) (stop-first verified in sim; car producer B11) |
| AR5 · AR6 · AR7 · AR8 · AR9 | B9 (b) (sim hold and bypass verified) · B9 (c) (sim bay check verified) · B8 · B12 · B14 |
| Review 7.2 | B2 |
| S-1, S-2, S-7, S-34 | B12 (S-7 latency: A4 C5; S-34 also B9 (c), C2; B9c part closed in sim) |
| S-3, S-4, S-5, S-6, S-9 | B11 |
| S-8, S-21, S-22, S-23 | B8 (S-8 closed by the 2026-12-14 replay diagnosis, T4 stays reverted; S-21 fixed in `f7e1b9c`, sim verified in B9a; S-22 wired, off) |
| S-10, S-11 | B9 (a) (done in sim; kerb strip provisional) |
| S-12, S-13 | B5 (S-12 scan hits verified in B9a `kerb_pedestrian`) |
| S-14 | B2 |
| S-15, S-24, S-27, S-33, S-38 | B10: S-15, S-24, S-27 and S-38 closed in sim (`185500d`); S-33 awaits 16 December officials. |
| S-16, S-29 (guard), S-37 | B7 |
| S-17, S-19, S-20 | B6 |
| S-18 | B9 (b) (practice zone verified in sim) |
| S-25, S-26, S-31 | A2 |
| S-28, S-30, S-29 (rest) | B15 |
| S-32 | B3 (lane departure), B9 (b) (speed verdict verified in sim) |
| S-35 | A3 |
| S-36 | B13 |
| Costmap decision, traffic side | B7; officials' answer then B8 |

## Goal and starting point

Prepare the routed task stack for the Semifinal's continuous run, speed
zones and per-event trace (REQ-COMB-01–03). Give the Finale's following and
overtaking work interfaces it can reuse (REQ-FINAL-01–02). Preserve the
Qualification, Basic and Intermediate results while those paths evolve.
The first combined-route proof can use a small simulation fixture with the
required interactions. The full Semifinal route, moving-traffic perception
and Finale behavior belong to their heat plans.
[Architecture review](../reviews/2026-12-13-increment-03-task-architecture.md) ·
[System requirements](../../design/system-requirements.md)

After T12 closes, record the branch, tested commit and evidence paths below.
Recheck D-1 and D-3 first. The snapshot already has grouped crosswalk and
signal steps (`9aa8a01`), route stop-line handling (`6604499`) and a wider
simulated lamp range (`10e604e`). The stop-sign event, static obstruction
and upstream signal hold are being addressed in T12. Use the closeout
evidence to decide what work survives here, especially any route bypass,
maneuver tracking and scorer changes. Keep the T12 detector, replay and
other open items with their current owners in the umbrella plan.
[T12 closeout findings](../reviews/2026-12-13-increment-03-task-architecture.md#4-t12-closeout) ·
[Increment 3 plan](2026-12-10-increment-03-intermediate-heat.md#stage-c-intermediate-capabilities-sim-provable)

| Checkpoint | Evidence to record | Done |
| --- | --- | --- |
| Planning baseline | `inc3-stage-c` at `10e604e`, plus the worktree review. Used to draft the tickets below. | ☑ |
| T12 closeout | Closeout branch and tested commit, handoff, simulator and replay results, and any open items retained in the umbrella plan. | ☐ |
| Review reconciliation | T12 changes and evidence mapped to D-1–D-11. Update ticket scope and mark any work proved by the closeout. | ☐ |

## Scope and inherited gates

- **Keep the upgrade incremental.** Reuse the existing course model, task
  registry, mission runner, tracker, authority and scorer. Start with
  one runtime consumer of each change, then move the other callers
  while the old and new paths can still be compared.
- **Preserve established behavior.** Qualification and Basic keep their
  run outcomes, authority behavior, speed profiles and archive support.
  Intermediate keeps the T12 closeout behavior and tolerances unless a
  ticket specifically changes them with a corresponding regression case.
  Exercise any change to a recorded format against an older recording
  and a recording produced by the new code.
- **Keep motion authority independent.** The mission and arbiter propose
  motion. Authority retains the final live-input, standstill, stopping
  and reverse checks. No speed increase or physical actuation work is
  part of this plan. C1–C5 and the inherited U4 and A6-phys prerequisites
  stay with the umbrella plan.
- **Use the existing evidence types.** The combined sim fixture can
  use truth observations to exercise behavior. A scorer can check
  the recorded trajectory against independent truth. Perception and
  physical readiness still use their separate gates.

The scenario table below follows arc42's approach of specifying a situation,
trigger and measurable response. Record consequential interface choices in
the existing decisions log with their context, status, choice and consequences.
[arc42 quality scenarios](https://docs.arc42.org/section-10/#102-quality-scenarios) ·
[GDS architecture decision guidance](https://gds-way.digital.cabinet-office.gov.uk/standards/architecture-decisions.html)

## Context for implementation

- **Always.** Read the project's required READMEs, the [Increment 3 context
  packet](2026-12-10-increment-03-intermediate-heat.md#context-ingestion-read-first-in-every-session),
  the latest [handoff](../handoffs/README.md), the T12 closeout evidence,
  the architecture review and this plan.
- **By area.** For route and scoring work, read IF-COURSE, the course and
  bringup READMEs and T6. For mission and authority, read IF-REFERENCE,
  IF-STATE and IF-RUN, the package READMEs and the D1/D4 decisions. For
  crosswalks and lane evidence, add IF-OBSERVATIONS and the perception and
  localization READMEs. For parking, add D7 and T11. Use the
  [interface contracts](../../design/interface-control.md) and
  [decisions log](../../wiki/2026-12-10-increment-03-decisions.md).
- **History.** Use the review's `ce33c21` baseline and the T12 closeout diff
  when an older behavior or scorer verdict needs explanation.

## Tickets

Each ticket names its finding, prerequisite and observable done-check.
Size is for sequencing. **S** is about one focused session, **M** is
several sessions, and **L** should be split at a reviewable checkpoint
when the closeout diff shows how much work remains.

| # | Ticket and owners | Finding or requirement | Depends on | Done when | Size | Done |
| --- | --- | --- | --- | --- | --- | --- |
| **AR0** | **Pin the closeout and reconcile the review.** Read the T12 commit range, handoff, and saved evidence. Map completed bits to the follow-up tickets and pin representative recordings and their verdicts. | T12 baseline, all findings | T12 closeout | Branch and tested commit recorded. Each of the three T12 items has a linked outcome, and the remaining scope of AR1–AR9 reflects the checkout. | S | ☐ |
| **AR1** | **Resolve the routed task setup once.** `uamc_task`, bringup and course matcher. Give task capabilities and defaults one owner, resolve legitimate scenario overrides, and record the effective start, route, bay and relevant tuning. | D-7, IF-COURSE, REQ-ROUTE-01 | AR0 | Launch tests cover matching start for spawn and matcher, effective route and bay, and invalid or conflicting assignments. Existing route scenarios retain their effective setup. | M | ☐ |
| **AR2** | **Bind and score every route visit.** Course, mission and bringup. Separate feature identity from its visits and carry the resolved list into recording and scoring. | D-2, D-10, REQ-COMB-03 | AR0 and AR1's resolved setup for launch wiring | A repeated signal and a repeated roundabout bind in order and receive distinct verdicts. Cover an omitted or wrong second visit and the parking cutoff. Older recordings stay readable. | L | ☐ |
| **AR3** | **Track a common maneuver reference.** Mission and tracking. Start from the post-T12 bypass and parking paths, including frame, direction and validity. | D-6, IF-REFERENCE, REQ-FINAL-02 groundwork | AR0 | Bypass and parking use the same reference interface. Tests preserve holds, single path ownership, missing-reference behavior and the standstill-to-reverse gate. | M | ☐ |
| **AR4** | **Share routed Basic rule logic where it matches.** Mission, perception and scorers. Keep stop and yield policy explicit and carry over T12 behavior and scored events. | D-3, D-5, D-10, D-11, REQ-BASIC-01–03, REQ-ROUTE-05 | AR0, AR3 for bypass handoff, AR2 for resolved event scoring | One recording covers the required stop, crossing and static bypass. Unavailable evidence and prohibited or blocked passing have explicit verdicts. Basic keeps its prior behavior. | M | ☐ |
| **AR5** | **Carry a speed constraint across route steps.** Mission, course and scorer. Make one speed-zone example exercise the arbiter and decision trace through a hold and maneuver. | D-1, D-9, REQ-COMB-01–03, REQ-FINAL-01 groundwork | AR2 visit keys, AR3 maneuver interface | Independent speed and position evidence show compliance at entry, across the handoff and at exit. A replay can trace both the applicable constraint and the selected reason. | L | ☐ |
| **AR6** | **Verify bay finish independently in authority.** Authority, mission and scorer. Evaluate the assigned bay with a current pose and shared finish tolerances. | D-8, D-10, IF-RUN, REQ-ROUTE-04 | AR1 bay assignment | Correct bay and pose complete after dwell. Wrong bay, pose outside tolerance, stale pose and interrupted dwell refuse completion. Parking and Intermediate run through the new check. | M | ☐ |
| **AR7** | **Exercise lane evidence and reference handoff in sim.** Localization, mission, perception and authority. Use a painted-to-course transition when a lane steering source is justified. | D-4, D-11, IF-REFERENCE, IF-STATE | AR0 and AR3 for shared reference changes. Use available C3/C4 measurements to choose the vehicle-facing policy. | Lane evidence is qualified independently of steering selection. A representative handoff and stale input have documented simulated outcomes. | M | ☐ |
| **AR8** | **Qualify lane evidence on the car.** Use the existing C4 drive and C3 observations to validate the assumptions behind AR7. | D-4, C3/C4 | C4 commissioning and user go-ahead. AR7 for validating any new source handoff. | Record lateral and heading error, correction behavior, and any reference handoff on the car. Record what remains provisional. | Car | ☐ |
| **AR9** | **Review and verify the integrated simulator change.** Use a clean build and one shared combined-route recording for behavior, scoring and replay. | D-1–D-11 disposition, REQ-COMB-01–03 groundwork | AR1–AR7 in the agreed sim scope | Run the integration checklist, record tested commit and evidence, and carry forward the vehicle and heat-specific work. | M | ☐ |

### Definition of done (every ticket)

1. Check the ticket's assumptions against AR0 and start from the smallest
   fixture that could prove the change. When behavior changes, capture the
   failure or old behavior before editing, then exercise the normal entry
   point after editing.
2. Run the ticket's focused unit, launch, scorer or sim cases. For changes
   to evidence age, frame, run identity or release, include a case that
   rejects stale, wrong or missing input.
3. Document changed interfaces, defaults and failure behavior at the owner.
   Record and replay any added topic. If a recorded payload changes, show
   the compatibility path with a fixture from the closeout baseline.
4. Record the check results, tested commit and evidence path with the
   ticket. For an architectural choice, add a dated note to the decisions
   log describing the choice and its consequences. Tick a ticket with
   the commit or evidence that proves its done-check.

## Order

| Work | Ordering and handoff |
| --- | --- |
| Start | **AR0 → AR1 and AR2.** Use a minimal two-pass fixture early in AR2. Hook it to launch once the resolved task settings exist. |
| Maneuvers and routed rules | **AR0 → AR3 → AR4.** AR3 can start with the actual T12 paths while the planned visit format is being settled. Wire AR4 scoring to AR2 as soon as it can identify the affected visits. |
| Semifinal composition | **AR2 + AR3 → AR5.** Add one speed zone over a hold and maneuver handoff. Reuse that recording for event trace, playback and back-to-back run checks. |
| Parking authority | **AR1 → AR6.** Use the same resolved bay assignment and keep this reviewable on its own. |
| Lane evidence | **AR7 → AR8** for final handoff validation. Feed earlier C3/C4 observations into AR7 when available. Sim integration can finish while venue evidence is pending. |
| Closeout | **AR1–AR7 → AR9** for the agreed sim scope. Record AR8 with C4. Carry forward any work that still needs the car or an actual later-heat rule. |

## Design and implementation notes

### AR1–AR2 · Routed task setup and feature visits

**D-2, D-7 and the binding part of D-10.** Start with two visits to the same
signal or roundabout feature in a small test route. Extend the existing
per-pass binding pattern from crosswalks and T12 stop lines. Give each
occurrence a stable key from its feature ID and route visit, with route
position and only the data the handler and scorer need. Add stop lines,
crosswalks and the parking cutoff to the same resolved event list as each
consumer is wired in.

Use `uamc_task` for task capabilities and default start IDs. Resolve
scenario route, start overrides, bay and relevant tuning once during
bringup and record the effective values. Use the same start for spawning
and localization. Keep pose geometry in the course overlay and case
schedules in simulation. Replace the special cases in `ROUTE_TASKS` as
the equivalent resolved fields take over. Export the bindings with the
planned route for the scorers to select events. Scorers still judge each
event from independent truth and retain an input path for older recordings.
Record the effective crosswalk release window if scoring consumes it, so
mission and scorer use the same declared value.

**Done.** Existing launch cases resolve their expected route, start and
bay. Missing or ambiguous bindings give a clear diagnostic. A repeated
feature creates ordered, distinct mission steps and distinct scored
verdicts. A scorer fixture catches a missed or wrong second pass. Test
cutoff behavior at parking and regress the one-pass fixtures and archive
compatibility where the legacy scorers are touched.

### AR3–AR4 · Maneuver tracking and routed Basic behavior

**D-3, D-5, D-6 and the stop-target part of D-11.** Check the T12 route
bypass first. Use its actual path and the parking path as the two callers
of one maneuver reference interface. Carry reference, frame, direction
and validity to the existing tracking seam. Have the arbiter select at
most one path owner while all active speed caps and holds still apply.
Preserve live bypass clearance checks, parking's bay-frame tracking and
the existing standstill and reverse gate. Stop on an unavailable required
reference and record the reason.

Use the existing stop target and zone evidence types to share the rule
logic reached by real callers. Preserve the Basic and route crosswalk
policies as explicit settings while the applicable competition rule is
unconfirmed. Test the distinct release behavior through one rule
interface if it can express both. Reuse zone parsing and scorer checks
where coverage, freshness and boundary semantics match. Select the
routed task's terminal event through its finish rule. Preserve standalone
Qualification and Basic adapters and archive contracts. Move route
evidence out of the signal header when another handler needs it.

**Done.** One run exercises a stop-line release, a crosswalk and a legal
route bypass with a return to the lawful lane. Prohibited passing, blocked
return or lost evidence produces a hold or an explained early result.
Standalone Basic retains its stop and crossing behavior. Parking still
tracks its reverse plan, respects direction changes at standstill and
holds for an unavailable bay. Add focused tests for the changed path
handoffs and run their simulation cases.

### AR5 · Concurrent constraints and trace

**D-1 and D-9.** Use a speed zone overlapping a signal or a bypass as
the first consumer. Extend `TaskRunner` so an applicable range constraint
can contribute across sequenced groups. Reuse the arbiter's minimum cap,
strongest hold and single path owner rules. Use the route cursor for zone
entry and exit and define behavior for unavailable or corrected progress.
Use `DecisionRecord` for concurrent proposals and reasons, and the
resolved visit keys from AR2 to correlate verdicts. Keep `TaskState`
as the selected handler and phase used by the authority join. Extend the
existing publisher for common fields needed by the trace, preserving
Basic's numeric phases and epoch semantics. Use the existing message fields
where they carry the trace, and version recorded data if a format change
is needed.

**Done.** A cap applies at zone entry, survives a hold and maneuver
handoff, and clears after exit. A stale route position or a correction
across the boundary cannot clear an applicable cap early. An independent
scorer verifies speed and position. The recording distinguishes repeated
passes, shows the winning constraint and preserves a single run identity
and result across holds and back-to-back starts. Use the same constraint
interface for following when Increment 5 has a qualified observation.

### AR6 · Independent bay finish

**D-8 and the geometry part of D-10.** Give authority the resolved bay
assignment and a current full pose in a frame where it can check the bay.
Use the shared bay finish tolerances. Route distance alone cannot verify
lateral position or heading. Have authority compute its own finish
verdict while keeping its existing joined evidence, zero command and
standstill dwell. Mission still owns approach and parking behavior. Keep
scorer truth independent. Move a shared scorer geometry primitive when
parking and crosswalk callers can preserve their touching-edge semantics
with explicit tests.

**Done.** Authority accepts completion for the correct bay within
tolerance after measured standstill and refuses wrong bay, out-of-band
position or heading, missing or stale pose and interrupted dwell. Run
parking and Intermediate cases. Use this check before physical parking,
alongside the existing C1/C2 commissioning gates.

### AR7–AR8 · Lane evidence on a route

**D-4 and the remaining D-11 items.** Keep lane-derived lateral and heading
correction distinct from choosing an active steering reference. Use the
C4 route evidence and C3 marking observations to identify where lane
evidence is usable. If the route needs a lane-derived steering reference,
add one painted-segment example with a transition to a course-only
junction and back. Bind source selection and freshness through the
existing reference and authority interfaces. Exercise changes to the
stop-target inputs here only if the selected route source provides the
needed camera evidence. Keep the standalone sim route driver for matcher
coverage while it has that caller.

**Done.** Simulation covers the painted-to-course handoff and a stale or
missing lane observation with its expected hold or qualified fallback.
C4 records lateral and heading error, localization corrections and
reference behavior before this is claimed for the car. Confirm the camera
stop-distance input and retire any displaced adapter only after its
replacement is exercised.

## Decisions to settle during the tickets

Record each decision with the chosen rule or interface, the evidence
that changed the choice, and the effect on existing callers. Use the
proposed direction to start the smallest experiment.

| Decision | Proposed direction | Settle with | Done |
| --- | --- | --- | --- |
| Effective task settings and visit identity | Keep capabilities and defaults in the task registry, poses in the overlay and scenario overrides at bringup. Scope visit identity to the bound route and bind repeated visits explicitly. | AR1/AR2 launch and two-pass fixtures. Check how an older recording without resolved visits is scored. | ☐ |
| Maneuver reference and failure behavior | Use the actual bypass and bay requests to decide the reference payload and when tracking failure withdraws motion. Preserve independent authority and the existing hold and reverse rules. | AR3 tests for a prospective path, active path, and disappearance of the required path. | ☐ |
| Clear-crosswalk release | Preserve the Basic full stop and routed yield rules while the competition rule is unresolved. Share clearance interpretation only for inputs with the same observation semantics. | AR4 behavior tests for occupied, uncertain and clear cases. Record the applicable organizer rule if confirmed. | ☐ |
| Constraint lifetime and recorded state | Retain the selected handler and epoch contract. Record each applicable constraint and correlate events with their visit keys. Decide how route corrections affect activation and release. | AR5 hold, handoff, stale-progress and replay evidence. | ☐ |
| Bay finish pose source | Use the assigned bay, a fresh frame-qualified full pose and shared tolerances. Make the authority's verdict independent of the mission decision, including its own dwell check. | AR6 tests for frame and age, wrong bay or pose, and a broken dwell. | ☐ |
| Lane observations and steering source | Choose lane-derived localization corrections and active steering independently. Make any steering handoff explicit per segment with a qualified fallback or hold. | AR7 simulation and C3/C4 evidence in AR8. | ☐ |

## Acceptance scenarios

Use deterministic tests for route and rule edges. Use Gazebo for interactions
that depend on the driven trajectory, and replay for recorded state and
verdicts. Record selected speeds, tolerances and source timeouts from
the tested profile alongside each run.

| Ticket | Situation and trigger | Observable response | Evidence |
| --- | --- | --- | --- |
| AR1–AR2 | A scenario overrides the default start and visits the same controlled feature twice. | Spawn and matcher use the same effective start. Mission and scorer agree on two ordered visits. Replacing or omitting the second yields a second-visit failure. A later feature beyond the task finish is outside the event list. | Launch integration test, route and scorer fixtures, saved effective settings. |
| AR3–AR4 | A routed run clears one intersection and one crossing, then reaches a permitted obstruction. Replay variants with an occupied crossing, prohibited bypass and loss of clearance on return. | A full stop is visible before the stop line and release follows clearance. The legal bypass returns without contact. Every refused branch shows a hold or an explained early result, with no unsafe departure or return. Standalone Basic keeps its established outcomes. | Handler tests and combined simulation trace with scorer verdicts. |
| AR5 | A speed zone starts before a signal hold and continues across a maneuver. Route progress then goes stale or corrects near the exit. | Speed meets the declared limit and tolerance through zone entry, restart and maneuver. An uncertain exit cannot clear the applicable cap. The record explains the dominant hold or cap and shows one result per run in two back-to-back starts. | Arbiter or runner tests, independent speed/position score and isolated replay. Include another valid phase or placement. |
| AR6 | Mission requests finish with an in-band pose, then test a pose outside the position or heading tolerance, a different bay, stale or untransformable pose and motion during dwell. | Only the in-band, current pose at the assigned bay with continuous measured standstill gives completion. Invalid evidence interrupts qualification and leaves a reason. | Authority contract tests, parking cases and Intermediate recording. |
| AR7–AR8 | Paint ends at a course-only movement and resumes afterward. Exercise missing or stale lane data and route localization loss. | During the handoff, the recorded source and authority state agree. The vehicle holds or uses the declared qualified fallback. Report lateral/heading error and correction behavior separately from steering choice. | Sim reference and launch tests, route recording with injected odometry error, then the C4 vehicle record. |
| AR9 | Re-run representative Qualification, Basic and route tasks using the integrated change. | Baseline outcomes match. Any intended change is tied to a ticket and a test. Current and retained recordings decode with the expected state and scorer verdicts. | Clean Jazzy gate, applicable sim modes and replay, with archive compatibility where applicable. |

## Risks and limits of simulation

| Risk | Check early | Work that still needs evidence |
| --- | --- | --- |
| Route setup or scoring drifts during migration | Compare effective settings and event lists against the AR0 baseline before replacing a launch branch. Score a current recording and a retained one. | The final Semifinal route and repeat-visit count belong to its heat plan. |
| Independent rules compete for motion | Exercise overlapping signal, speed cap and maneuver with injected time. Use the recorded reason and approved command to diagnose handoffs. | Actual moving traffic, following gaps and overtaking remain Increment 5 work. |
| A shared rule changes a legacy verdict | Pin the legacy conflict-zone and scorer semantics before extracting shared logic. Compare the existing archived outputs when affected. | Official decisions on clear-crosswalk behavior belong in the rules and decision log. |
| Parking or lane proof depends on a poor pose | Use position and heading as explicit inputs and inject stale data or drift. Compare the independent scored trajectory. | C1/C2 verify reverse and slow speed. C3/C4 verify observations and route state on the car. |
| Broad suites slow down iteration | Use the smallest reproducing case, cached incremental builds and one combined recording. Repeat a failure when the rerun can distinguish a regression from a known timing issue. | Record the clean integration result and any separate vehicle check. |

## Verification and closeout

- Build incrementally in the implementation worktree and use focused
  package tests and `test-sim.sh --cases` for the behavior each change
  touches. Start with deterministic route, handler, authority and scorer
  fixtures. Reuse those fixtures across successive packages and rerun
  only the relevant live cases during iteration.
- Review the integrated diff once against this plan and the baseline.
  Run one clean `./scripts/test-ros.sh` for the integrated sim packages.
  Reuse that install with `--install-base` for `test-sim.sh all` plus the
  affected route modes and the combined-route fixture. Run
  `test-replay.sh --record` on the combined recording when the recorded
  event trace or binding lives in the session. Run `test-scorer-compat.sh`
  for changes to the archived scorers or schemas. Follow the
  [testing guide](../../guides/testing.md#running-checks-people-and-agents)
  for logs, test domains and long recording limits.
- Record tested commit, case results and remaining work against D-1–D-11.
  Record the vehicle result when C4 is available. Carry the remaining
  Semifinal and Finale capabilities to the heat plans with their inputs
  and the tested interfaces they can reuse.

### Integration checklist

| Check | Evidence | Done |
| --- | --- | --- |
| Review the implementation since AR0 and address actionable findings. | Review link, fix commits, status of D-1–D-11. | ☐ |
| Run `./scripts/test-ros.sh` from a clean build. | Tested commit, log, result and reusable install path. | ☐ |
| Run `./scripts/test-sim.sh all` and the affected route modes on that install. Include the combined case and the repeated-visit fixture. | Qualification and Basic results, route-case verdicts, recording paths, and the combined trace. | ☐ |
| Run isolated replay on the relevant closed recording. Run scorer compatibility if the archived scorer or schemas changed. | Replay command and verdict, plus archive verdict comparison when applicable. | ☐ |
| Update the touched package READMEs and system contracts. Record the handoff and open items for the heat plans. | Links to updates and the next checkpoint. | ☐ |

### Review-finding checklist

Tick a finding with its accepted implementation and verification, or link
the decision and owner for any part carried forward. If the T12 closeout
already proves a finding, cite that evidence here.

| Finding | Ticket and intended disposition | Done |
| --- | --- | --- |
| D-1 · Concurrent rules | AR5 extends grouped activation to a constraint that stays applicable across groups. Following later reuses it. | ☐ |
| D-2 · Single signal and roundabout binding | AR2 proves separate visits and verdicts. | ☐ |
| D-3 · Lane-based Basic and Qualification | AR0 checks T12's routed behaviors. AR3/AR4 cover remaining routed capability and preserve standalone tasks. | ☐ |
| D-4 · Lane evidence and source handoff | AR7 sim and AR8 vehicle validation. | ☐ |
| D-5 · Different crossing rules, readers and scorers | AR4 records policy and shares the behaviors with matching evidence and semantics. | ☐ |
| D-6 · Two maneuver tracking paths | AR3 exercises both through one interface. | ☐ |
| D-7 · Split task setup | AR1 verifies one resolved setup through launch and consumers. | ☐ |
| D-8 · Bay completion proof | AR6 adds and tests independent authority verification. | ☐ |
| D-9 · Task-state assembly | AR5 consolidates shared fields as needed and proves event identity and the authority join. | ☐ |
| D-10 · Repeated bindings and scorer geometry | AR2/AR4/AR6 align relevant binding, rule settings and shared primitives while retaining independent verdicts. | ☐ |
| D-11 · Route evidence and locality | AR4/AR7 move shared evidence as callers need it, verify any camera stop input, and record the standalone matcher driver's test role. | ☐ |

## Inputs added 2026-12-13 (map comparison)

Source: the review's [section 6](../reviews/2026-12-13-increment-03-task-architecture.md#6-map-comparison-and-steering-facts-added-2026-12-13).
None of these items changes a ticket's scope by itself. Each needs a decision with the user.

| Decision | Proposed direction | Settle with | Done |
| --- | --- | --- | --- |
| Traffic side on the arena (D10) | Confirm with the organiser, or at the 16 Dec practice slot, which side the arena drives on and where its stop bars are painted. If it is keep-right, or the bars stay keep-right, move the four unpainted stop lines or switch `traffic_side`: overlay data, not code. Gate any camera stop-line input on a route (AR4, AR7) on this answer. | Organiser answer; then `test_track_paint.py` overlay checks. | ☐ |
| Local costmap on route tasks | It is started but unread. Decide whether a route task's obstacle handling or RPP should consume it, or leave it as recorded data only. | AR3 or AR7 discussion. | ☑ B7b `20a6c48`: route tasks read it (bypass clearance, RPP collisions); authority keeps the scan check. |
| Overhead map paint layer (optional, operator display only) | Draw the committed paint tiles under the graph bands, so the map looks like the camera floor. | User choice; one viewer test. | ☐ |

The map comparison found no track mismatch, so no ticket's evidence is invalidated.

## Update 2026-12-13: reconciliation and refined groups (draft for discussion)

Added at `021837d` on `inc3-stage-c`. Nothing above is deleted. Superseded
lines are listed here and stay in place.

**Superseded above.**

- The status line ("T12 fixes are underway", snapshot `10e604e`). T12
  closed in sim on the user's reduced gate at `54bf2dc`. `increment-3` is at
  `933a8d6`, an ancestor of `021837d`.
- Checkpoint row "T12 closeout": filled in by the
  [stage C close](../handoffs/2026-12-13-increment-03-stage-c-close.md).
  Branch `inc3-stage-c`, tested commit `54bf2dc`, one `intermediate --cases
  nominal` pass, `test-scorer-compat.sh` 13 of 13. The skipped checks are
  listed in that note's §2.
- Checkpoint row "Review reconciliation": done as section 7 of the
  [review](../reviews/2026-12-13-increment-03-task-architecture.md#7-reconciliation-at-021837d-added-2026-12-13).
- AR4's dependency on AR2 "for resolved event scoring". T12's scoring exists
  without AR2 (`route_events.py`, `score_intermediate`).

**Sources.** The [analysis](../reviews/2026-12-13-architecture-review-analysis.md)
proposed groups A to E and five deferrals. The user does not accept deferral
by default. Each deferral below is a question with its requirement, not a
decision. Section 7.3 of the review lists five corrections to the analysis;
the groups below include them.

### How the plan is made not to fail

These rules apply to every group. The guarantee comes from them, not from
hoping each change works.

1. **Green start.** A group starts only from a commit where its own check
   passed. G0 makes that first commit.
2. **Proof chosen by kind of change.** A behaviour-neutral group (a move,
   merge or table) is proven by an *identity check*. The identity check is
   written and passing **before** the edit and must pass unchanged after it.
   Examples: a byte-identical rescore of a saved recording, or a
   characterisation test of today's output. A behaviour-changing group
   starts with a failing test that shows the old behaviour. It is then proven
   by that test passing and by the named sim cases.
3. **One group, one commit series, one revert.** Each group is a contiguous
   series of local commits on its own base. Groups that edit the same file
   run one after another, never in parallel.
4. **Stated fallback.** If a group's check fails, run the failing case alone
   once to tell load from a real failure. If it is real and not fixed within
   the group, revert the group's commits. The finding then becomes a
   recorded ticket and the next group starts from the same green base.
   Because of rule 3, a failed group cannot leave the branch broken.
5. **No group waits silently on a decision.** A group whose design needs a
   user decision is marked *blocked on Q-n* and does not start until the
   answer is recorded in the decisions log.
6. **Data-gated features.** A new runtime feature (speed zone, repeat visit,
   lane source) activates only when the course or task data declares it.
   Existing tasks then run the old path by construction. The regression
   check proves this for each task.

### Groups, in order

Size: S is under a day, M is 1 to 3 days. Checks use the cheapest rung of
the [sim feedback ladder](../../wiki/2026-12-13-sim-feedback-speed.md) first,
and one incremental install is reused across sim modes.

| # | Group | D / AR | Kind | Check (pass criterion) | Fallback | After |
| --- | --- | --- | --- | --- | --- | --- |
| G0 | **Baseline.** Run the checks skipped at stage close: clean `test-ros.sh`; on that install, `test-sim.sh qual`, `basic`, `signal`, `roundabout`, `parking`, `intermediate`. Save each recording and rescore each one to a baseline `score.json`. | AR0, stage C close §2 | Evidence | Every case passes, or a failure reproduces when run alone. | A real failure becomes its own diagnose ticket. It runs first if a later group touches the failing path; other groups go ahead. | — |
| G1 | **Signal and stop-line permission loss.** Unit test first: permitted at the stop point, past it, permission lost before the line. Then the fix chosen in Q-2. | review 7.2 (safety) | Behaviour | New unit cases pass. `signal` all cases and `intermediate nominal` pass. | Revert. Then rule out the case in data: the overlay places no hold short of a crosswalk on the scored route. | G0, Q-2 |
| G2 | **Scorer consolidation.** Move `truth_samples`, `car_corners`, `rectangle` and `overlap` to `scorer_core.py`. Record the crosswalk release window, bypass numbers and the return tolerance in the session settings; scorers read them, falling back to constants for old recordings. | D-10; AR4 and AR6 scorer parts | Neutral | Rescoring each G0 recording gives byte-identical `score.json`. Scorer pytest passes. `test-scorer-compat.sh` passes if `basic_events.py` or `practice_events.py` changed. | Revert (no runtime effect). | G0, Q-6 for the tolerance value |
| G3 | **Launch setup by table.** Characterisation test first: the effective start, route, bay, matcher gap and observer case for every task and case, from today's launch. Then one table per task, a `route` flag from `tasks.json`, `parking_bay` and `dead_reckoning_after_m` in the manifest's per-task block, the registry `start_id` as the default with the manifest able to override it, and the stale comment at `practice.launch.py:600-602` fixed. | D-7; AR1 | Neutral | The characterisation test passes unchanged. Bringup launch tests and `test-sim.sh course` pass. | Revert. | G0; parallel with G2 (different files) |
| G4 | **Mission moves with no behaviour change.** (a) Route types to `route_evidence.hpp`; drop the unused `RouteEvidence.stop_line_m`; route binders into one file. (b) One `TaskState` base helper and `phase_id` documented in `TaskState.msg` comments. (c) Basic reads zones through `zone_observation`, with a unit case pinning the `Unknown` stamp (review 7.3 item 5). (d) One shared bypass-departure test and speed constants. (e) `TaskRunner::live_as<T>()` searching every live handler (7.3 item 3). | D-3, D-5 reader, D-9, D-11, D-6 part; AR4 trimmed | Neutral | Mission and authority unit tests and `mission_authority_contract_test` pass. Final-batch `qual`, `basic`, `intermediate` rescores match G0 within the scorer's own verdicts. | Revert per item: each lettered item is its own commit. | G1 (same files) |
| G5 | **Repeat visits.** Guard now in mission and scorer (review 7.3 item 1). A unit case for each route task's real route shows that no guard trips. Full per-visit binding is Q-3. | D-2; AR2 | Behaviour on new data only | Guard unit cases pass on a two-pass fixture route. Current routes are unchanged (unit case). | Revert. | G4 |
| G6 | **One steering choice for route tasks.** Publish the arbiter's steering with the hold freeze; delete the override at `practice_mission.cpp:1009-1012`; keep "no usable steering means hold" on the steering actually used (7.3 item 2). The full maneuver-reference seam is Q-4. | D-6; AR3 | Behaviour | Unit test first for the freeze and the no-steering hold. Then `intermediate nominal`, `parking`, `signal` and `roundabout` pass. | Revert. Holds keep today's unfrozen steering, which is the stage C behaviour. | G5 |
| G7 | **Decision-dependent work.** Each item starts only when its question is answered: speed constraint (Q-5, D-1/AR5), authority bay check (Q-7, D-8/AR6), lane source (Q-8, D-4/AR7/AR8), crosswalk rule (Q-1, D-5), costmap (Q-9). | D-1, D-4, D-5, D-8; AR5–AR8 | Per item | Per item, written when the answer is recorded, under rules 1 to 6. | Per item. | G6 |
| G8 | **Integrated gate.** Clean `test-ros.sh`; on that install, every `test-sim.sh` mode the groups touched plus `qual` and `basic`; `test-replay.sh --course` (its 75 s limit is shorter than an Intermediate run, so record which run it covers); scorer compatibility if archived scorers changed. Tick the review-finding checklist with commits. | AR9 | Evidence | All pass, or each failure has a reproduced-alone result and a recorded owner. | A failing group is reverted per rule 4. | All groups that ran |

### Questions to settle with the user

| Q | Question | Why it matters | Blocks |
| --- | --- | --- | --- |
| Q-1 | Crosswalk rule: must the car stop at a *clear* crosswalk? Basic always stops; route crosswalks go on a fresh clear view. REQ-BASIC-02 allows going on fresh clearance. The Brief penalises "failure to stop for a pedestrian" (p. 6). | One handler or two; D-5 | G7 (D-5) |
| Q-2 | Signal permission lost between the stop point and the line: commit to entry at the stop point (cross on a late amber or red), or hold where the car is (on the crosswalk)? | Red-light run −10 against stopping on a crossing | G1 |
| Q-3 | Repeat visits: guard only now, or full per-visit binding now (REQ-COMB-03)? | AR2 size L | G5 full |
| Q-4 | Maneuver-reference seam now (bypass and parking as two adapters) or with overtake? | AR3 size | G6 full |
| Q-5 | Speed zones now in sim with a practice zone, or when the organiser's zones arrive (REQ-COMB-02)? | AR5 size L | G7 |
| Q-6 | Return tolerance after a bypass: one value for mission and scorer (0.06 m or 0.08 m)? | No design basis today | G2 value |
| Q-7 | Authority bay check now in sim, or before physical parking (IF-RUN :288-292 against :476)? | Physical parking needs reverse first (review 7.3 item 4) | G7 |
| Q-8 | Lane evidence on route tasks: sim build now, or after C4 car data? | The car has no route localisation evidence | G7 |
| Q-9 | Should route tasks read `/local_costmap`, or is it recorded data only? | No reader today | G7 |
| Q-10 | Event dates and year (Brief pp. 4–5: 16–18 December, no year), and the map-comparison result (answered: no mismatch). | If the event is 16–18 December 2026, these groups compete with U4 and A6-phys for the same days. | Order of everything |

### Answers recorded 2026-12-13

- **Q-10:** the event is 16–18 December 2026. The car has not yet driven
  itself (U4 and A6-phys Phase B open), and only Qualification launches on the
  car. No group G0–G8 changes what the car can do at the event. The order
  between these groups and the car work is the next discussion item.
- **Q-2:** commit at the stop point (G1 unblocked).
- **Q-1:** stop at every crosswalk, then go on a fresh clear view. This is
  the Brief's reading, recorded with its evidence in the
  [decisions log](../../wiki/2026-12-10-increment-03-decisions.md#implementation-log).
  D-5 then has one rule: route crosswalks use `YieldHandler` with
  `full_stop`. This adds a behaviour change to G7 (D-5), with checks
  `intermediate` all cases and `crosswalk` scorer verdicts updated to expect
  a stop. New open item: a pedestrian waiting beside the crossing.
- **Q-3 to Q-9:** open, to discuss.
- **Q-5 (answered later on 2026-12-13):** build speed zones now. The user
  knows where the arena's speed zone is, and it has a sign. Existing
  support: the overlay already encodes a limit as a zone of kind `speed`
  with a `speed_limit` rule and `speed_mps` (example `z_ring_speed`,
  `practice_intermediate_section_overlay.yaml:208-214`). The snapshot
  resolves it per edge (`snapshot.cpp:346-351`, `snapshot.hpp:110-112`),
  and each course reference point carries `speed_hint_mps`
  (`reference.hpp:26`). No mission or authority code reads it. Proposed
  design: bind the route's speed spans at setup, add one always-active
  speed handler whose cap the arbiter's minimum applies across steps,
  enter at the front bumper, leave at the rear bumper, and keep the
  authority `max_speed` as the ceiling. A limit above cruise raises
  nothing until the user lifts the no-speed-increase rule.

### Answers recorded 2026-12-13 (second set)

Recorded at `42aead1` on `increment-3`. Nothing above is deleted. Code
facts re-checked at that commit; no driving code changed since `021837d`.

**Confirmed by the user.**

- **Lane tracking on route tasks is required (new group GL; Q-8 answered:
  build in sim now).** Route tasks steer by the lane camera where the lane is
  painted and by the course reference inside junctions, the roundabout and
  bays. This is decision D4's "the lane where there is paint, the course
  reference inside a junction, roundabout or bay", and it serves REQ-COMB-01's
  "return to lane following" at each handoff. Fact: `lane_perception`
  already runs in every sim session, course sessions included
  (`practice.launch.py:580`); route tasks list only `CourseReference`
  (`task_definition.cpp:81, 93, 106, 122`), so its output is unused there.
  GL adds a reader and a per-segment source choice, not a new node.
- **The local costmap is required (new group GC; Q-9 answered: route tasks
  read it).** One `/local_costmap` feeds the route bypass's departure and
  return clearance and RPP's collision checking. *Refinement for the user to
  confirm:* motion authority keeps its own scan-based stopping check as the
  independent gate (D4, "keep the gate"), so a costmap fault can only make
  the car stop sooner, never let it move. Today nothing reads the costmap
  (`practice.launch.py:586-587`), the RPP host builds its own empty one
  (`nav2_controller_tracker.cpp:113-115`), and in simulation the costmap is
  not recorded (review section 8).
- **Q-6:** the mission's 0.06 m is the one return tolerance. The scorer's
  lane-departure verdict follows the Brief (p. 6): wheels fully outside the
  lane, −5 each time.
- **Crosswalk zones** are widened to cover a pedestrian waiting at the kerb.
  Ask the officials at the 16 December practice slot whether a waiting
  pedestrian must be yielded to; record the answer in the decisions log.
- **Car tag.** Tag the commit the car runs at the event; sim work continues
  on `increment-3`. The car pulls only the tag.
- **Arm and Start at the trackside** through a command-line tool on the Pi,
  so the run does not depend on the Qt view reaching a laptop. The tool is a
  small item for the car work, not part of G0–G8.

**Still open: Q-3, Q-4, Q-7.** The user asked for plain explanations before
deciding. They stay blocked under rule 5.

### Groups added 2026-12-13

These follow rules 1 to 6 above. Both are behaviour changes, so each starts
with a failing test, and both are data-gated (rule 6): a task that does not
declare the new source runs today's path, which the regression cases prove.

| # | Group | D / AR | Kind | Check (pass criterion) | Fallback | After |
| --- | --- | --- | --- | --- | --- | --- |
| GL | **Lane source on route tasks.** The overlay marks which route edges are painted for lane following; a route task may declare both `LaneTracker` and `CourseReference`. Mission picks the lane tracker on painted edges and the course reference elsewhere, with the handoff recorded in the decision trace. A stale or missing lane observation falls back to the course reference with a recorded reason. Authority checks the freshness of whichever source is active (D4). | D-4, D-11; AR7 (AR8 is the car half, with C4) | Behaviour on new data only | Unit tests first: source selection per edge, handoff, stale lane. Then `signal`, `roundabout` and `intermediate nominal` with the lane source declared, plus one case with the lane observation dropped mid-edge. Qualification and Basic unchanged (`qual`, `basic`). | Revert. Route tasks keep the course reference only, which is the stage C behaviour. | G6 |
| GC | **One costmap for route obstacle handling.** The route bypass reads departure and return clearance from `/local_costmap` instead of its own scan test; RPP checks collisions against the same costmap instead of an empty in-process one. Authority's scan stopping check stays unchanged as the independent gate. | costmap decision (Q-9), D-6 part | Behaviour | Unit tests first for clearance from a costmap fixture (clear, blocked, stale). Then `intermediate nominal` and the bypass blocked-return case, with RPP selected once (`tracker:=rpp`). `qual` and `basic` unchanged. | Revert. The bypass keeps its scan test, which is the stage C behaviour. | G6; with the Q-4 seam if Q-4 is answered yes |

### Answers recorded 2026-12-13 (third set)

- **Q-3: build full per-visit binding now.** First a guard in mission and
  scorer that refuses a route passing the same signal or roundabout twice; then
  one handler and one scored verdict per visit. G5 is no longer guard-only.
- **Q-4: build the maneuver-reference seam now, with GC.** Bypass and parking
  hand one path type to one tracking call; overtake is the later third adapter.
  G6 grows to include it.
- **Q-7: build the authority bay check now in sim** (AR6). Authority checks the
  assigned bay, position, heading and a fresh pose itself.
- **The GC refinement is accepted:** authority keeps its own scan stopping
  check as the independent gate.
- **Next:** a read-only scenario trace (Opus) of complex situations on the
  Intermediate and full course, in sim and on the car, to find every missing
  producer or consumer before any group starts. Its gaps are added here as a
  dated section.

## Update 2026-12-13: scenario trace (proposed groups, awaiting the user)

Source: the [scenario trace](../reviews/2026-12-13-scenario-trace.md) at
`a129fac` (read-only, Opus). It registers 38 gaps (S-1 to S-38); 29 have no
group above. Checked by the coordinator before recording: S-2
(`physical_practice.py:72-76` starts no matcher, detector or observation
node), S-3 (`motion_authority.cpp:425`: Start needs a localised course
reference) and S-24 (route tasks require only `CourseReference`,
`task_definition.cpp:81-82`). S-25 is an unverified absence.

Proposed new groups. None starts until the user accepts it (rule 5).

| # | Group | Gaps | Where it runs |
| --- | --- | --- | --- |
| GV | **Route tasks on the car.** Allow Basic and route tasks in the physical launch; start the course matcher, detector and observation node there. | S-1, S-2, S-7 (part), S-35 | Car launch |
| GP | **Car perception adapters.** Sign and bay landmarks for the matcher; detected pedestrians and cars turned into crosswalk, ring, junction and bay occupancy; one writer per observation topic. | S-3 to S-6, S-9 | Both |
| GR | **Run limits and readiness.** Declared capabilities that refuse Ready when only a placeholder or the sim truth observer provides them; the camera as a required input on route tasks; a run deadline; give-up rules for endless holds; unknown overlay rules refused; the start light. | S-15, S-24, S-27, S-33, S-38 | Both |
| GS | **Sim coverage.** A pedestrian with a body, zones that become occupied at a time, and a full-arena Semifinal course. | S-12, S-13, S-36 | Sim |
| GF | **Finale.** Mid-run closures and detours, and a random start. | S-28, S-30 | Both, later |

Gaps folded into existing groups: S-10 into G7 (D-5); S-16 into GC; S-17
and S-20 into G5; S-21 and S-23 into GL with C4; S-29 a guard now with the
G6 seam later; S-32 into G2; S-34 the adapter's reverse into GV. S-25 (no
check of commanded against measured motion after the cutoff) and S-31 (hand
placement) are car-safety and runbook items for the commissioning work.

## B1 (G0) baseline, recorded 2026-12-13

Marked **done by the user's decision**, with the failures below not rerun.
Built from `f019f72` (clean `./scripts/test-ros.sh`, install
`/tmp/uamc-jazzy.vz51KUi8/install`); sims on that install, domain 50, one
mode at a time. Evidence and logs:
`~/.local/state/uamc/rewrite-delivery/increment-03-evidence/B1-baseline/`.
Each passing case's own `score.json` is the baseline for later identity
checks. Sim only; nothing here is physical evidence.

| Check | Result |
| --- | --- |
| `test-ros.sh` (clean) | 2254 tests, 1 failure: `route_reference_config_test` (reproduced in the serial retry). Known red from `861eb64`: the car's measured `min_turn_radius_m` is 0.592 m, the course reference is drawn at 0.411 m. |
| `qual` | 2/4. `nominal` (lane observation stale after 11 s) and `adjacent` (Ready timed out, recorder stale) failed. |
| `basic` | 5/6. `stale` failed (Ready timed out, recorder stale; known flake family). |
| `signal` | 7/7. |
| `roundabout` | 4/5. `exit3` failed (Ready timed out, recorder stale). |
| `parking` | 3/3. |
| `intermediate` | `nominal` passed (247 s); `crosswalk` and `red_green` not run (stopped by the user). |

The four failures happened while another session compiled on the same
machine (load average about 8); three never reached Ready. They were not
rerun alone, so load against a real failure is **not established**. If one
recurs in a later group's check, run it alone first.

**Radius finding (car side, resolved 2026-12-14).** Re-sweeping at ±500 µs
(`steer2`, 0.545 m) and ±750 µs (`steer3`, validated by `steer4-tape`) improved
the symmetric limit to 0.446 rad / 0.486 m (0.485 m left, 0.470 m right; 0.43–0.50 m
bracketed by tape+gyro), where front-tire scrub saturates further travel. Since the
Intermediate route plans up to 0.4282 m (nodes 59/54 and 334/333 need 0.428–0.437 m),
the user kept `reference.yaml` at 0.411 m and accepted the saturation/point loss on
those four turns (`907a089`, [wiki](../../wiki/2026-12-14-steering-recalibration-750us.md)).
`route_reference_config_test` now passes and does not block Track B.

Docs pass: `4d7e0fa`.

## B2 (G1) permission loss, done 2026-12-13

Commit `7377ad1`. `SignalHandler` (with a fresh green and a clear exit) and
`YieldHandler` commit to entry once the front passes the stop point
(`ExpectedStop::hold_s_m`) instead of the line, as decided in Q-2. Without a
crosswalk the stop point is the line, so other paths are unchanged.
Trade-off, as accepted in Q-2: a light that changes while the car is on the
crosswalk is crossed on amber or red, and a stop line's junction seen
occupied after that point no longer stops the car.

| Check | Result |
| --- | --- |
| New unit cases (2 signal, 2 stop line) | Failed before the fix for the "goes on" cases; all pass after. |
| `test-ros.sh --incremental --packages-above uamc_mission` | 1476 tests; only failure the known `route_reference_config_test` red (B1). |
| `intermediate --cases nominal` | Pass (251 s). |
| `signal` | Run 1: `green` failed at scoring, as the recorder had missed the perception topics (33 of 40 recorded); the drive itself was correct. Run 2: 6/7 passed; `red_green` failed to reach Ready ("Recorder missing, stale or blocked", 33 topics). `red_green` alone: pass (69 s). |

Evidence: `increment-03-evidence/B2/`. **New finding for a diagnose ticket:**
the recorder sometimes starts without the perception topics (B1: 3 cases, B2:
2 cases), so Ready times out or the scorer has no observations. It is not on
the stage C known-flake list. It needs an owner before B14.

## B3 and B3′ (G2 part, G3), done 2026-12-13

Merged into `increment-3` as `14fa3f9` (B3a) and `61a191b` (B3′), on top of
the car session's `30130b6`. **B3 was split:** B3a here is the scorer-only
part; B3b (mission numbers recorded in the session settings and read by the
scorers) edits the same mission files as B4, so it runs after B4 (rule 3).

**B3a, scorers** (`dee213d`, `8265dd1`, `d1e2f3c`). Shared geometry
(`truth_samples`, `car_corners`, `rectangle`, `overlap`) moved to
`scorer_core.py`; the scorer's bypass return tolerance is 0.06 m (Q-6); a new
route-task check `no_lane_departure` with a `lane_departures` count (S-32):
an episode is all four modelled wheels outside the lane, the lane being the
0.35 m clear width about the planned route path (provisional; about 3 cm from
the scene's lane centre), with legal bypasses and bay manoeuvres excluded.
Identity: all 22 B1 recordings with a `score.json` rescored byte-identically
before and after the move; after the new check the 15 route recordings differ
only by `no_lane_departure: true` and `lane_departures: 0`. B1 Intermediate
return offset 0.0099 m. The bypass exclusion is covered by synthetic tests
only. Scorer pytest 149 passed.

**B3′, launch by table** (`325dad5`, `489dbe6`, `1890ddc`). Characterisation
test `course_task_setup_test` (23 launch rows: spawn pose, start, route, matcher
start and dead-reckoning gap, bay, case keys, observer parameters), written and
passing before the refactor and unchanged after. `CASE_SETUP` table replaces the
per-task branches and `ROUTE_TASKS`; `route` and `start_id` come from the task
registry; bay and `dead_reckoning_after_m` from the manifest's per-task block.
`test-sim.sh course` failed before and after the refactor (the red bus lane
counted as a red lamp, since `a3bbe75`; stage C never ran `course`); fixed in
the smoke by a blob size cap (`1890ddc`), then passed (84 s).

**Merged check:** `test-ros.sh --incremental --packages-above uamc_task`:
2126 tests, only the known `route_reference_config_test` red;
`course_task_setup_test` 24/24. Logs: `~/.local/state/uamc/runs/`.

## B5 (GS-a) sim props, done 2026-12-13

Merged as `2ccf90f`; task plan
[2026-12-13-b5-sim-props.md](2026-12-13-b5-sim-props.md). Truth observer
zones occupied *from* a sim time (`occupied_from_zones`, `occupied_from_s`,
`occupied_from_until_s`; S-13) and a static doll-sized pedestrian box with a
collision taller than the scan plane, placed in a crosswalk by
`pedestrian_scenarios` (S-12). Both are data-gated: no existing case uses
them. Checks: `uamc_sim` package 326 tests, pass; pytest 26 pass; the default
pedestrian point lies inside its zone for all three route crosswalks
(checked by the coordinator against the B1 recording's `course_view.json`);
`test-sim.sh course` on the merged branch, pass (87 s). **Unverified:** the
LiDAR returning the pedestrian in Gazebo; the first scenario that places it
(B7 to B9) proves it. The worker wrote tests alongside the code, not red first.

## B4 (G4) mission moves, done 2026-12-13

Merged as `c7a64bd`; task plan
[2026-12-13-b4-mission-moves.md](2026-12-13-b4-mission-moves.md). Done, each
its own commit: (a) route evidence types in `route_evidence.hpp` (`80f63fd`),
binders in `route_binding.{hpp,cpp}` (`86e7cdf`), the never-set
`RouteEvidence::stop_line_m` dropped (`66ced27`); (b) one `base_task_state()`
helper, `phase_id` documented in `TaskState.msg` comments (`6a1ef57`); (d) a
shared `bypass_departure.hpp` for both bypass handlers (`0346df4`); (e)
`TaskRunner::live_as<T>()` (`eb024e1`); (f) the stale 0.08 m comment
(`e58185f`). **(c) stopped and moved to B9 (a):** Basic casts a zone's
occupancy straight to `Coverage`, while `zone_observation` turns a partly
covered, zero-confidence or duplicated zone into Unknown, so moving Basic onto
it makes Basic stricter. That is a behaviour change, so it goes with the
crosswalk rule change in B9 (a), which runs Basic in full.

| Check (merged `c7a64bd`) | Result |
| --- | --- |
| `test-ros.sh --incremental --packages-above uamc_interfaces` | 2124 tests; the known `route_reference_config_test` red; `mission_authority_contract_test` failed in the parallel pass and passed on the serial retry (known flake). |
| `qual` | 3/4; `operator_stop` drove correctly (outcome Operator Stop) but its launch did not shut down after SIGINT; alone: pass (8 s). Teardown flake under load, same family as the stage B shutdown issue. |
| `basic` | 6/6. |
| `intermediate --cases nominal` | Pass (244 s). |

Logs: `~/.local/state/uamc/runs/14*-B4-*`. Evidence: `increment-03-evidence/B4/`.

**B3b planned, not implemented.** The Opus planner wrote
`2026-12-13-b3b-session-settings.md` on branch `b3b-session-settings`
(`639b444`, worktree `/home/sreer/projects/uamc-b3b`, not merged): seven
mission numbers that scorers re-state, one `uamc_bringup/config/route_rules.yaml`
passed to the mission as required parameters and recorded in `session.json`,
tickets T0 to T4. Its identity baseline is a fresh rescore at `c7a64bd` (the B1
route `score.json` files predate the lane-departure check). Next: the Sonnet
implementer.

## B3b (G2, second part) session settings, done 2026-12-13

Merged as `f0097b8`; task plan
[2026-12-13-b3b-session-settings.md](2026-12-13-b3b-session-settings.md). The
mission numbers that scorers used to re-state (crosswalk release window, five
route bypass numbers including the 0.06 m return tolerance, and the route
margin) now have one source, `uamc_bringup/config/route_rules.yaml`. The launch
validates it, passes it to `practice_mission` as parameters with no code
default (a missing one stops the node), and records it in `session.json` as
`route_rules`, for route tasks only. `score_intermediate`, `signal_events`,
`crosswalk_events` and `route_events` read the recorded values; a recording
without them is scored with `scorer_core.LEGACY_ROUTE_RULES` (today's values).
The stop distance (0.52 m) is now read from the recorded profile and limits.
Commits: `420b417` (T1), `a1dbb06` (T2), `47aa644` (T3), `1232da4` (T4),
`ec75bc7` (plan ticks), `eeeb761` (comment placement). Qualification and Basic
sessions, `basic_events.py`, `practice_events.py` and the archived scorers are
unchanged, so `test-scorer-compat.sh` was not needed. Sim only.

| Check | Result |
| --- | --- |
| Tests written first (T1 to T4) | Failed before each edit; the T4 C++ cases fail to compile before it (not built in that state). |
| Rescore of the 22 B1 recordings, branch after T3 and T4 | 22/22 byte-identical with the `c7a64bd` baseline; the 7 `qual` and `basic` outputs also equal their B1 `score.json`. |
| `test-ros.sh --incremental --packages-above uamc_mission` (merged) | 1565 tests; only the known `route_reference_config_test` red. |
| Rescore of the 22 B1 recordings (merged scorers) | 22/22 byte-identical. |
| `intermediate --cases nominal` (merged, domain 50) | Pass (243 s). `session.json` holds `route_rules`; all 50 checks true, the same checks as B1 nominal plus B3a's `no_lane_departure`; rescoring the recording reproduces its `score.json` byte for byte. |

No flakes. Not covered by a node test: the required bypass parameters on a
task other than Intermediate (the signal, roundabout and parking tasks use the
same launch line and parameters; B14 runs every mode). Evidence:
`increment-03-evidence/B3b/` (`before/`, `after-T3/`, `after-T4/`,
`after-merged/`, `sim/`). Logs: `~/.local/state/uamc/runs/*B3b*`.

## B6 (G5) repeat visits, done 2026-12-13

Merged as `46557b4`; task plan
[2026-12-13-b6-repeat-visits.md](2026-12-13-b6-repeat-visits.md). Each ticket
its own commit: T1 guard, mission and scorer refuse a route that passes the
same signal or roundabout twice without per-visit binding, naming the feature
and its route positions (`eeae798`); T2 one binding and one handler per visit
(`393858c`); T3 one scored verdict per visit, the first keeping the bare ID and
later ones `<id>@<n>`, so current verdicts are unchanged (`9aeaa9c`); T4 (S-17)
a signal, roundabout, crosswalk or stop line inside a bypass stretch is refused
(`3ae1621`); T5 (S-20) a roundabout entry may name its own zone, entry 318
names `z_rb1_ring`, a route through entry 342 is refused until it has one, and
older recordings fall back to `ring_zone` (`5fe20bf`). S-19 is covered by T1 to
T3. Plan ticks `30b95b9`. Data-gated: every current task's route binds as
before (one unit case per real route). Sim only.

| Check | Result |
| --- | --- |
| Tests written first (T1 to T5) | Failed before each edit (C++ ones by not building). |
| Rescore of the 22 B1 recordings, branch after T1, T3, T5 | 22/22 byte-identical with the B3b merged outputs. |
| `test-ros.sh --incremental --packages-above uamc_course` (merged) | 2301 tests; the known `route_reference_config_test` red; `test_terminal_continuity_shard2` failed in the parallel pass and passed on the serial retry (known flake). |
| Rescore of the 22 B1 recordings (merged scorers) | 22/22 byte-identical. |
| `intermediate --cases nominal` | Pass (244 s); no verdict ID carries `@`. |
| `roundabout --cases wait` | Pass (72 s): the occupied-ring hold reads the zone bound through entry 318. |
| `signal --cases red_green` | Pass (48 s); also the first sim run of the 12 s red (`331f4ed`) on the signal task. |

**Unverified.** No route on the practice section passes the same line twice at
the course's 0.411 m radius (the two-pass fixtures plan only at 0.25 m), so
per-visit handling is proven by unit and scorer cases only, not in Gazebo.
`score_signal` and `score_roundabout` still refuse repeat routes (only
`score_intermediate` and the stop-line events judge each visit); extending
them is a small optional follow-up. The implementer set the real roundabout
routes' bind position in a test to 1.27 m (the base binder's value) instead of
the plan's 1.25 m; no code behaviour changed.

**Findings for later.** A route that drives a bypass stretch twice is already
refused, but with the unclear message "does not follow the route". Mission
never sets `HandlerProposal.feature_id`; filling it with the visit key would
show the visit in the operator view.

Evidence: `increment-03-evidence/B6/` (`before/`, `after-T1/`, `after-T3/`,
`after-T5/`, `after-merged/`, `sim/`). Logs: `~/.local/state/uamc/runs/*B6*`.

## B7a (G6 + Q-4) one steering choice and the maneuver seam, done 2026-12-13

Merged as `6ae9afc`; task plans
[2026-12-13-b7a-steering-seam.md](2026-12-13-b7a-steering-seam.md) and, for the
second half, [2026-12-13-b7b-costmap.md](2026-12-13-b7b-costmap.md) (B7 was
split at this checkpoint). T1 (`f9c07ca`, behaviour): route tasks publish one
steering choice, `route_steering()`: during a hold, finish or fault the steering
frozen when the hold began; in travel the path owner's steering, else the
lane's; none usable in travel holds with "Cannot track course" (that reason was
never shown before, as the state was checked after it was forced to Hold). The
override in `drive_route` is gone. T2 (`230a9c1`, neutral): parking and the
route bypass hand one `ManeuverPath` to one tracking call, `track_maneuver`.
Plan ticks `db491a9`. Sim only.

| Check | Result |
| --- | --- |
| Tests written first | T1 and T2 failed before the edit (missing headers); `route_steering_test` 7 and `maneuver_path_test` 3 pass after. |
| Rescore of the 22 B1 recordings (branch after T2; merged) | 22/22 byte-identical both times. |
| `test-ros.sh --incremental --packages-above uamc_mission` (merged) | 1630 tests; only the known `route_reference_config_test` red. |
| `intermediate --cases nominal` | Pass (242 s). |
| `parking --cases free` | Pass (50 s): parking's path now goes through the shared frame adapter. |
| `signal --cases red_green` | Pass (49 s). |
| `roundabout --cases wait` | Pass (73 s). |

**User decision for B7b (2026-12-13): change the shared car profile.** The
costmap window grows from 3 m to 6 m (obstacle range 3.0 m, raytrace 3.5 m,
profile revision `physical-2026-12-13-11`) in `physical_vehicle.yaml`, not a
sim-only value, because the bypass reads about 2.9 m ahead and a 3 m rolling
window shows only about 1.5 m. **Track A item:** the car's Qualification launch
runs and records this costmap, so before the car's tag moves past B7b, re-check
on the car: Pi CPU (four times the cells), bag size, and floor returns at 2 to
2.5 m (seen in A6-phys) now inside the obstacle range. Nothing on the car reads
the costmap until B12.

## B7b (GC, S-16, S-29 guard, S-37) the costmap, done 2026-12-13

Merged as `20a6c48`; task plan [2026-12-13-b7b-costmap.md](2026-12-13-b7b-costmap.md).
With B7a above, **B7 is done.** Each ticket its own commit:

- T1 (`5b26a71`, fix `9cb4e7f`): the shared costmap window is 6 m (obstacle
  range 3.0 m, raytrace 3.5 m, profile `physical-2026-12-13-11`, the user's
  decision recorded under B7a), and route tasks record `/local_costmap/costmap`
  (optional topic; the replay plays it). `9cb4e7f` updated
  `test_costmap_synthetic.py`, which hard-coded the 3 m window.
- T2 (`a013429`): the route bypass reads departure and return clearance from
  `/local_costmap` (clear, occupied, unknown, stale).
- T3 (`8159590`): with `tracker:=rpp` on route tasks, RPP checks collisions
  against a mirror of that costmap. Qualification, Basic and the bypass tracker
  keep the empty one.
- T4 (`37af0cf`): new sim case `intermediate bypass_blocked` and scorer check
  `route_obstruction_refused`.
- T5 (`e48ef23`, S-16): mission holds with "Obstacle in the lane outside a
  bypass stretch" (tasks with a route bypass only, today `intermediate`).
- T6 (`1fc3556`, S-29 guard): the bypass refuses a detected car it cannot
  class as static; built but off in every task until B10.
- T7 (`b9dfeda`): S-37 closed in `interface-control.md` and the decisions log.

Plan ticks `180376d`. Authority's own scan stopping check is unchanged. The
"Local costmap on route tasks" decision row above is ticked. Sim only.

| Check | Result |
| --- | --- |
| Tests written first (T1 to T6) | Failed before each edit. T1's first green run had 3 profile tests still carrying the 3 m values; the fixes changed only test data, every check kept. |
| Rescore of the 22 B1 recordings (branch after T1, T4, T6; merged) | 22/22 byte-identical every time. |
| `test-ros.sh --incremental --packages-above uamc_tracking_nav2 uamc_mission uamc_sim` (merged) | 2031 tests; only the known `route_reference_config_test` red. On the branch, `mission_authority_contract_test` (`test_sensor_freeze_during_bypass_causes_safe_fault`) failed in T5's parallel and serial pass and passed 3/3 alone: known flake. |
| `intermediate --cases nominal` | Pass (243 s); no S-16 hold. |
| `intermediate --cases bypass_blocked` (new) | Pass (182 s): `held_short_of_obstacle`, `never_touched_obstacle`, `never_bypassed`, `refusal_reported` all true. |
| `intermediate --cases nominal --tracker rpp` | Pass (243 s); RPP controller active, no collision hold. |
| `quick` (`qual nominal`, `basic nominal`) | Pass (31 s, 62 s): unchanged by the 6 m window. |
| Recording carries the costmap | `ros2 bag info`: `/local_costmap/costmap`, 368 messages over 221 s. |
| `test-replay.sh --record` on the nominal recording | Failed on the known T12 item: the replay script stops after 75 s, before the 221 s recording's result. The bag check above is the recording check. |

**Car items (Track A), before the car's tag moves past `20a6c48`:** Pi CPU with
a 6 m window (14,400 cells), bag size, and floor returns at 2 to 3 m inside the
new 3.0 m obstacle range. Nothing on the car reads the costmap until B12.

**Unverified.** Whether the costmap is unknown on the bypass path in other
layouts (the plan's occlusion risk; nominal departed normally). The S-29 guard
is off, so it is tested by unit cases only. The replay's 75 s limit still needs
an owner (T12 open item).

Evidence: `increment-03-evidence/B7a/`, `B7b/` (`sim/`, `sim-rpp/`,
`sim-quick/`). Logs: `~/.local/state/uamc/runs/*B7a*`, `*B7b*`.

## B8a (GL, first half) lane source on route tasks, done 2026-12-14

Merged as `710a844`; task plans
[2026-12-14-b8a-lane-source.md](2026-12-14-b8a-lane-source.md) and, for the
second half, [2026-12-14-b8b-route-estimate-and-latches.md](2026-12-14-b8b-route-estimate-and-latches.md)
(B8 was split by the planner: B8b changes the route estimate and needs B8a's
spans). Each ticket its own commit:

- T1 (`d6abcc6`): overlay zones of kind `lane_following` mark three painted
  runs on the Intermediate route (s 0 to 1.13, 3.11 to 7.33, 12.70 to 16.83 m);
  `uamc_course::lane_spans` resolves them to route runs and refuses one that
  overlaps a bypass stretch.
- T2 (`446e548`): authority requires the course reference itself on route
  tasks, so a fresh lane cannot hide a stale course reference.
- T3 (`59577a5`): `choose_route_source` picks the lane inside a span (0.20 m
  entry, 0.50 m exit margin) when it is valid and at most 0.25 s old, else the
  course reference with one of six reasons; the three numbers are in
  `route_rules.yaml` and recorded in `session.json`.
- T4 (`5fe385e`): `signal_junction`, `roundabout` and `intermediate` declare
  the lane; parking does not.
- T5 (`3a6342b`, behaviour): the mission steers by the lane camera inside
  spans; `/drive/request.source` names the source, and the decision record
  carries the source and its reason. No message changes.
- T6 (`7f599e9`): new sim case `intermediate lane_dropout` (the lane camera's
  node frozen for 3 s at s 4.5 m).
- T7 (`95b4eab`): interface and authority docs. Plan ticks `3752078`.

Coordinator decision during T1 (the user away): the planned paint test failed
on curved and crosswalk nodes it cannot measure, while the recorded camera saw
these runs 98 to 100 % valid, so the spans were kept and the test skips curve,
port and crosswalk nodes, needing at least min(4, half) measurable nodes per
zone. Other implementer deviations (test data only) are listed in the task
plan's status lines. After the merge, `snapshot_json_test` failed: it counted
every `[` in the snapshot as path points, and the new zones add arrays; fixed
in the test (`fcbef62`). Speed, Qualification and Basic unchanged. Sim only.

| Check | Result |
| --- | --- |
| Tests written first (T1 to T6) | Failed before each edit. |
| Rescore of the 22 B1 recordings (branch after T1 to T6; merged) | 22/22 byte-identical every time. |
| `test-ros.sh --incremental --packages-above uamc_course uamc_task` (merged) | 2377 tests; the known `route_reference_config_test` red and `snapshot_json_test` (fixed in `fcbef62`; `uamc_course` 188 tests then only the known red). |
| `intermediate --cases nominal,lane_dropout` | Both pass. `lane_dropout`'s probe saw the lane steer, the fallback reason "Lane observation stale" during the freeze, and the lane steer again after it. |
| `intermediate --cases nominal --tracker rpp` | Pass. |
| `signal --cases green,red_green` | Both pass. |
| `roundabout --cases empty,wait,exit1` | All pass. |
| `quick` (`qual nominal`, `basic nominal`) | Both pass. |

**Unverified.** The signal route uses the lane only from 0.20 to 0.63 m, and
the roundabout route may not use it at all; Intermediate is the real check.
Steering may jump at a handoff on a curve, where the lane and the course line
differ by up to 0.16 m (B8b's S-8 narrows this). On the car: nothing changes
until B12.

Evidence: `increment-03-evidence/B8a/` (`before/`, `after-T1/` to `after-T6/`,
`after-merged/`, `sim-*/`). Logs: `~/.local/state/uamc/runs/*B8a*`.

## B8b (GL, second half) route estimate and latches, done 2026-12-14 (T1 and T4 reverted)

Merged as `98169fd`; task plan
[2026-12-14-b8b-route-estimate-and-latches.md](2026-12-14-b8b-route-estimate-and-latches.md).
Each ticket its own commit:

- T1 (`6e626d8`, S-21): the yield handler commits entry only if its previous
  proposal was not a hold. **Reverted in `7db8796`** (see below).
- T2 (`d751654`, S-23): the matcher refuses at start a route whose longest
  stretch without a landmark exceeds `dead_reckoning_after_m`, naming it
  (Intermediate: 8.22 to 17.68 m, 9.46 m against 13 m). Dead reckoning in a
  run still faults.
- T3 (`3b9a4c1`) and T4 (`71a3454`, S-8): the localizer takes the lane's
  sideways offset and heading (never the position along the route) on lane
  spans, with bounds, an age limit and a rate limit, for tasks that declare the
  lane; the launch passes `task` to the matcher. **T4 reverted in `e1aed54`**
  (see below); T3's localizer function stays, unused.
- T5 (`6a33494`, S-22): the camera stop-line distance is wired to the yield and
  signal handlers behind `route_camera_stop_lines`, off in every launch, until
  the officials answer on traffic side and stop bars.
- T6 (`ff0adc4`): interface docs. Plan ticks `f594228`.

**T1 failure and revert.** Both Intermediate `nominal` runs (plain and
`--odom-error car_like`) were held for good at `sl_junction_north`, "Stopped at
the stop line; waiting for the junction to clear". From the recording: the car
made its full stop at route s 17.02 m, released, and drove on; with T1's latch
it was not counted as entered while moving, so at s 17.33 m it was held again,
where the camera sees 0.8 of `z_junction_north_conflict` and the zone can never
read clear. B8a's run made the same stop at 17.01 m and was entered within a
second. The other B8b cases passed. Under rule 4 the T1 commit was reverted on
`increment-3` (`7db8796`, keeping T5's camera test). **S-21 is open again** as a
`diagnosing-bugs` ticket for the next session: why `entered_` stayed false
after the release (a likely lead: `held_` records the handler's own last
proposal, and the release and the crossing of the hold point fall on the same
ticks), and a fix with a unit case for "full stop, release, drive past the hold
point, never held again".

| Check | Result |
| --- | --- |
| Tests written first (T1 to T5) | Failed before each edit. |
| Rescore of the 22 B1 recordings (branch after T1 to T5; merged) | 22/22 byte-identical every time. |
| `test-ros.sh --incremental --packages-above uamc_localization uamc_mission` (merged) | 1720 tests; only the known `route_reference_config_test` red. |
| `localize` | Pass. |
| `roundabout --cases empty,wait` | Both pass. |
| `signal --cases green,red_green` | Both pass. |
| `quick` (`qual nominal`, `basic nominal`) | Both pass. |
| `intermediate --cases nominal,lane_dropout,crosswalk` (with T1) | `nominal` held for good at `sl_junction_north` (above). |
| `intermediate --cases nominal --odom-error car_like` (with T1) | Same failure. |
| `test-ros.sh --incremental --packages-above uamc_mission` (T1 reverted) | 1675 tests; only the known red. |
| `intermediate --cases nominal,lane_dropout,crosswalk` (T1 reverted) | `nominal` drove the whole route but failed scoring: `cw_east_road` `no_standstill_before_entry` false (a stop before that crosswalk with everything clear). The run stops at the first failure, so the other two did not run. |
| `intermediate --cases nominal --odom-error car_like` (T1 reverted) | Held for good at the roundabout, "Yielding to the ring", with no `sl_ring_318` snap. B8a never ran this case, so it may predate B8b. |
| `test-ros.sh --incremental --packages-above uamc_localization` (T1 and T4 reverted) | 1359 tests; only the known red. |
| `intermediate --cases nominal,crosswalk,lane_dropout` (T1 and T4 reverted) | All pass (244 s, 288 s, and `lane_dropout`). |
| `intermediate --cases nominal --odom-error car_like` (T1 and T4 reverted, twice: domain 51 alongside, and domain 50) | Held at the roundabout both times, "Yielding to the ring" (ended by the new 90 s stall check). |

Rescore after the reverts: not rerun; the reverts change mission and
localization code only, not the scorers, and the merged rescore was 22/22.

**T4 failure and revert.** With T1 reverted, `nominal` stopped before
`cw_east_road`; T4's lane correction is the B8b change that moves the route
estimate there, and B8a passed `nominal` without it. With T4 reverted too,
`nominal`, `crosswalk` and `lane_dropout` pass. Under rule 4 T4 was
reverted (`e1aed54`). **S-8 closed 2026-12-14 by the offline estimator replay**
(see the S-21 and S-8 record below, the
[wiki](../../wiki/2026-12-14-s8-estimator-replay.md) and merge `276dc80`):
the lane observations themselves are biased (0.045-0.048 m, 0.118-0.133 rad
RMS on the two spans feeding the failure) and T4 propagated that bias into
the estimate; with truth substituted at the same stamps the correction math
is fine. No small fix exists; T4 stays reverted, and how much lane
observations may be trusted is a user policy decision, to revisit only after
lane observation quality improves (C4 measures it on the car). The recorded
`nominal` stop was a `sl_junction_north` re-hold at 0.8 coverage — the
S-21 fix covers that class.

**New finding (not B8b):** Intermediate `nominal` with `--odom-error
car_like` is held for good at the roundabout ("Yielding to the ring") even
with T1 and T4 reverted. That case had never run on Intermediate before B8b
(only `localize` used the odometry error), so there is no earlier result:
the next session runs it at `f24b6d3` (B8a) and earlier to find where it
starts, with a `diagnosing-bugs` ticket.

**Speed-up added (`d145131`):** the Intermediate probe gives up after 90 s
standing still with an unchanged mission reason, instead of waiting 600 s.
Two Intermediate sims ran side by side on domains 50 and 51 without trouble
(7 GB WSL, about 4 GB free).

**Unverified.** S-22 with the switch on; the mission's camera stop-line
subscription (no test; the switch is off). The `uamc_localization` README
says the longest landmark gap is 12.2 m, while T2 measures 9.46 m; not
reconciled. (The S-8 lane correction's effect on the car is closed as
"stays reverted"; the lane *steering* source of B8a still carries the
observation bias and stays a known limitation on curves.)

Evidence: `increment-03-evidence/B8b/` (`before/`, `after-T1/` to `after-T5/`,
`after-merged/`, `sim-*/`). Logs: `~/.local/state/uamc/runs/*B8b*`.

## S-21 and S-8 diagnose tickets, done 2026-12-14

**S-21 fixed**, merge `f32ab38`, fix commit `f7e1b9c` (GPT 6.2 Sol worker;
two GLM 5.3 Thinking attempts timed out before it, leaving the per-tick probe
the third attempt reused). Root cause: the failed B8b T1 latch keyed on the
handler's own previous proposal (`held_`), so the entry commit was lost when
the release and the crossing of the hold point fell on the same ticks. Fix:
an ordinary stop line commits after the hold engine's release once the car
passes the unmargined hold point (`line − stop_distance`, the Q-2 stop
point); `committed_after_stop_` then prevents any re-hold, while `done()`
still waits for the front at the line. Below the commit point a fresh
occupied view can still re-hold (correct: the car is barely off the stop
point); held-short stops, crosswalks and the roundabout are unchanged, and
the B9a T4 full-stop block stays editable. Unit case
`StopLineYield.PassingTheHoldPointAfterReleaseCommitsEntry` pins the
threshold (.35 stop, release, .38 may re-hold, .49 commits, .71 hands off);
it fails against the reverted T1 logic (old-latch red log). Checks: 25/25
yield_handler, `--packages-above uamc_mission` 1613 tests, only the known
`route_reference_config_test` red and 2 physical skips. Sim reruns deferred
to B9a's after-merge Intermediate cases by the user's decision (the three
cases passed after the reverts at `cfc6a82`; the car_like ring hold is the
separate open item below).

**S-8 diagnosed, T4 stays reverted** (policy decision for the user), merge
`276dc80`, diagnosis `bb14f7d` and
[wiki](../../wiki/2026-12-14-s8-estimator-replay.md). The offline estimator
replay (recorded bags through the localizer, ON vs OFF against
`/sim/route_truth`) shows: (a) the lane observations themselves are biased
(0.045-0.048 m, 0.118-0.133 rad RMS on the two spans feeding the failure)
and T4 propagates that into the estimate (heading RMS 0.159/0.243 rad ON vs
0.003/0.031 with truth substituted, same math); (b) the recorded `nominal`
stop before `cw_east_road` was actually a `sl_junction_north` re-hold as its
zone coverage fell to 0.8 — where the S-21 fix now applies; ON and OFF
estimates differed by 0.2 mm there. No small math fix exists; any change to
how lane observations are trusted (bounds, span gating, trust policy) is a
user decision. Both `car_like` bags stalled at the ring with partial views
in both modes — that ring stall is **not T4-specific** and stays the open
odometry-error ticket (start unknown; bisect at `f24b6d3` and earlier).

Checks: replay matched the recorded estimates exactly at all 6,560 stamps
per bag (ON and OFF), and the recorded crosswalk fail/pass rescoring
reproduced. All evidence is simulation-only.


## B9 (G7) rules: crosswalk stop-first, speed zones, authority bay finish, done 2026-12-14

All results below are **simulation-only**, not physical readiness. Task plans: [B9a](2026-12-14-b9a-crosswalk-rule.md), [B9b](2026-12-14-b9b-speed-zones.md), [B9c](2026-12-14-b9c-authority-bay-finish.md). Run logs named below are in `~/.local/state/uamc/runs/`.

**B9a:** merge `e495a08`; T1–T6 `d9d2022`, `08bc271`, `cd66e21`, `4d502a0`, `ef4e916`, `bc5230b`; ticks `3ca0f06`; Amendment 1 `d44b8eb`. Basic uses the shared zone reader; route crossings stop first, with zones widened to the kerb. Red-first tests per ticket; ROS gates only known `route_reference_config_test` red (T4 EKF/authority flakes passed serial retry). Merged rescore `0832-B9a-merged-rescore.log` was 22/22 byte-identical. `0837-B9a-sim-intermediate.log`: nominal 249 s, crosswalk 292 s, red_green 263 s, bypass_blocked 190 s, lane_dropout 255 s, all PASS, including full-stop checks `stood_still_before_entry`, `front_short_of_crosswalk_at_stop`, `stopped_at_crosswalk`, `stop_duration_s` and no `no_standstill_before_entry`; this also verifies S-21 in sim. `1016-B9a-sim-basic-nominal.log`: Basic nominal PASS, 61 s, 5.48 m; the other five Basic cases were not rerun by user request for minimal targeted sims; T1 unit-pins identical LiDAR producer output.

Combined `1001-B9-sim-intermediate.log`: kerb_pedestrian PASS, 300 s, `never_touched_pedestrian: True`, minimum separation 0.1098 m; `cw_junction_south` stop 42.62 s / clearance 0.3594 m, `cw_east_road` 0.60 s / 0.2756 m. **S-12 verified:** during `waiting_crosswalk`, `/scan` hit within 0.05 m of doll pose (15.040, 2.715) in 827/1,680 scans, minimum 0.0031 m. The doll is static. Approved deviations: T1 says partly seen *clear* is Unknown; partly seen occupied remains Occupied (existing test). T2 dropped the single `cw_east_road` 1.9 m-before-hold assertion after 0.8 coverage, consistent with the measurement table; hold and 1.6–1.8 m window poses all reached 1.0. Strict clear view *after* stopping deadlocks `cw_east_road` and was ruled out; 0.125 m kerb strip awaits officials on 16 December. No car crosswalk zone producer until B11; Basic and route retain separate handlers/scorers.

**B9b:** merge `8609f05`; T1–T6 `3e802de`, `19048a7`, `1b5826f`, `a8cb20d`, `ade121c`, `abef201`; ticks `200651a`; coordinator fix `5d499f0` moves `speed_spans_` outside the `LaneTracker` guard for all route tasks. Amendment 1 `d44b8eb` sets provisional scorer tolerance 0.03 m/s and T4 report ceiling 0.19 m/s. T2/T3 used focused `arbiter_test`, `task_runner_test`, `speed_zone_handler_test` and rescore; full `--packages-above uamc_course` ran once at T5. T5 also updated the directly affected course zone count (14 to 15) and bringup Intermediate span count (2), with focused retests. T1/T5 full gates saw known `route_reference_config_test` and unrelated Track A `physical_practice_launch_test` baseline mismatch (0.374 expected vs profile `907a089` 0.446 rad; test update uncommitted in Track A).

`0944-B9b-T4-rescore.log`: 17 unchanged; only roundabout-empty, roundabout-exit1, roundabout-exit2, roundabout-wait and intermediate-nominal gained passing `z_ring_speed` (limit 0.5, max 0.16095–0.16230 m/s, below 0.19). `0956-B9b-T5-rescore.log` and `1000-B9-merged-rescore.log`: 22/22 identical to after T4. `1001-B9-sim-intermediate.log`: nominal PASS 254 s, ring max 0.1628/0.5, bottom-road max 0.1237/0.12 m/s (`within_speed_limit: True`), crosswalk stops 0.60 s / 0.3357 m and 0.58 s / 0.2697 m, `bay_s2` clearance 0.0405 m / 1.83 degrees; bypass_blocked PASS 192 s and kerb_pedestrian PASS 300 s each bottom-road 0.1237/0.12 (within tolerance). `1015-B9b-sim-roundabout.log`: empty PASS 33 s, ring 0.1608/0.5, data gate confirmed.

**AR5:** nominal bag had 2,183 `/mission/decision_record` messages with the 0.12 m/s `speed_zone` cap over [132.72, 198.18] s: 522 before, 40 during and 1,120 after `sl_bottom_road` holds; 1,045 before, 889 during `bypass`/`verify_lane_return`, 249 after the maneuver. `cap_owner` was `speed_zone` whenever lowest and `bypass` when lower; no mission phase became `speed_zone`. Bottom-road zone is practice data pending the real arena; tolerance is provisional; by user decision authority enforces only global `max_speed`; no speed-sign detector.

**B9c:** merge `460a6e0`; T1–T3 `fd252d0`, `7a8dad9`, `cb87d4c`; ticks `b4cad76`. Approved parallel-execution deviation: targeted `colcon build --packages-up-to uamc_authority` and authority tests instead of `test-ros.sh` (74 authority and 83 launch-setup tests passed); `0958-B9-merged-build.log` built all 14 packages together. Rescore 22/22 identical at T0, T1, T2; merged rescore matched B9b after T4. `1014-B9c-sim-parking.log`: free PASS 50 s, `bay_s2` 0.0397 m / 1.95 degrees; occupied PASS 16 s; uncertain PASS 17 s. `1001-B9-sim-intermediate.log`: nominal and kerb_pedestrian bay finishes accepted, clearances 0.0405 m and 0.0384 m. T2 node tests pin refusal for wrong bay, out of lines, turned, stale TF, broken dwell and missing bay. Authority's own check still uses localisation `map → base_link` shared with mission; independent camera bay-line checking is deferred to B11+, and no physical-car validation was performed.


## B10 (GR) run limits and readiness, done 2026-12-14

All results below are **simulation-only**; nothing validates physical readiness and no car tag moves. [B10 plan](2026-12-14-b10-run-limits-and-readiness.md). Run logs are in `~/.local/state/uamc/runs/`.

**Commits.** Plan merge `a664bff` (plan `d1c8744`); implementation merge `185500d`. T1 `499c819` refuses S-38 unknown overlay rules, keeping `visibility` informational-only. T2 `e45af38` adds §5 declared capability providers and S-24 live `/camera/image_raw` freshness of 0.50 s on all route tasks. T3 `4740314` adds S-27 authority's steady-clock run deadline, default 0 (off), cap 3600 s, reason `Run deadline expired`. T4 `9a73570` adds S-15 mission's continuous route-rule hold give-up, default 75 ROS s, cap 3600 s, reason `Hold give-up: <last hold reason>`. T5 `0e5ac49` binds and records `run_limits` and `capability_providers` in launch, with focused smoke assertions. T6 `05e2554` updates interface, decisions and package READMEs. Coordinator-approved test-only follow-up `55ad05b` adds remaining T2–T4 edge cases; focused authority and mission tests passed. Plan ticks `ff9a369`.

**Six user-approved defaults.** B10-C: 0.50 s camera freshness on all route tasks. B10-P: truth allowed only in Simulation; oracle, missing and placeholder providers refuse. B10-F: unknown zone rules refuse; `visibility` is informational-only. B10-D: deadline defaults to 0 (off), steady clock from accepted registration. B10-H: give-up defaults to 75 ROS s on the seven named route-rule waits, with release winning at the boundary. B10-S: S-33 start light stays out pending 16 December officials; S-29 car-bypass guard stays off, subsequently deferred until after car-model training by user decision in B11b Amendment 1 `ab87bc8`.

**Checks.** T5's single integrated `--packages-above` gate `1120-B10-T5-gate.log`: 2,544 tests, 0 errors, 0 failures, 5 skipped; both `route_reference_config_test` and `physical_practice_launch_test` pass on this base. Rescore of all 22 B1 baseline recordings at checkpoints `1044`, `1045`, `1107`, `1131`: 22/22 byte-identical at each.

**After-merge sims and probes**, domain 50, shared merged install `1141-B10-merged-build.log`:

| Run | Result |
| --- | --- |
| `1305-B10-sim-quick-ac.log` (AC power) | `qual nominal` PASS, 33 s, clearance 0.210 m; `basic nominal` PASS, 61 s, progress 5.48 m. |
| `1307-B10-sim-route-healthy-ac.log` (AC power) | `parking free` PASS, 49 s; healthy camera and sim truth providers qualify, normal B9c bay finish. |
| `1155-B10-sim-no-camera.log` | PASS, 16 s; refuses Ready: `Required capability camera_frames: unqualified provider missing`. |
| `1155-B10-sim-placeholder.log` | PASS, 18 s; refuses Ready: `Required capability signal_state: unqualified provider oracle`. |
| `1155-B10-sim-deadline.log`, `run_deadline_s=6` | PASS, 29 s; `outcome=3`, `reason="Run deadline expired"`, `progress_m=0.597`, `neutral_at_revocation=true`, `settled_speed_mps=0.0`. |
| `1158-B10-sim-give-up-retry.log`, `parking occupied`, `route_hold_give_up_s=6`, `run_deadline_s=0` | PASS, 31 s; `outcome=3`, `result_s=6.33`, `reason="Hold give-up: Bay occupied: not entering"`, `neutral_at_revocation=true`, `settled_speed_mps=0.0`. First attempt `1156` hit the known recorder-discovery flake. |

Earlier battery runs `1146`/`1148`/`1150` hit GPU P4 throttling and approximately 0.18× Gazebo RTF at 8–10 s, tripping the 0.35 s wall-clock scan timeout across qual, basic and parking; clean passes followed immediately on AC power.

**Open / unverified / carried.** B10 route sims still used `truth_observer` for `route_landmarks`, `signal_state`, `conflict_occupancy` and `bay_occupancy` (B11a/B11b replace them with `observation_node`). The late-Complete deadline test checks an already-observed expiry, not the exact service-vs-timer serialization boundary. S-33 start light, the official time limit and intervention interpretation await the 16 December officials. S-29 car-bypass guard remains off, deferred past B11 as above. Physical launch is unchanged; no physical-car validation was performed. Wider integrated coverage remains B14.
