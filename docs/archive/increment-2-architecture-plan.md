# UAMC v2 — Increment 2 architecture decision plan

> Archived plan for Increment 2. See the [Basic Heat rehearsal](../wiki/2026-12-04-basic-heat-rehearsal.md) for the delivered checkpoint.

Provenance: produced 2026-12-02 by a read-only architecture review (codebase-design
+ improve-codebase-architecture process) run as four fresh subagent evidence lanes
(v2-walk, AD lessons, v1/Dinoco physical lessons, ROS 2 structure research) plus a
synthesis pass, against `HEAD f2c80bc` and the [system design](../design/README.md) authority set. Evidence
inputs live in session state outside the repo; citations are to the tree and docs.
Companion operator Q&A that resolved interpretation questions on 2026-12-02:
[increment-2-qa.md](increment-2-qa.md). This plan is design input for the Increment 2
delivery, not a rewrite-docs amendment: bindings it proposes (typed authority verbs,
RunIdentity composites) conflict with current ICD shapes and stay open decisions until
the operator adopts them into the rewrite docs.

Scope: Increment 2 (Basic Navigation Heat) restructuring of the 5-package / 4-node
qualification-practice stack. Read-only review of `HEAD f2c80bc` (clean tree).

**Evidence labels.** `Measured` = read directly in this session from the cited file.
`Inferred` = design reasoning, not observed execution. Inputs `v2-walk.md`,
`ad-lessons.md`, `physical-lessons.md`, `ros2-research.md` carry their own measured /
inference labels and were read in full. Authority is the [system design](../design/README.md) set, esp.
`system-architecture.md` owner table (system-architecture.md:51-62) and
`interface-control.md` bindings (interface-control.md:332-362).

Vocabulary: module, interface, implementation, depth, deep, shallow, seam, adapter,
leverage, locality. "Node", "process", "topic", "service", "action" are ROS platform
names, not substitutes for module.

---

## (a) Verdict on the current stack

### What Increment 1 got right (measured)

1. **Independent motion authorization is a real, owned module.** The owner table makes
   it independently executable and the sole final output
   (system-architecture.md:46, :60). In sources it is a separate executable
   (`uamc_practice/CMakeLists.txt:28`) checking intent, request, assessment, scan, lane,
   backend, recorder and motion before output (`motion_authority.cpp:296-356,
   408-461`). It is the deepest interface in the tree but earns its keep: the deletion
   test fails because its veto logic has no second home. Rehearsal evidence shows
   expired/obsolete/non-finite/wrong-source requests faulting neutral
   (wiki/2026-12-02-qualification-rehearsal.md:44-49).
2. **Source-age and advancement freshness is owned once.** `Sample<T>` encodes the
   dual-clock rule (`sample.hpp:12-40`): ROS time bounds source age, steady time bounds
   publisher advancement. Four nodes reuse it. Deleting it redistributes the rule to
   ~3 sites per node — it concentrates.
3. **The swept stopping assessment is the deepest module in the tree.**
   `stopping_assessment.cpp:42-242` hides ~200 lines of ray/path swept-corridor geometry
   behind two topics and one message. It passes the curved/adjacent/occluded/stale
   rehearsal cases (wiki:16-19). No second geometry keeps it; the deletion test fails.
4. **One launch entry point owns session composition and evidence.** Domain lock,
   Gazebo partition, flattened profile/limits dict, evidence directory protocol and
   recorder lifecycle live in one 226-line launch
   (`uamc_bringup/launch/practice.launch.py:66-207`). AD's lesson is the inverse: 4 of
   17 stale launches, hand-assembled real run (physical/ad evidence inputs) — v2 avoids it.
5. **Scoring truth stays off the runtime path.** `/sim/truth` is display/scoring only
   (`uamc_sim/README.md:41-45`); scorer reads independent world pose
   (`score_practice:10-20, 134-166`). This matches "keep evaluator truth out of
   perception, tracking and authorization" (system-architecture.md:158).

### What is genuinely shallow or mis-owned (measured)

- **F1 — `practice_mission.cpp` is one node, four concerns, shared mutable state.**
  Steering law (`practice_mission.cpp:240-262`), run lifecycle (`:197-204, 264-282,
  371-394`), approach speed/finish policy (`:315-341`) and progress integration are in
  one `drive()` (`:284-342`), coupled through `hold_` (`:307-318`) and
  `standstill_start_` (`:234-236`). It is the only file that fails the deletion test:
  deleting it disperses four thin concerns into their right homes instead of
  concentrating anything.
- **F2 — the authority interface is one operation byte with six verbs.**
  `ChangeAuthority.srv:1-12` packs ARM/STOP/RESET/REGISTER/COMPLETE/FAULT; per-op
  preconditions exist only inside the dispatch switch (`motion_authority.cpp:476-543`).
  A caller must read 595 lines to learn the interface.
- **F3 — freshness and identity policy re-implemented five times.**
  `sample.hpp:19` hard-codes a 25 ms future-skew while every other limit is a
  parameter; `motion_authority.cpp:231` gives the recorder a literal `1.0` while peers
  use `sensor_timeout_s`; `sim_adapter.cpp:64-70,141` use unparameterised 150 ms; the
  operator view uses 600/900 ms (`practice_view.cpp:88-94`). Run identity is four
  scalars copy-pasted into six messages (`AuthorityStatus.msg:2-6`,
  `AuthorizedDrive.msg:2-5`, `DriveIntent.msg:3-5`, `DriveRequest.msg:3-5`,
  `StoppingAssessment.msg:4-7`, `MissionStatus.msg:3-8`).
- **F4 — no automated test surface.** `grep BUILD_TESTING` over the five CMakeLists
  finds nothing; `practice_smoke.py` (424 lines) and `replay_smoke.py` (147 lines)
  are manual drivers, not build-registered tests. Every
  pure behaviour (lane fit `lane_perception.cpp:92-205`, swept geometry
  `stopping_assessment.cpp:42-242`, steering `practice_mission.cpp:240-262`, authority
  expiry `motion_authority.cpp:366-372`) is reachable only through a 35–70 s Gazebo
  launch.
- **F5 — four config sources, eight disagreeing defaults.** `practice.launch.py:141-148`
  flattens profile+limits+scene into one parameter dict, but node defaults disagree:
  `lookahead_m` 0.60 (`practice_limits.yaml:12`) vs 0.4 (`practice_mission.cpp:51`);
  `cruise_speed_mps` 0.16 (`:13`) vs fallback `max_speed` 0.24 (`:52`); lane spacing
  computed in launch (`:146`) vs 0.37 (`lane_perception.cpp:44`); adapter envelope 0.22/
  0.40 (`sim_adapter.cpp:31-32`) vs profile 0.24/0.50 (`profile.yaml:25-26`).
  Cross-node agreement is never asserted.
- **F6 — session_monitor is half a shallow relay.** `session_monitor.cpp:24-38` copies
  launch-known values into a message; `:46-58` does the real subscription-matching work.
  The relay half duplicates knowledge already computed in `practice.launch.py:93-107`.
- **F7 — one manifest, three independent interpretations.** `practice.json` is read by
  `scene.py:62-83` (SDF), `course_view.cpp:60-77` (centreline), and
  `score_practice:47-60` (`course_position`). The first two must agree on the lane the
  car is on; the third must stay independent; none enforces either property. New
  Increment 2 geometry (stop lines, crossings, bays) arrives in this same manifest.

### Justify or condemn: practice behaviour hard-coded in `uamc_practice`

**Condemn the house, justify the first binding. Do not pre-split into
perception/planning/control packages in Increment 2.**

The architecture doc's own rules settle this:

- "Course matching and route selection can first bind when a task needs them"
  (system-architecture.md:184). Increment 1 needed no route choice; the observed lane
  is the reference — so routing/logic packages would be empty.
- "Add a package or ROS endpoint where deployment, dependencies or an independent owner
  warrants one" (system-architecture.md:68-69). Four of the seven would-be packages
  (localization, utils, communication, persistence) hold nothing yet; the v2-walk
  naming table reaches the same conclusion (v2-walk.md, "Naming and ownership").
- Empty packages provide no capability. A perception/planning/control.split that
  ships one node each with no second adapter is indirection, not depth (SKILL: one
  adapter = hypothetical seam).

The *condemnable* parts are the name/placement of what exists, not the behaviour:
`practice_mission.cpp` is named after its task but holds the reusable tracker, and
`uamc_practice` is named after practice but holds authority + perception + assessment.
That mis-ownership is what the target layout fixes — not by adding empty packages.

How each later increment reconciles with the decision (inferred; authority =
event mapping, README.md:39-44):

| Later increment | Where it lands | Why no new package yet |
| --- | --- | --- |
| Crossing wait (Basic Heat) | mission state machine + intent hold | "healthy wait remains active, retains route and progress" (`interface-control.md:177-187`); it is run state, not a new owner |
| Route selection (Intermediate) | mission-owned in-process data (named movement sequence) | "A named sequence of movements can serve a known assignment" (system-architecture.md:56) |
| Parking | in-process maneuver reference generator | "Mission and reference logic may use ordinary C++ values in one process. Mission and tracking may share one process or library" (system-architecture.md:66-68) |
| Speed zones (Semifinal) | effective-session + mission speed cap | speed cap is a mission intent field (`DriveIntent.msg:4-5`); zone data is course config |
| Moving traffic (Finale) | **new observation + reference module, own process only if its rate/failure mode demands** | different rate, expiry and failure domain; the first genuine new-node candidate (v2-walk F8) |

The generalization is: **split on ownership and seams, not on the perception/planning/
control taxonomy.** The owner table ("Acquisition and perception",
"Maneuver reference generation", "Tracking") is the authority for where modules go;
the taxonomy is only a legacy reference.

---

## (b) Target package/node layout for Increment 2

```
ros2_ws/src
├── uamc_interfaces          (shared vocabulary + authority/lifecycle contract)
├── uamc_perception
│   ├── lane_perception      (unchanged)
│   ├── stopping_assessment  (thin adapter over uamc_assessment/core)
│   └── crossing_observation (new; occupancy/provenance for crossings)
├── uamc_assessment          (deep in-process swept-geometry library)
├── uamc_mission
│   ├── mission_node         (run lifecycle + task policy + effective-session consume)
│   └── reference            (in-process: lane or generated bypass; parking later)
├── uamc_tracking            (deep in-process steering/request producer + thin node adapter)
├── uamc_authority           (motion_authority, Q4/Q7 stay uamc_interfaces)
├── uamc_sim
├── uamc_bringup             (+ validated effective-session module)
└── uamc_operator
```

Per-package justification (responsibility ← owner table; interfaces; depth argument;
deletion test; adapters):

### `uamc_interfaces` — keep (no implementation)
- **Owner-table responsibility:** the wire binding module carrying provenance/identity
  fields demanded by `interface-control.md:332-362`; logical contracts are the doc, not
  this package.
- **Interface:** staying as-is for Increment 2 plus (1) a typed lifecycle request set to
  replace the six-verb byte (F2), and (2) a `RunIdentity`/`SourceRef` composite to end
  the four-scalar copy-paste (F9) — both proposed, both flagged as conflicts with the
  current `ChangeAuthority.srv` shape in (f).
- **Depth argument:** not applicable (declaration-only); it is the seam that makes the
  adapters real.
- **Deletion test:** deleting disperses 13 types into four consumers — keep.
- **Adapters/seams:** this package *is* the type-level seam; three live adapters cross it
  today (sim, operator, replay), so the seam is real.

### `uamc_assessment` — new, deep, in-process (removes the deepest logic from `uamc_practice`)
- **Responsibility:** owner table "Assess stopping clearance ... as a distinct product"
  (system-architecture.md:54). NOT the ROS node.
- **Interface:** `assess(scan, base_from_scan, footprint, curvature, horizon) ->
  Assessment-shaped values` — no ROS, no clock. Implementation = today's
  `stopping_assessment.cpp:42-242` moved verbatim.
- **Depth argument:** ~200 lines behind one function; highest leverage in the tree.
- **Deletion test:** delete it and swept geometry reappears in every future bypass/return
  consumer (Basic Heat needs exactly this on a generated reference, not the observed
  lane — REQ-BASIC-03, verification-validation.md:132).
- **Adapters/seams:** internal seam to the in-process caller is one adapter; the ROS
  topic `/perception/stopping` (as published by the stopping node) is the second — two
  adapters make the geometry seam real without exposing internals.

### `uamc_perception` — new home for observation products
- **Responsibility:** owner table "Acquisition and perception" (system-architecture.md:54).
- **Interface:** existing topics `/perception/lane` (`LaneObservation`) and
  `/perception/stopping` (`StoppingAssessment`); Increment 2 adds a crossing-occupancy
  observation with source/stamp/coverage/uncertainty (IF-OBSERVATIONS,
  interface-control.md:96-115).
- **Depth argument:** each product is a deep node behind a topic; the package exists to
  own the shared provenance rule that four products now need (D6). The `uamc_practice`
  name was wrong (perception code is not practice-specific).
- **Deletion test:** delete the package and the four products re-scatter into
  `uamc_practice` where the provenance rule already drifts (F3).
- **Adapters/seams:** two adapters — observed-lane input (camera) and generated-reference
  observation (bypass) — make the perception seam real by end of Increment 2.

### `uamc_mission` — split the monolith, not the behaviour
- **Responsibility:** owner table "Mission" (system-architecture.md:57).
- **Interface:** action `/mission/drive_practice` + `/mission/intent` + `/mission/status`;
  internally three in-process modules behind non-ROS interfaces:
  - **task policy** `(coverage, separation, measured_motion, dwell, approach_seen) ->
     hold | travel(speed) | finish | fault`, extracted from `practice_mission.cpp:291-341`;
  - **run lifecycle** register → activate → renew → withdraw, extracted from
    `practice_mission.cpp:197-204, 264-282, 371-394`;
  - **reference selector** (lane or generated bypass; parking later), which is the
    Increment 2 binding of IF-REFERENCE (interface-control.md:133-151).
- **Depth argument:** the durable part is run ownership + terminal outcome; the
  shallow part is the practice-only finish predicate. Extracting the policy lets Basic
  Heat *replace* the finish predicate with a resumable crossing wait while reusing
  tracker/lifecycle untouched (F1, REQ-BASIC-04).
- **Deletion test:** deleting the mission node would force four consumers to each keep
  their own run state and progression — it concentrates run ownership.
- **Adapters/seams:** `/authority/control` is one live caller, replay is the second —
  two adapters make the authority seam real; the task-policy in-process seam is justified
  by the crossing-wait replacement arriving this increment (SKILL: two adapters after
  replacement).

### `uamc_tracking` — extract `lane_steering` into a deep in-process module
- **Responsibility:** owner table "Tracking" (system-architecture.md:59).
- **Interface:** `(reference, geometry, lookahead) -> optional<steering_rad>` +
  a bounds-aware request producer carrying `source`, run identity, `lane_stamp`
  (IF-REQUEST, interface-control.md:235-245). Implementation = today's
  `practice_mission.cpp:240-262, 317-318, 346-362` lifted out.
- **Depth argument:** the pure-pursuit lookahead closure (`practice_mission.cpp:240-262`)
  is ~22 lines with no fixtures; behind a small interface it becomes a directly tested
  law (the "lane fit" gate in (d)).
- **Deletion test:** delete it and the steering law reappears in the bypass reference
  consumer and parking later — it is reused by the second maneuver, not just extracted
  for testability.
- **Adapters/seams:** observed-lane reference (Increment 1) and generated-bypass
  reference (Increment 2) are two adapters: the seam becomes real precisely when the
  second reference exists, so extract now to honor "mission may share one process or
  library but the seam goes where things vary."

### `uamc_authority` — re-home only; no behaviour change
- **Responsibility:** owner table "Motion authorization" (system-architecture.md:60).
- **Interface:** unchanged topics `/authority/control` (proposed typed per-transition
  request set), `/authority/status`, `/drive/authorized`.
- **Depth argument:** it is the safety-required owner; re-home to make the name match
  the invariant ("Run independently of mission and tracker").
- **Deletion test:** deleting this module is the one the whole architecture forbids; it
  concentrates veto and independence that would otherwise spread into every mover.
- **Adapters/seams:** `/drive/authorized` has the sim adapter (production) and the
  fixture that injects obsolete sequences (`practice_smoke.py:333-342`) (test) — two
  adapters = real actuation seam.

### `uamc_bringup` — add a validated effective-session module; keep launch as thin owner
- **Responsibility:** table "Bringup and vehicle description" (system-architecture.md:53).
- **Interface:** `load(profile, scene, limits, overrides) -> EffectiveSession` +
  `validate()`. One place asserts declared-vs-supplied key sets and cross-node agreement
  (`stop_near < stop_target < stop_far`, `cruise ≤ max_speed`, adapter envelope ≤ profile
  envelope). The launch already assembles the dict but cannot validate it
  (`practice.launch.py:78-80, 93-107, 141-148`).
- **Depth argument:** absorbs the F5 drift into one cross-check instead of eight
  silent defaults; provenance (provisional vs commissioned) has a place to land.
- **Deletion test:** delete the effective-session module and disagreement becomes
  invisible again while the session record still logs symptoms (F5's "cause vs symptom").
- **Adapters/seams:** sim + (future) physical/output-disabled profiles are two adapters
  — the deployment-profile seam is real even before the physical link ships.

### Packages refused for Increment 2
`uamc_description` (until both sim and physical consume one description),
`uamc_vehicle` (physical adapter only with verified hardware), `uamc_route`/`uamc_planning`
(a named movement sequence is mission data until a graph task arrives). All would be
empty today, violating "add a package where deployment, dependencies or an independent
owner warrants one" (system-architecture.md:68-69).

---

## (c) Migration sequence (small, reviewable, buildable; no empty packages, no move-only refactor)

Guardrails: top-level build must succeed at every step; every step ends with a committed,
individually reviewable change; no package is created before it has a deep module behind it.

- **S0 — freeze Increment 1.** Commit any pending rehearsal notes as evidence (already
  clean at f2c80bc). Establish the "Increment 1 still passes" checkpoint by running
  `practice_smoke.py nominal` and `replay_smoke.py` on the rehearsal bag. Nothing
  structural yet.
- **S1 — extract `uamc_assessment` with its own deterministic fixtures.**
  Move `stopping_assessment.cpp:42-242` into an in-process library with an interface
  `assess(...)`. The ROS node becomes a thin adapter over it. Tests move with the
  extraction: curved-flank, adjacent-in-path, occluded, short-horizon, stale-input
  cases as plain-gtest fixtures (previously only reachable via full launch).
  **Must pass:** `practice_smoke.py` nominal (same `/perception/stopping` bytes),
  `score_practice` geometry over the rehearsal bag, curved-flank rehearsal case.
- **S2 — extract `uamc_tracking` (deep) and `uamc_mission` task-policy seam.**
  Lift `lane_steering()` to a pure interface with fixture inputs; lift the policy
  predicate to `(coverage, separation, measured_motion, dwell, approach_seen) -> …`.
  Keep the mission node's external topics/semantics byte-identical. Tests move with the
  extraction: steering-law fixture, policy-transition fixture (nominal finish, adjacent,
  obstacle-fault, stop-during-approach).
  **Must pass:** `practice_smoke.py nominal/adjacent/operator_stop`, `replay_smoke.py`
  on the prior bag, `score_practice` unchanged on the prior run.
- **S3 — replace the practice finish predicate with a resumable hold + terminal driver.**
  This is the first *behaviour* change, not a move: introduce task-policy states
  `travel/hold/finish/fault` with resume, and keep the qualification task as the
  "obstacle_stop" policy that maps a hold+dwell to COMPLETE. REQ-BASIC-04's resume
  path replaces the dead-end `hold_` latch (`practice_mission.cpp:307-318`).
  **Must pass:** qualification nominal (unchanged outcome), and a new policy fixture
  asserting "clear after dwell resumes, stale input faults" (no Gazebo).
- **S4 — effective-session module + adopt the compiled defaults.** Introduce
  `EffectiveSession` validation; point all nodes at it; continue passing the same
  flat dict for backward compatibility in the launch. Fix the five recorded drift pairs
  (F5) by adjusting node defaults to the yaml (not the reverse).
  **Must pass:** `practice_smoke.py` startup-blocker cases, `score_practice` on a
  fresh nominal run, `session.json` field-level diff vs the prior run showing only
  profile-revision/bag-path differences.
- **S5 — re-home packages (no behaviour change).**
  Split `uamc_practice` → `uamc_perception` (lane + stopping), `uamc_mission`,
  `uamc_tracking`, `uamc_authority`. Build/launch unchanged; names change only. This is
  a packaging commit with zero semantic diff, made last so earlier structural commits
  stay small.
  **Must pass:** the full `practice_smoke` 20-case matrix and `replay_smoke` isolation,
  with identical topic names and identical `session.json` field names (rename runtime
  topics would invalidate the evidence chain — see physical-lessons evidence continuity).
- **S6 — crossing observation + reference generator behind their seams.**
  Add `crossing_observation` in `uamc_perception` and the bypass branch in
  `uamc_mission` reference selector + tracker. Both behind interfaces built in S2/S5.
  **Must pass:** Basic Heat whole-scenario and its withhold/prohibit variants
  (verification-validation.md:35); regression: qualification nominal.
- **S7 — wire types for authority verbs + run identity, then gtest at interfaces.**
  If operator approves the interface change in (f), replace the byte switch with typed
  per-transition requests and adopt `RunIdentity`/`SourceRef`. Deprecating the old
  `ChangeAuthority` topic is a separate commit from deleting it so replay bags remain
  readable.

Each structural step (S1, S2, S5) preserves the externally observable topics and
session JSON to keep the rehearsal bags as regression fixtures, not dead artifacts.

---

## (d) Verification strategy: deterministic module checks vs end-to-end

### Establish at module interfaces (small, deterministic, no Gazebo)
| Interface | Check | Lives with |
| --- | --- | --- |
| lane fit (`uamc_perception`) | curved/straight/gap/noise/skew → `valid`+reason (today `lane_perception.cpp:158-202`) | `uamc_assessment`/`uamc_perception` gtest |
| swept geometry (`uamc_assessment`) | curved-flank, adjacent, occluded, short horizon, stale scan, rear-corner sweep | gtest, fixtures from S1 |
| tracking (`uamc_tracking`) | lookahead closure over lane/geometry, clamp to `max_steering`, invalid/empty reference → `nullopt` (`practice_mission.cpp:240-262`) | gtest |
| mission transitions (`uamc_mission`) | travel→hold, hold→resume, hold→fault on stale input, finish predicate | gtest (replaces 5 full launches in F4) |
| authority expiry (`uamc_authority`) | frozen clock / paused process / stale stamp → revoke + neutral | gtest on the decision path (process-lifecycle fault cases stay in the smoke script) |

### Keep end-to-end (their subject *is* the process graph / deployment)
- Full `practice_smoke.py` matrix (S0 regressions): process SIGSTOP/SIGKILL cases,
  bridge/adapter/launch exit, clock pause/reset, recorder blocker, pending Start.
- Scored Gazebo/Qt checks: `score_practice` geometry (lane margin, finish clearance,
  dwell) and the Qt operator workflow (practice_view controls, delayed replies) —
  the rehearsal record is the reproducibility bar
  (wiki/2026-12-02-qualification-rehearsal.md:11-42).
- Replay checks stay whole-launch because isolation is the behaviour under test
  (replay_smoke.py:96-136 asserts domain isolation and no `/drive/authorized`).
- Basic Heat whole-scenario + wait-variants (withhold clearance, prohibit bypass,
  expire observation during wait) for REQ-BASIC-01…05 (verification-validation.md:130-134).

This is "replace, don't layer": narrow the smoke script to the ~10 cases whose subject
is the process graph, and move the pure-behaviour cases to fixtures (v2-walk D4).

---

## (e) Commit strategy (checkpoint plan; operator authorization remains the operator's to give)

The delivery skill gates commits on explicit operator authorization; the tree is clean
at `f2c80bc`. Recommended checkpoint order so later architecture changes stay
separately reviewable:

1. **Increment 1 evidence checkpoint** — wiki/evidence pointer only (no code), so the
   immutable rehearsal baseline is named before any restructure.
2. **S1 assessment extraction** — single deep module + its moved fixtures; easiest to
   review because the geometry is the most self-contained and highest-leverage.
3. **S2 tracker/policy extraction** — same motivation, separate review (the policy seam
   is the one later increments actually replace).
4. **S3 crossing-wait behaviour** — the first *semantic* Increment 2 change; keep it
   isolated from the package renames.
5. **S4 effective-session validation** — data-safety change; independent from behaviour
   so a config regression can be bisected alone.
6. **S5 package re-home** — mechanical commit, last among pre-Increment-2 changes.
7. **S6 crossing observation + bypass reference** — the Basic Heat capability itself.
8. **S7 interface-type migration** (only after operator approval in (f)).

Rule: no commit spans a move and a behaviour change (S3 and S5 are separate for exactly
that reason); no commit introduces an empty package. Each checkpoint's review gate is
the tie: "which tests moved, and which regression evidence passed in the commit message."

---

## (f) Open decisions to grill with the operator

1. **Replace the six-verb `ChangeAuthority` byte with typed per-transition requests?**
   *For:* shrinks the authority interface (F2); deep implementation stays, callers stop
   reading 595 lines; future crossings/parking/junction verbs don't pile onto one byte.
   *Against:* changes a rehearsal-recorded service; requires a deprecation bridge for old
   bags/replay; larger Increment 2 diff. **Flag:** direct edit to the current
   `ChangeAuthority.srv` shape conflicts with the bindings at
   interface-control.md:212-233 unless adopted as an explicit revision.
2. **Adopt `RunIdentity`/`SourceRef` composites now?**
   *For:* one owner for the six-way copy-paste (F9); new Increment 2 provenance fields
   (route revision, crossing occupancy age) don't multiply again.
   *Against:* touches six messages at once; smallest-first philosophy says defer to the
   increment that adds the first new field. **Flag:** conflicts with the current
   field-level message shapes (F9 list) — a schema migration, not additive.
3. **Is `uamc_assessment` a separate package or a header-only library inside
   `uamc_perception`?**
   *For separate:* two adapters (ROS node + in-process caller) and it is the most
   reused geometry; its own package signals ownership.
   *Against:* small; header-only avoids an extra package until the physical camera/scan
   consumers prove the first reuse.
4. **Splitting `uamc_practice` — package-per-owner (4 packages) vs a single
   `uamc_driving` with sub-libraries?**
   *For 4:* owner table maps 1:1 and each module is independently reviewable/ownable;
   the authority invariant is visible in the package name.
   *Against:* more CMake/package churn; deployment is still one launch for all four.
   This is the single biggest layout decision in (b).
5. **When does the physical adapter (`uamc_vehicle`) get created — now-empty-but-referenced
   or at commissioning?**
   The physical lessons require it as a *deployment profile*, not a package, until
   verified hardware exists; the actuation seam already entrenches the second adapter.
   Confirm "no package until bench evidence" holds.
6. **Defer moving traffic's separate process to the Finale?** v2-walk F8 infers a new
   process for traffic observation; confirm the crossing observation stays in-process
   for Increment 2 so no process seam is added before the fault taxonomy has an
   in-process expression.

---

## Evidence-input note (measured vs paraphrased)

The `ros2-research` piece explicitly states its docs.ros.org / nav2 / Autoware lines are
paraphrase, not live quotes (`ros2-research.md` "Scope note", "Missing evidence"). This
plan treats its *reasoning* as usable but does not cite any external doc line as
authoritative; every load-bearing claim above is grounded in local `f2c80bc` source or
the [system design](../design/README.md) authority set, which is the requirement for citation here.