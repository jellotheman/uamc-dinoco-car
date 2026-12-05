# Increment 2 architecture Q&A — operator decisions and clarifications

> Archived operator decisions from Increment 2 planning. See the [physical navigation handoff](../development/handoffs/2026-12-04-pre-increment-03-physical-navigation.md) for later decisions and evidence.

Dated 2026-12-02, immediately after the architecture review that produced
[increment-2-architecture-plan.md](increment-2-architecture-plan.md). The
operator's questions resolved interpretation gaps the plan's evidence lanes
could not decide alone. These answers are operator direction, recorded so the
next increment's delivery skill starts from them rather than re-deriving.

Status markers: **[decided]** operator-confirmed direction ·
**[binding]** restates the rewrite docs' own rule · **[research]** verified
fact about the stack, with the caveat noted · **[open]** still an operator
decision, listed in the plan §f.

---

## 1. Was the module split always planned? — **[binding]**

Yes, at the responsibility level. The owner table in
[system architecture](../design/system-architecture.md) (written before
Increment 1 code existed) already separates Acquisition and perception, State
estimation, Course and route selection, Mission, Maneuver reference
generation, Tracking, Motion authorization, Vehicle adapter, and
Operator/recording. The pre-existing hand-off directed Increment 2 to
"separate reusable reference tracking from qualification policy, then
separate continuing waits and progress from the qualification finish before
introducing bypass behavior," while "avoiding empty packages and a
file-move-only refactor."

What was decided only in this review: the concrete package names and the
S0–S7 migration sequence. What was always planned: the split itself, at the
owner level, done increment-by-increment.

## 2. Perception split timing — **[decided]**

The perception package split (`uamc_practice` → `uamc_perception` and the
other re-homes in plan §b) happens **next increment** — it is Increment 2
work, not something that should have landed in Increment 1. Increment 1's
single `uamc_practice` package was an acceptable container for the first
capability; the plan's S5 re-home is sequenced deliberately *after* the
behavior extractions (S1–S4) so no package is created before a deep module
exists to fill it.

## 3. Localization and the EKF — **[decided]** with a **[research]** caveat

The BNO055 IMU exists on the physical car. `robot_localization`'s EKF
(configured per-node in the `ekf.yaml`-style config, as in v1's
`ros2_ws/src/bringup/config/ekf.yaml`) supports enabling/disabling each input
per sensor in the config, so it can run **IMU-only**: fusing acceleration and
orientation without wheel odometry. Caveat recorded in the docs already:
double-integrated acceleration drifts fast in practice, so the IMU-only EKF
supplies orientation and short-horizon acceleration, not absolute position;
v1's hairpin drift was observed with *wheel+IMU*, and the no-wheel profile is
weaker still. Localization is therefore **planned but gated**: configure
`robot_localization` IMU-only as a commissioning experiment when the car is
available; the full localization increment (state estimation feeding
reference generation) waits for the wheel odometer.

## 4. RPP / rolling costmaps / wheel odometer — **[binding] + [research]**

The costmap question: a *local costmap* is the Nav2 Controller Server's map of
obstacle space around the car, built from the scan, used by its controllers
(like Regulated Pure Pursuit) to slow or stop the path; the *global costmap*
is for global planning. `FollowPath` with RPP requires `odom`, TF and a
rolling local costmap to run at all, and Nav2 is **absent from the installed
Jazzy prefix** — that is why the docs selected the small sensor-relative
geometric tracker for the no-encoder profile, with the Nav2 trial protocol
recorded in [system architecture](../design/system-architecture.md) for
when richer state exists. The tracker sits behind a reference seam
specifically so switching to RPP later is an adapter swap, not a rewrite.
RPP is *not* gated by the costmap alone; it is gated by the wheel odometer
(via `odom` and TF) — the costmap requirement follows from the Nav2
controller design.

## 5. Dijkstra / GraphML routing — **[binding]**

The organizer's GraphML course references (linked from
[techfest track reference](../reference/techfest-racetrack.md)) are the
intended source for route graphs. Per the architecture doc: a graph becomes
useful when the layout and task require the system to choose among
alternatives. Increment 2 (stop-line crossing wait + fixed bypass) has no
alternatives, so routing stays mission data (a named movement sequence); the
GraphML loader + Dijkstra + spline reference (AD's proven shape:
`PathPlanner.cpp` graph routing + spline resampling) enters at the
Intermediate Heat's route assignment, as `uamc_route` in the tentative
layout. The team can still hand-label practice routes before then.

## 6. Is the plan the basis for Increment 2? — **[decided]**

Yes: it is the design input for the Increment 2 delivery — the restructuring
steps S0–S5 *are* increment-2 work items, and S6 (crossing observation +
bypass reference) is the Basic Heat capability itself. It is not a throwaway
intermediate step. Before pointing the delivery skill at it, the §f open
decisions should be grilled and settled; settled bindings then get recorded
into the rewrite docs (architecture + ICD) so the docs remain the authority
and the plan does not drift from them.

## 7. What to read next increment — **[decided]**

The next increment's delivery skill should start from:
1. [increment-2-architecture-plan.md](increment-2-architecture-plan.md)
   — target layout, migration sequence S0–S7, verification split, commit
   checkpoints;
2. this file — operator decisions and the reasoning behind them;
3. [target-architecture-overview.md](target-architecture-overview.md) — the
   one-file sketch of the intended end state (architecture in brief,
   tentative tree, runtime graph). Provisional by design: it changes with
   each increment's evidence and decisions, and the authority docs stay clean
   — never cite it as a reason to build something;
4. the [rewrite plan](../design/README.md) event mapping and
   [verification gates](../design/verification-validation.md) for the Basic
   Heat requirements (REQ-BASIC-01…05);
5. the [qualification rehearsal wiki entry](../wiki/2026-12-02-qualification-rehearsal.md)
   for the Increment 1 regression baseline that S0 freezes.

## 8. Confidence in the rewrite docs — **[decided]**

The five rewrite docs plus wiki are intended to carry the project to a fully
functional system increment by increment, with each delivery recording its
dated decisions and evidence in-repo. The one gap this review exposed — file
layout is produced per-increment by the delivery process, not by the
authority docs — is now closed for Increment 2 by this pair of files living
in `docs/development/`. Expect the same pattern per increment: authority docs
say *what and why*, the development folder records *how this increment did
it*.

---

Open decisions from plan §f remain open until grilled: typed authority verbs
(§f.1), RunIdentity composites (§f.2), `uamc_assessment` package vs
header-only (§f.3), package-per-owner vs `uamc_driving` (§f.4), physical
adapter timing (§f.5), moving-traffic process deferral (§f.6).