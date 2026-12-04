# UAMC v2 handoff — Increment 2 delivery, part 2

Prepared 2026-12-04. Continue with the behavior-preserving organization of
`uamc_authority`. The ready-to-paste brief is
`docs/development/motion-authority-source-refactor-prompt.md`. Paths below
are relative to the v2 checkout unless written with `~`.

## Establish the checkout

The recorded baseline is Ubuntu-24.04 WSL, `~/projects/uamc-v2`, branch
`v2`, HEAD `4bf70c9ac622b9310ce8a6ac45ccb8f7cb1db5f9`. At that checkpoint
the branch was ten commits ahead of `origin/v2`. The handoff organization
and prompt are documentation changes made after that checkpoint. Verify root,
HEAD, the working tree, and the available commits on the host you use. The
Windows project folder is a pointer. Use `~/projects/uamc` as read-only v1
reference evidence. A new checkout needs the recorded commits. ROS bags,
scratch installs and the delivery tracker are separate local artifacts.

Start with `AGENTS.md`, `README.md` and
`docs/development/handoffs/README.md`. The handoffs in that directory are
dated snapshots. Earlier HEADs, authorization notes, and pending work in them
describe their handoff dates.

## Work completed in Part 2

- Opened from the S6 70% snapshot left by Part 1. The live gate exposed a
  clock QoS import error, course marking fit dropouts, an inclusive lane-grid
  boundary error and a Gazebo steering clamp. Scoped corrections were
  verified against preserved recordings, deterministic fixtures and a focused
  simulator probe before the nominal and variant matrix. S6 was committed as
  `b4933a4`. Start from the committed tree. The earlier trial logs remain
  evidence for the failures they captured.
- Committed the S7 binding as `5940c4c` and the runtime migration as
  `32b8b3c`. Live authority uses seven typed services. The existing topic
  paths carry versioned run identity and source stamps. Session JSON and the
  action binding were preserved. Old types remain available for native archive
  replay and scoring. See
  `docs/rewrite/interface-control.md#s7-authority-and-provenance-binding`.
- Verified a clean nine-package S7 build with 172 colcon entries, six
  independently scored Basic cases, Qualification nominal and nine affected
  Qualification regressions, and four native replays across both wire
  generations with a separate disarmed live graph. Both Basic Qt playback
  checks passed. The original S6 stale run passed smoke and failed its
  scorer; the earlier summary overstated that score. The receipt-order
  correction independently scored both preserved stale bags successfully.
  Check the JSON verdict as well as wrapper status. The fresh Basic return
  margin was positive and narrow. See the dated rehearsal for measurements,
  test limits and open gates.
- Committed S8 closeout documentation as `4bf70c9`. S8 added the authority
  source map, clarified the existing header contracts and recorded the full
  follow-up inventory. The authority implementation still has the inline
  1,080-line node class. Its small header exposes the node factory.
  Assessment already has an installed interface for its three geometry
  queries.

## Authoritative references and evidence

- `docs/rewrite/README.md` leads to the five governing documents. For this
  follow-up, use the authority and run responsibilities in
  `docs/rewrite/system-architecture.md`, IF-AUTH and the S7 binding in
  `docs/rewrite/interface-control.md`, the shared RUN/SAFE requirements in
  `docs/rewrite/system-requirements.md`, and the affected replay and scenario
  gates in `docs/rewrite/verification-validation.md`.
- `docs/development/increment-2-qa.md` and
  `docs/development/increment-2-architecture-plan.md` explain the layout and
  earlier decisions. Settled S7 choices are recorded in the current interface
  binding and checkpoint history. The optional S6 ICD amendment remains a
  separate proposal.
- `docs/rewrite/wiki/2026-12-04-basic-heat-rehearsal.md` records committed
  baselines, measured results, the stale-score correction and open gates.
  `ros2_ws/src/uamc_authority/README.md` and
  `ros2_ws/src/uamc_assessment/README.md` map the node and library seams.
- If the local evidence exists, use
  `~/.local/state/uamc/rewrite-delivery/increment-02.md` as the historical
  delivery tracker. Under its `increment-02-evidence/` directory, start with
  `s7/checkpoint-audit.json`, `s7/stale-proof-fix/`,
  `s7/replay-matrix-resume/`, `s8/authority-assessment-review.md`,
  `s8/closeout-inventory.md` and `s8/documentation-checks.md`.
  If evidence is absent on another host, cite the checked-in rehearsal and
  establish fresh evidence for claims that require a local run.

## Next scope

Review the actual node, factory and public ROS fixture, then propose the
smallest private header and source split that improves navigation. Candidate
groups are ROS wiring, input and permission checks, and terminal/finish proof.
Preserve the existing state owner, callback and clock semantics, topics,
services, identities, revisions, reason strings and neutral-output behavior.
Keep the assessment public interface and its three query contracts in place.
Treat a reusable policy extraction, changed ordering, or wire change as a
separate decision. Use the companion prompt for checkpoints and verification.

Keep physical actuation disabled. Installed-vehicle commissioning, official
organizer evidence and independent live teammate verification remain separate
gates. Keep independent scoring truth outside runtime and replay isolated and
non-actuating. Handle future host access separately from this brief.

## Suggested skills

- Invoke `chief-of-staff` for cold Terra delegation and file-backed progress.
- Invoke `codebase-design` in the structure scout. Use
  `improve-codebase-architecture` if the proposed seam needs a deeper review.
- Invoke `tdd` for a concrete regression that the public fixtures miss.
  Use `diagnosing-bugs` if a verified behavior changes unexpectedly.
- Invoke `code-review` for separate Standards and Spec reviews before any
  checkpoint commit, and `handoff` again if a session boundary interrupts work.
