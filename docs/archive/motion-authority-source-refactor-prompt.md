# UAMC v2 — Motion authority source organization follow-up

> Archived brief for the completed refactor. See the [authority package source map](../../ros2_ws/src/uamc_authority/README.md#source-navigation) for the resulting layout.

Refactor the private motion-authority implementation after Increment 2.
Make it easier to find the ROS wiring, input and permission checks, and
terminal proof without changing the verified behavior. This is a
maintainability checkpoint on the completed Basic Heat baseline.

## Workspace and baseline

Use the `v2` branch in Ubuntu-24.04 WSL at `~/projects/uamc-v2` when working
on the existing host. For another host, use its actual source checkout and
verify it contains `4bf70c9` and ancestors `32b8b3c`, `5940c4c` and
`b4933a4`. Report `git rev-parse --show-toplevel`, HEAD, branch and working
tree before editing. The Windows project folder is a pointer. Preserve any
handoff/documentation changes already present. Use `~/projects/uamc` as
read-only v1 reference evidence when available. Reference clones `~/projects/AD`
and `~/projects/dinoco-autonomous-car` are optional evidence for a specific
structural question. Commit or push only with my explicit authorization.

## Read before editing

1. `AGENTS.md`, root `README.md`, and
   `docs/development/handoffs/2026-12-04-increment-02-delivery-part-02.md`.
   Use the handoff directory index for the preceding delivery history.
2. `docs/wiki/2026-12-04-basic-heat-rehearsal.md` and the relevant
   sections of `docs/design/system-architecture.md`,
   `system-requirements.md`, `interface-control.md` and
   `verification-validation.md` in that same directory. Read IF-AUTH, the
   S7 binding, shared RUN and SAFE requirements, and the affected gates.
3. `ros2_ws/src/README.md`, plus the `uamc_authority`, `uamc_assessment` and
   `uamc_bringup` package READMEs. Inspect the authority package's
   `CMakeLists.txt`, `src/main.cpp`, `src/motion_authority.hpp`,
   `src/motion_authority.cpp` and `test/test_terminal_continuity.cpp`.
   Inspect the installed `uamc_assessment/assessment.hpp` contract before
   proposing changes around its consumers.
4. If present locally, read
   `~/.local/state/uamc/rewrite-delivery/increment-02-evidence/s8/authority-assessment-review.md`
   and the S7 checkpoint audit referenced in the handoff. Local logs, bags and
   installs may be missing on a new host. Record what you actually have and
   establish a fresh baseline when required.

Rewrite contracts govern. Use the earlier QA and architecture plan to
understand settled choices. Surface any conflict before changing the binding.

## First deliverable

Send a concise, source-cited map of the current node and its shared state.
Explain what the factory already gives callers, which responsibilities can be
organized privately, and where safety depends on ordering or shared clocks.
Propose the smallest concrete header and source layout, with a test matrix
and one reviewable checkpoint. Reuse the package and its internal library.
Prefer private declarations and out-of-line implementations if they improve
navigation. Explain any alternative that better fits the evidence. Flag a
reusable policy extraction or new runtime boundary as a separate design
decision for me. Record the plan and evidence paths in a dedicated local
follow-up record before implementing.

## Implementation boundaries

- Organize the existing node in place. Preserve the factory entry point,
  executable and process topology, declared defaults, parameter validation,
  QoS, callback groups, executor and timer order, clock semantics and state
  ownership. Keep private headers internal to the package.
- Preserve every existing wire contract. Keep V2 topic types, typed service
  paths, session JSON, action and archived schema handling. Stop remains
  direct and session-scoped. Cancel applies only to its matching run or
  reservation. Preserve source joins and expiry, revision checks, output
  curvature and speed bounds, neutral and reason strings, and continuous
  finish-dwell proof for Qualification and Basic Heat.
- Keep the assessment library interface and its three queries stable. Keep
  controller and estimator experiments, physical integration and later event
  capabilities outside this refactor. Physical outputs remain disabled.
  Scoring truth stays outside runtime and replay stays isolated and
  non-actuating.

## Execution and verification

Use fresh Terra scouts with narrow briefs and file-backed reports.
Run `codebase-design` in the structural scout. Use
`improve-codebase-architecture` or primary-source `research` for an actual
design or ROS convention question, with file and line evidence for what you
adopt. The main chat handles decisions and integration. Keep one writer per
overlapping path. Give meaningful 10% progress updates.

Establish the existing terminal-continuity gtests as the baseline. They
exercise direct Stop, reservation and cancellation, stale and reordered
sources, paused clock, interrupted dwell and obsolete finish proof. Use
`tdd` for a narrow missing regression at a public seam. Then build the
affected packages and rerun the focused fixtures. Inspect the diff for
mechanical relocation and unchanged decision paths. Use a fresh Standards
and Spec review through `code-review`.

At the checkpoint, run the affected Qualification and Basic smoke and
independent-scoring checks through the documented entry points, including
direct Stop and a required-input loss case if the touched boundary warrants
them. Verify old/new replay and a disarmed live companion graph when replay,
recording or exposed behavior changes. Ground the exact matrix in the diff and
the governing acceptance rules. Measure against the declared thresholds and
check scorer JSON verdicts as well as exits. Preserve first failures and
diagnose them before retrying. Delegate builds and tests one workload at a time.
Write exact commands, exits, measurements and bag/log paths to disk. Keep raw
output out of chat and clean up task-owned processes between batches.

## Checkpoint and final report

Keep the structural reorganization separate from behavior changes and design
revisions. Before asking for a commit, report the exact diff, what moved,
which fixtures and runtime checks passed, and where the evidence lives.
State deviations and unverified claims explicitly. Link the updated local
record and any affected package navigation. Ask for the checkpoint
authorization before committing. Stop at that boundary if approval is the
only remaining step.
