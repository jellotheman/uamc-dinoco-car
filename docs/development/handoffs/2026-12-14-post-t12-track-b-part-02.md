# Post-T12 Track B, part 2: B3b to B8 done, B9 next

Written 2026-12-14 (UTC+0 machine clock) on branch `increment-3`. Every claim
below was true then, but the car commissioning session works in the same
worktree and may have moved things on: check `git log`, `git status` and
`git worktree list` before acting on any of it. Everything here is
simulation, replay or unit-test evidence. None of it is physical evidence.

Earlier notes in this series:

- [Part 1](2026-12-13-post-t12-track-b-part-01.md): B1 to B5 done, B3b
  planned. Its sections 6 and 7 (working preferences, machine) still hold and
  are repeated below.
- [Stage C close](2026-12-13-increment-03-stage-c-close.md): what T12
  delivered and the checks the reduced gate skipped.
- [Architecture discussion](2026-12-13-architecture-discussion.md): the review
  and plan discussion that led to the current plan.

## 1. Context ingestion (read in this order before any work)

1. **Read the [post-T12 plan](../plans/2026-12-13-post-t12-task-architecture.md)
   literally and in its entirety, from top to bottom.** It opens with a
   read-in-full notice and the **Working method for Track B**. That section
   holds the user's standing rules for this work (roles, worktrees, logging,
   merging, the machine, flakes, records), so read it before anything else.
   Then read:
   - the **Current plan**: Track A (car) and Track B (sim) steps B1 to B15,
     with checks and fallbacks, and the coverage table;
   - the history sections;
   - the dated records at the end: B1, B2, B3 and B3′, B5, B4, B3b, B6, B7a,
     B7b, B8a and any later ones.

   Do not skim. Agents that read only their own row have missed binding
   rules before.
2. `AGENTS.md`, the [root README](../../../README.md), the
   [docs index](../../README.md), the [testing guide](../../guides/testing.md)
   and the [workspace README](../../../ros2_ws/src/README.md). Then build a
   view of the docs tree with `find docs -name '*.md' | sort`.
3. Reviews behind the plan:
   - the [architecture review](../reviews/2026-12-13-increment-03-task-architecture.md),
     for D-1 to D-11 and sections 6 to 8;
   - the [scenario trace](../reviews/2026-12-13-scenario-trace.md), for gaps
     S-1 to S-38;
   - the [analysis](../reviews/2026-12-13-architecture-review-analysis.md).
4. The task plans of this series, all in `docs/development/plans/`:
   `2026-12-13-b4-mission-moves.md`, `-b5-sim-props.md`,
   `-b3b-session-settings.md`, `-b6-repeat-visits.md`,
   `-b7a-steering-seam.md`, `-b7b-costmap.md`,
   `2026-12-14-b8a-lane-source.md`,
   `2026-12-14-b8b-route-estimate-and-latches.md`, and the B9 plans if
   written (see section 4).
5. When a step touches them:
   - the [cheap-check ladder and offline rescore recipe](../../wiki/2026-12-13-sim-feedback-speed.md)
     (§2 and §5);
   - the [decisions log](../../wiki/2026-12-10-increment-03-decisions.md);
   - the package READMEs of whatever the step edits;
   - the [interface contracts](../../design/interface-control.md).
6. Memory: the user's auto-memory, `MEMORY.md`, has the rules:
   - runs visible to the user;
   - one build or Gazebo at a time;
   - B-step task plans, with an Opus planner and a Sonnet implementer.

   The plan's working method says the same things.

## 2. Checkpoint

- **Branch:** `increment-3` in `/home/sreer/projects/uamc-increment-3`.
  See section 3 for the HEAD at the time of writing.
  - Nothing since `744ebf5` has been pushed: `increment-3` is many commits
    ahead of `origin/increment-3`.
  - **Ask the user before any push.** Approval covers one push only.
- **Shared worktree.** The car commissioning session (Track A) commits in the
  same worktree. Never stage, revert, stash or reformat its files. If its
  uncommitted files block a merge, ask the user to have them committed.
- **Worktrees:** step worktrees are `/home/sreer/projects/uamc-<step>` on a
  branch per step; the coordinator removes each after merging. The other
  worktrees (`uamc`, `uamc-a6-phys`, `uamc-v2`, the `inc3-stage-c` codex
  worktree) belong to earlier work.
- **Builds:** the incremental install for `increment-3` is
  `~/.cache/uamc-ros-ws/a36c53608e60/install` (rebuilt by each merged gate).
  Python-only work can reuse it. Each new worktree's first build is a full
  build (ccache keys on the checkout path).
- **Evidence:** `~/.local/state/uamc/rewrite-delivery/increment-03-evidence/`,
  one folder per step (`B1-baseline/`, `B2/`, `B3b/`, `B4/`, `B6/`, `B7a/`,
  `B7b/`, `B8a/`, ...). Each step folder holds `rescore.sh`, `compare.sh`
  and the `-merged` variants; copy them for the next step and change the
  worktree path. **Identity baseline:** the newest step's `after-merged/`.
- **Logs:** every run is in `~/.local/state/uamc/runs/`, named
  `HHMM-<step>-<what>.log`.

## 3. What was done since part 1

The plan's dated records hold the full results. All sim-only.

| Step | Merge | Result in one line |
| --- | --- | --- |
| B3b session settings (G2 part 2) | `f0097b8`, record `f032b03` | Mission numbers scorers re-stated now come from `uamc_bringup/config/route_rules.yaml`, passed to the mission with no code default and recorded in `session.json`; scorers read them, older recordings use `LEGACY_ROUTE_RULES`. 22 rescores identical; `intermediate nominal` pass |
| B6 repeat visits (G5) | `46557b4`, record `9a02832` | Guard, one handler and one verdict per visit (`<id>@<n>`), S-17 crossings inside a bypass refused, S-20 roundabout entry names its ring zone. Gazebo cannot drive a two-pass route at 0.411 m, so per-visit is unit-tested only |
| B7a steering seam (G6 + Q-4) | `6ae9afc`, record `57a417a` | One steering choice `route_steering()` with the hold freeze; parking and bypass share `ManeuverPath` / `track_maneuver` |
| B7b costmap (GC, S-16, S-29 guard, S-37) | `20a6c48`, record `7be529e` | Shared car costmap window 6 m (user decision); bypass reads clearance from `/local_costmap`; RPP checks against it; new case `intermediate bypass_blocked`; S-16 hold; S-29 guard off until B10 |
| B8a lane source (GL part 1) | `710a844`, fix `fcbef62`, record `f24b6d3` | Lane camera steers inside three painted spans on route tasks; stale lane falls back to the course reference with a reason; authority requires the course reference; new case `intermediate lane_dropout` |
| B8b route estimate and latches (GL part 2) | see the plan's B8b record | S-21 yield latch, S-23 dead-reckoning check at start, S-8 lane correction in the localizer, S-22 camera stop lines wired but off |

B10 was **not** started: the user stopped this session's work after B9 and
asked for this handoff instead.

## 4. Next actions, in order

1. **Check where B8b and B9 stand** in the plan's dated records and
   `git worktree list`. If a B9 worktree (`/home/sreer/projects/uamc-b9`,
   branch `b9-rules`) exists with a plan but no merge, continue from its
   plan's ticked items.
2. **B10** (GR, run limits and readiness), as the Current plan orders it:
   an Opus planner writes the task plan first, then a Sonnet implementer.
   Note: B7b's S-29 guard is switched on in B10.
3. Then B11 (GP), B12 (GV-b), B13 (GS-b), B14 (integrated gate), as the
   Current plan orders them.
4. **Docs pass** (the user's standing rule): after each stage or partial
   delivery, a Sonnet subagent updates guides, package READMEs and indexes,
   and marks what is unfinished. Not done since part 1.
5. **Ask before pushing.**

## 5. Open items and risks

- **Turning-radius red (car side, accepted by the user for now).**
  `route_reference_config_test` fails: the car's measured
  `min_turn_radius_m` is 0.592 m, the course reference is drawn at 0.411 m.
  Owner: Track A.
- **Car re-check before the car's tag moves past `20a6c48` (B7b):** Pi CPU
  with the 6 m costmap window (14,400 cells), bag size, and floor returns at
  2 to 3 m inside the new 3.0 m obstacle range.
- **Recorder start-up flake** (no owner yet; needs one before B14): the
  recorder sometimes starts without the perception topics; Ready times out
  with "Recorder missing, stale or blocked". It always passed alone.
- **Replay limit** (T12 open item, no owner): `test-replay.sh` stops after
  75 s, shorter than an Intermediate recording (about 221 s).
- **Launch teardown flake:** a launch sometimes does not shut down after
  SIGINT; passes alone.
- **Unverified in Gazebo:** two-pass routes (B6); the S-29 guard (off);
  costmap occlusion in other layouts (B7b); lane use on the signal and
  roundabout routes (very short or no spans, B8a); steering jumps at lane
  handoffs on curves (B8a).
- **Findings for later:** a route passing a bypass twice gets the unclear
  message "does not follow the route"; `HandlerProposal.feature_id` is never
  set; `score_signal` and `score_roundabout` still refuse repeat routes.
- **Decisions waiting on the officials (16 December):** traffic side and
  stop-bar positions (switches on B8b's camera stop lines, S-22); start
  light (S-33); a pedestrian waiting beside a crossing. Waiting on car data:
  whether the car may keep driving on the lane while dead reckoning (S-23,
  C4).
- **Usage limits:** on 2026-12-14 the Opus monthly spend limit stopped an
  Opus subagent (reset given as 18 December, 23:00 UTC). If Opus is not
  available, ask the user before letting a Sonnet agent plan a B step.

## 6. Working preferences (from the user; keep them)

The plan's working method holds the full set. The ones a new session most
often gets wrong:

- **Read the whole plan file literally** before acting, and re-read it after
  any compaction. Context ingestion comes first in every session.
- **Every B step:** an Opus planner writes the task plan in
  `docs/development/plans/` (committed alone, indexed), then a Sonnet
  implementer follows it. The main session coordinates (chief of staff) and
  never nests a coordinator. The planner may split a step (B7a/B7b,
  B8a/B8b) to keep each half reviewable.
- **Worker briefs** say: read the whole plan first; follow the task plan
  literally, one commit per ticket, tests red first; stop and report on the
  plan's stop list; skills `tdd` and `codebase-design`; Context7 for library
  APIs; every run through `run-logged.sh`; **run commands in the foreground**
  (blocking, timeout 600000 ms), no background tasks, so that worker
  notifications do not flood the coordinator; run the whole
  `--packages-above` gate of each touched package before each commit.
- **The machine:**
  - At most one build or one Gazebo at a time, and never start a sim while
    another session compiles (check `pgrep -a cc1plus`).
  - Parallel workers build only their own package, at half the compile jobs.
  - Python-only workers do not build.
  - Workers never run Gazebo; the coordinator runs sims after merging, on
    domain 50 (never 97), and stops the ROS daemon after.
- **The user wants to see every run:**
  - Everything goes through `./scripts/run-logged.sh` into
    `~/.local/state/uamc/runs/HHMM-<step>-<what>.log`.
  - No watcher, polling or `until pgrep` loops.
  - The user dislikes `| tail` hiding output in task cards.
- **Reports:** no periodic progress reports while waiting on a worker
  (they use up context). Report only when a step completes, fails or stops,
  or when the user asks. Keep reports short: outcome first, plain words,
  what is sim-only and what is on the car, then a list of every check run
  and its result. Never answer a worker notification with an empty or
  one-character message.
- **Remarks are not always directions.** If a user remark could be either a
  question or an instruction, answer it as a question; do not change the
  working method or memory on it without a clear instruction.
- **Checks match the change size.** Unit test, then incremental package
  tests, then the named sim cases. A failing case is rerun alone once; the
  user may waive that. Record known flakes without retrying them.
- **Identity check for scorer-neutral work:** rescore the 22 B1 recordings
  with the scorer source first on `PYTHONPATH` and compare byte for byte
  against the previous step's `after-merged/`. Do not use `set -u` in these
  scripts: it breaks sourcing the ROS setup.
- **Speed.** The user has little time. Work in parallel where files do not
  overlap (a planner can write the next plan while sims run). Do not wait
  idle.
- **When the user is away:** decide small in-step questions yourself (as the
  coordinator), record the decision in the step's dated record, and keep
  going; stop only for decisions that are the user's (scope, car settings,
  pushing).
- **Scope:**
  - Explain jargon plainly and say what is sim-only and what is on the car.
  - Never push without asking. Never write credentials; never read or print
    `~/.kaggle` or the Pi password.
  - Qualification and Basic behaviour do not change, and the speed does not
    increase, unless a plan row says so (B9 (a) changes Basic's crosswalk
    rule by the user's Q-1 answer).
- **Records:**
  - Append dated sections to the plan; never delete old text, mark it
    superseded.
  - Commit with explicit paths, with the trailer `Co-Authored-By: Claude
    Opus 5.5 <noreply@anthropic.com>` (Sonnet workers use their own model
    name).

## 7. Machine

WSL2 Ubuntu 24.04, about 8 GB RAM for WSL, 24 threads, and an RTX 4080 that
renders the sims through Mesa d3d12. The sims run at real time: an
Intermediate case takes about 250 s, and a signal case 25 to 70 s. Known
flakes: `ekf_synthetic_test` under load; `test_terminal_continuity` and
`mission_authority_contract_test` in the parallel pass (the gate retries
serially); the recorder start-up flake; the launch teardown flake.

## Suggested skills

The process skills are in `/home/sreer/projects/uamc-v2/.agents/skills/`,
untracked; read each `SKILL.md`.

- **`chief-of-staff`:** coordinating planners and implementers.
- **`tdd`:** every behaviour change (failing test first).
- **`codebase-design`:** planners and refactors.
- **`diagnosing-bugs`:** the recorder start-up flake and the teardown flake.
- **`writing-for-agents`:** task plans and briefs.
- **`code-review`:** before B14.
- **`handoff`:** the next handoff, saved in `docs/development/handoffs/` as
  `AGENTS.md` requires.

Use Context7 for any ROS 2, Nav2 or Gazebo API before writing against it.

## Starting prompt for the next session

Paste this into a new session:

```text
Continue the post-T12 Track B work on UAMC in /home/sreer/projects/uamc-increment-3 (branch increment-3).
First, context ingestion, before anything else:

1. Verify the root and branch: `git rev-parse --show-toplevel`, `git status --short --branch`, `git log --oneline -10`, `git worktree list`. The car commissioning session shares this worktree: never stage, revert, stash or reformat its files.
2. Read the newest handoff in full: docs/development/handoffs/2026-12-14-post-t12-track-b-part-02.md. Follow its "Context ingestion" list in order.
3. Read docs/development/plans/2026-12-13-post-t12-task-architecture.md literally and in its entirety, top to bottom: the notice, the "Working method for Track B", the Current plan, the history and every dated record at the end. Its working method is binding (Opus planner then Sonnet implementer per B step; one build or Gazebo at a time; every run through ./scripts/run-logged.sh into ~/.local/state/uamc/runs/; no polling or watcher loops; workers run commands in the foreground; sims only by you after merging; never push without asking).
4. Check the handoff's "Next actions": confirm from the plan's dated records and `git worktree list` whether B9 is fully merged and recorded.

Then:

* Act as the coordinator (chief-of-staff skill in /home/sreer/projects/uamc-v2/.agents/skills/). Do not nest a coordinator in a worker.
* Finish anything of B9 left open. Then start B10 (GR, run limits and readiness): brief an Opus planner to write its task plan in a new worktree /home/sreer/projects/uamc-b10 (branch b10-run-limits, from increment-3), review it, then brief a Sonnet implementer to follow it literally. Review its branch, merge into increment-3, rescore the 22 B1 recordings against the previous step's after-merged outputs, run the sims the plan names, and record the result as a dated section in the post-T12 plan.
* Do not start B11 until I say so.
* Keep reports short: outcome first, plain words, what is sim-only, and a list of every check run with its result. No progress reports while waiting on a worker.
```
