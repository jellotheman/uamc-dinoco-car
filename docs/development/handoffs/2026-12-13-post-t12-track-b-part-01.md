# Post-T12 Track B, part 1: B1 to B5 done, B3b planned

Written 2026-12-13 at about 14:45 (UTC+0 machine clock) on branch
`increment-3` at `9926b2f`. Every claim below was true then, but the car
commissioning session works in the same worktree and may have moved things
on: check `git log`, `git status` and `git worktree list` before acting on
any of it. Everything here is simulation, replay or unit-test evidence. None
of it is physical evidence.

Earlier notes in this series:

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
   - the dated records at the end: B1, B2, B3 and B3′, B5, B4 and the B3b
     status.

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
4. The task plans written in this session, and the one waiting:
   - [B4 mission moves](../plans/2026-12-13-b4-mission-moves.md);
   - [B5 sim props](../plans/2026-12-13-b5-sim-props.md);
   - B3b session settings: on branch `b3b-session-settings` only, not yet
     on `increment-3`. Its path is
     `/home/sreer/projects/uamc-b3b/docs/development/plans/2026-12-13-b3b-session-settings.md`.
5. When a step touches them:
   - the [cheap-check ladder and offline rescore recipe](../../wiki/2026-12-13-sim-feedback-speed.md)
     (§2 and §5);
   - the [decisions log](../../wiki/2026-12-10-increment-03-decisions.md);
   - the package READMEs of whatever the step edits;
   - the [interface contracts](../../design/interface-control.md).
6. Memory: the user's auto-memory, `MEMORY.md`, has the rules this session
   added:
   - runs visible to the user;
   - one build or Gazebo at a time;
   - B-step task plans, with an Opus planner and a Sonnet implementer.

   The plan's working method says the same things.

## 2. Checkpoint

- **Branch:** `increment-3` in `/home/sreer/projects/uamc-increment-3`, HEAD
  `9926b2f`.
  - `origin/increment-3` is at `744ebf5`, and the local branch is 33 commits
    ahead. Nothing from this session since `744ebf5` has been pushed.
  - **Ask the user before any push.** Approval covers one push only.
- **Shared worktree.** The car commissioning session (Track A) commits in the
  same worktree. Its commits in this range:
  - `cb01f84`, `2021887`, `7cbadaf`, `0c38356`, `30130b6`;
  - earlier, `861eb64`, `05dece1` and `f019f72`.

  Never stage, revert, stash or reformat its files. If its uncommitted files
  block a merge, ask the user to have them committed (this happened once
  today).
- **Worktrees:**
  - `/home/sreer/projects/uamc-b3b`, branch `b3b-session-settings`, holds
    the B3b plan commit `639b444`. Keep it; the implementer continues there.
  - The other worktrees (`uamc`, `uamc-a6-phys`, `uamc-v2`, the
    `inc3-stage-c` codex worktree) belong to earlier work.
  - The B3a, B3′, B4 and B5 worktrees and branches were merged and removed.
- **Builds:**
  - The incremental install for `increment-3` is
    `~/.cache/uamc-ros-ws/a36c53608e60/install`, current at `c7a64bd`.
    Python-only work can reuse it.
  - The last clean build was B1's `/tmp/uamc-jazzy.vz51KUi8/install`, at
    `f019f72`, and is stale.
- **Evidence:** `~/.local/state/uamc/rewrite-delivery/increment-03-evidence/`,
  with folders `B1-baseline/`, `B2/`, `B2-red12/` (empty; the run was
  stopped) and `B4/`.
- **Logs:** every run since the user's rule is in `~/.local/state/uamc/runs/`,
  named `HHMM-<step>-<what>.log`.
- **Nothing running:** no Gazebo, ROS daemons, workers or polling loops.

## 3. What this session did

The plan's dated records hold the full results. Commits, oldest first:

| Step | Commits | Result in one line |
| --- | --- | --- |
| Plan overhaul (before this part) | `b290c8d`, `a129fac`, `7fdb9e8`, `72d53cb` | Current plan with Tracks A and B, and a coverage table (every finding has one owner) |
| B1 baseline (G0) | `4d7e0fa` (docs pass), `744ebf5`, `2930edf` | Marked done by the user without reruns. Failures: qual 2/4, basic 5/6, roundabout 4/5. Passes: signal 7/7, parking 3/3, intermediate nominal. 4 failures under a concurrent compile |
| B2 permission loss (G1) | `7377ad1`, `c85add9` | Entry is committed at the stop point, not the line (Q-2). Four unit cases. `signal` 7/7 (one rerun alone) and Intermediate nominal pass |
| 12 s red light | `331f4ed` | `red_green` light red for 12 s instead of 30 s. Unit tests only; sims not run (user's decision) |
| B3a scorers (G2 part) | `dee213d`, `8265dd1`, `d1e2f3c`, merge `14fa3f9` | Shared geometry in `scorer_core.py`; return tolerance 0.06 m; new `no_lane_departure` check (S-32). 22 B1 rescores byte-identical |
| B3′ launch by table (G3) | `325dad5`, `489dbe6`, `1890ddc`, merge `61a191b` | Characterisation test (23 launch rows) unchanged across the refactor. `course` smoke fixed (the bus lane was counted as a red lamp) |
| B5 sim props (GS-a) | `d99a6ec`, `6038f6f`, `9c842eb`, merge `2ccf90f`, `3cfe43e` | Zones occupied *from* a time (S-13); a doll-sized pedestrian with a collision (S-12). Data-gated; `course` passes |
| Working method | `aff41f6`, `21910ad` | User rules compiled at the top of the plan, with a read-in-full notice |
| B4 mission moves (G4) | `5fe5556`, `80f63fd`, `86e7cdf`, `66ced27`, `e58185f`, `6a1ef57`, `eb024e1`, `0346df4`, `cb87639`, merge `c7a64bd`, `9926b2f` | 5 of 6 items done. Item (c) moved to B9 (a). basic 6/6, intermediate nominal pass, qual 4/4 with one case rerun alone |
| B3b plan | `639b444` (branch `b3b-session-settings`) | Opus planner: seven duplicated numbers, one `route_rules.yaml`, tickets T0 to T4 |

Also done: B1's docs pass (`4d7e0fa`) updated the README status, the docs
index pointers and `verification-validation.md`.

## 4. Next actions, in order

1. **B3b implementer (Sonnet)** in `/home/sreer/projects/uamc-b3b`, following
   `2026-12-13-b3b-session-settings.md` literally:
   - **T0:** rescore the 22 B1 recordings at `c7a64bd` to get the identity
     baseline.
   - **T1:** the YAML, launch records and passes it, plus a launch test.
   - **T2:** mission parameters required, no code default.
   - **T3:** scorers read the recorded values, falling back for old
     recordings.
   - **T4:** the route margin becomes a session rule.

   Brief it with the working method's brief rules (read the whole plan
   first, skills `tdd` and `codebase-design`, logs in the runs folder, no
   polling loops). Give it the exact build command,
   `UAMC_BUILD_JOBS=2 ... --packages-above <pkg> --ctest-jobs 2`.

   After the merge, the coordinator rescores the 22 recordings and runs
   `test-sim.sh intermediate --cases nominal`, as the B3b plan says. No
   `qual` or `basic` run: the planner checked that they get no new
   parameters.
2. **B6 repeat visits (G5).** The user deferred it in this session ("You
   need not do B6"). Start it only when the user says so. When it starts:
   - an Opus planner writes the task plan first, then a Sonnet implementer
     follows it;
   - order: the guard first, then per-visit binding (Q-3), S-17 and S-20;
   - it edits the same mission and scorer files as B3b, so it runs after
     B3b merges.
3. Then **B7** (G6 + GC: steering choice, the maneuver seam, the costmap),
   **B8** (GL, lane source), **B9** (G7, rules), **B10** (GR) and onward, as
   the Current plan orders them.
4. **Docs pass after this handoff.** The user's standing rule: after each
   stage or partial delivery, a Sonnet subagent updates guides, package
   READMEs and indexes, and marks what is unfinished.
5. **Ask before pushing** the 33 local commits.

## 5. Open items and risks

- **Turning-radius red (car side, accepted by the user for now).**
  - `route_reference_config_test` fails: the car's measured
    `min_turn_radius_m` is 0.592 m (`861eb64`), and the course reference is
    drawn at 0.411 m.
  - The Intermediate route is refused from 0.5 m up at node 334 (movement
    1364 to 1362), which allows at most 0.4365 m.
  - Owner: Track A. The steering re-sweep after `05dece1` decides it.
- **Recorder start-up flake (new, no owner yet; needs one before B14).**
  - The recorder sometimes starts without the perception topics (33 of 40
    recorded). Ready then times out with "Recorder missing, stale or
    blocked", or the scorer has no observations.
  - Seen 3 times in B1 and 2 times in B2. It has always passed when run
    alone.
  - Not on the stage C flake list. It needs a `diagnosing-bugs` ticket.
- **Launch teardown flake.** Qual `operator_stop` in B4: the launch did not
  shut down after SIGINT. It passed alone. Same family as the stage B
  shutdown issue.
- **B1 failures never rerun** (user's decision):
  - qual `nominal` (lane observation stale at 11 s) and `adjacent`;
  - basic `stale`;
  - roundabout `exit3`.

  Intermediate `crosswalk` and `red_green` have not run since stage C.
- **Unverified:**
  - the 12 s red in sim (signal and Intermediate `red_green`);
  - the LiDAR seeing the B5 pedestrian in Gazebo;
  - the lane-departure bypass exclusion (synthetic tests only);
  - the lane width rule (0.35 m about the planned path, about 3 cm off the
    scene's lane centre; provisional).
- **B2 trade-off (accepted in Q-2).** A light that changes while the car is
  on the crosswalk is crossed on amber or red. A stop line's junction seen
  occupied after the stop point no longer stops the car.
- **B4 item (c)** is now part of B9 (a): Basic's zone reader.
- **Car-side items** stay with Track A (A1 to A4). The car session's
  `run_control` CLI (`f019f72`) may already cover part of A2 (b) (S-26);
  check it against S-26 before A2.
- **Questions for the officials (16 December):** listed in the Current plan.

## 6. Working preferences (from the user; keep them)

The plan's working method holds the full set. The ones a new session most
often gets wrong:

- **Read the whole plan file literally** before acting, and re-read it after
  any compaction. Context ingestion comes first in every session.
- **Every B step:** an Opus planner writes the task plan in
  `docs/development/plans/` (committed alone, indexed), then a Sonnet
  implementer follows it. The main session coordinates and never nests a
  coordinator.
- **The machine:**
  - At most one build or one Gazebo at a time, and never start a sim while
    another session compiles (check `pgrep -a cc1plus`).
  - Parallel workers build only their own package, at half the compile jobs.
  - Python-only workers do not build.
  - Workers never run Gazebo; the coordinator runs sims after merging, on
    domain 50 (never 97).
- **The user wants to see every run:**
  - Everything goes through `./scripts/run-logged.sh` into
    `~/.local/state/uamc/runs/HHMM-<step>-<what>.log`.
  - No watcher, polling or `until pgrep` loops.
  - The user also dislikes `| tail` hiding output in task cards.
- **Checks match the change size.** Unit test, then incremental package
  tests, then the named sim cases. A failing case is rerun alone once; the
  user may waive that. Record known flakes without retrying them.
- **Speed.** The user has little time. Keep reports short, with the outcome
  first. Work in parallel where files do not overlap. Do not wait idle.
- **Scope:**
  - Explain jargon plainly and say what is sim-only and what is on the car.
  - End reports with a list of every check and its result.
  - Never push without asking.
  - Never write credentials.
  - Qualification and Basic behaviour do not change, and the speed does not
    increase.
- **Records:**
  - Append dated sections to the plan; never delete old text, mark it
    superseded.
  - Commit with explicit paths, with the trailer `Co-Authored-By: Claude
    Opus 5.5 <noreply@anthropic.com>` (Sonnet workers use their own model
    name).

## 7. Machine

WSL2 Ubuntu 24.04, about 8 GB RAM for WSL, 24 threads, and an RTX 4080 that
renders the sims through Mesa d3d12. The sims run at real time: an
Intermediate case takes about 250 s, and a signal case 25 to 70 s. Each new
worktree's first build is a full build, because ccache keys on the checkout
path.

## Suggested skills

The process skills are in `/home/sreer/projects/uamc-v2/.agents/skills/`,
untracked; read each `SKILL.md`.

- **`chief-of-staff`:** coordinating planners and implementers.
- **`tdd`:** every behaviour change (failing test first).
- **`codebase-design`:** planners and refactors (B3b, B6, B7).
- **`diagnosing-bugs`:** the recorder start-up flake and the teardown flake.
- **`writing-for-agents`:** task plans and briefs.
- **`code-review`:** before B14.
- **`handoff`:** the next handoff, saved in `docs/development/handoffs/` as
  `AGENTS.md` requires.

Use Context7 for any ROS 2, Nav2 or Gazebo API before writing against it.
