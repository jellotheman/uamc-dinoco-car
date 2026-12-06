# Handoff: thermo-nuclear review fix rounds — continuation

**Written 2026-12-05.** For the next session agent. The task is mid-flight:
clearing all nine findings of the 2026-12-05 whole-codebase review, eight
Chief-of-Staff delegation rounds, one at a time. **Rounds 1 and 2 are done and
verified; the pending user instruction below starts Round 3.**

## What the user just asked (the exact pending prompt)

The user approved continuing to Round 3 with the same process as before. The
pending prompt (quoted verbatim, includes a new research side-task):

> Yeah go ahead, and commit this also before that. Of course, same process as
> before, remember to use the necessary skills. Also, please note that I
> believe the simonli357/AD github repository has a persistence module to
> remember certain things (including obstacle locations, dynamic obstacles i.e.
> other cars, etc.) which it may use for it's own bypass mechanisms, while we
> already have our own approach to fix this case, perhaps you may review this
> in a separate subagent while you're doing the next Round just to see whether
> there is an obvious solution to this problem which doesn't lead to random
> edge cases or far too complex fixes.

So the next session should, in order:

1. **Commit the Round 2 changes** (the unstaged diff listed below) as a
   checkpoint, same style as the previous two commits.
2. **Launch the Round 3 worker** (Run control A, finding 3) — see
   ["The process, exactly"](#the-process-exactly-same-as-before).
3. **In parallel**, launch one separate research subagent to review the
   simonli357/AD repository's persistence module (obstacle/dynamic-obstacle
   memory for its bypass) and report whether AD's approach suggests a simpler
   fix for our bypass-alignment problem than the one shipped in Round 2 —
   looking for obvious, low-edge-case solutions only. Relay findings to the
   user; no code changes from this research without a decision.

## Core references (read these first, in this order)

1. [AGENTS.md](../../../../AGENTS.md) — workspace rules (verify root, branch
   `v2`, preserve unrelated changes, no commits/pushes without authorization —
   note the user HAS authorized these checkpoint commits).
2. [Fix plan](../plans/2026-12-05-thermo-nuclear-review-fixes.md) — **the
   plan**: 8 rounds, one at a time, group bookkeeping rules (tick row, dated
   wiki page, index link, pause between rounds). This is the operating
   contract for the whole task.
3. [Review report](../reviews/2026-12-05-v2-thermo-nuclear-review.md) — the
   review itself. Its "Fix groups and starting points" section (the
   second-to-last heading) is the source of the groups/efforts/start-pointers.
   Rows 1 and 2 are ticked ☑; 3–9 are ☐. Findings 1–9 each have a
   "Possible fix" list that **is the spec** for its round's worker brief.
4. [Chief of Staff](../../../../.agents/skills/chief-of-staff/SKILL.md) — the
   delegation pattern the user asked the rounds to follow.
5. Wiki records for the two finished rounds:
   [round 1](../../wiki/2026-12-05-review-fix-round-1-geometry.md),
   [round 2](../../wiki/2026-12-05-review-fix-round-2-bypass.md)
   (plus [index](../../wiki/index.md) links).

## Where the work stands (verify at session start)

- Worktree `/home/sreer/projects/uamc-v2`, branch `v2`. At handoff time
  `git log --oneline -3` shows `07662dd` (round 1 fix) atop `7453150`
  (review + plan docs) atop `af72359` (reviewed code).
- **Unstaged (ready to commit as the Round 2 checkpoint):**
  - `ros2_ws/src/uamc_mission/src/basic_course.{hpp,cpp}` — `BypassCandidate`
    struct owning checked path / checked alignment / lane stamp / scan stamp /
    origin; realign tolerance 0.008 m / 0.04 rad; mid-bypass drift bound
    0.03 m / 0.10 rad vs `expected_alignment(progress)` → evidence-lost fault.
  - `ros2_ws/src/uamc_mission/include/uamc_mission/basic_bypass.hpp` and
    `ros2_ws/src/uamc_mission/src/basic_bypass.cpp` — new
    `expected_alignment(progress_m)` method.
  - `ros2_ws/src/uamc_mission/test/test_basic_bypass.cpp` (+2 tests),
    `ros2_ws/src/uamc_mission/test/test_basic_policy.cpp` (+2 tests).
  - `ros2_ws/src/uamc_interfaces/msg/BasicStateV2.msg` — **comment only**
    (Option B provenance doc; hash-neutral, verified).
  - `docs/development/reviews/2026-12-05-v2-thermo-nuclear-review.md`
    row 2 ☑, `docs/wiki/index.md` link, and the new
    [round 2 wiki](../../wiki/2026-12-05-review-fix-round-2-bypass.md).
- Before committing: **re-run `git status --short` and `git diff --stat`
  yourself** and eyeball the staged diff (per AGENTS.md). Verification
  already passed twice (worker + supervisor independently): full colcon build
  9 packages zero errors, `colcon test` 220 tests 0 failures, both scorers
  13/13 recordings byte-identical to baseline. Trust but spot-check.

## Round 2 decisions worth carrying forward

- **Option B ruling (final, do not reopen):** no wire change for the bypass
  provenance. `camera_source.stamp` in WaitBypass/Bypass carries the
  checked-path lane observation image stamp; `scan_source` unchanged.
  The `BasicStateV2.msg` field extension was rejected because the strict
  recorded-hash gate plus name-resolved deserialization in
  `ros2_ws/src/uamc_bringup/uamc_bringup/archive.py` would permanently
  unscore the six archived S7 Basic recordings.
- Scorer regression set lives at
  `/home/sreer/.local/state/uamc/rewrite-delivery/increment-02-evidence/{s6,s7}/...`
  (verified paths: `s7/live-basic/nominal`,
  `s7/live-basic-variants/{blocked, prohibited, stale, uncertain, withheld}`,
  `s6/live-basic-nominal-r5/nominal`, `s6/live-basic-variants/...`,
  `s7/live-qualification/nominal`). Each case dir = timestamped bag subdir +
  `check.json` probe.
- **Scorer commands** (recorded in `s7/nominals/commands.sh`): from `ros2_ws`,
  `python3 src/uamc_bringup/scripts/score_basic <record> --probe <case>/check.json`
  and `python3 src/uamc_bringup/scripts/score_practice <record> --expect completed`.
  Source `install/setup.bash` first (archive import needs it).
- Post-change baseline for future rounds: 220 tests, 13/13 recordings PASS,
  `result_s` unchanged (the round 2 wiki page records the verdict;
  `/tmp/base_s*.json` summaries may not survive the session boundary).

## The process, exactly ("same as before")

The user's "same process as before" means, per round:

1. **Commit** the previous round's work as a checkpoint (message style:
   `fix(<area>): <finding summary>`, body citing the review finding + round +
   ticked row + wiki entry; group related edits; never push without asking).
2. **Brief one fresh `worker` subagent** (via `subagent`, async, `cwd:` the
   worktree) with: the finding's "Possible fix" list as the spec, the code map
   (files + line pointers — re-read the relevant sources first, the review's
   pointers drift), the constraints (C++17/rclcpp, no new deps, no commits,
   no vehicle motion, no `/` or `/mnt/*` filesystem scans, time-box bash
   commands, preserve unrelated worktree state), the verification
   requirements, and the report format.
3. **`options: { timeoutMs: 5400000 }`** on the worker launch — the default
   30-minute budget killed the first Round 2 attempt mid-flight. A Large
   round with a 13-recording scorer regression needs ~60–90 minutes.
4. **When the worker reports:** independently verify — read the full diff
   yourself, re-run `colcon build` + `colcon test` yourself (the full suite
   is ~15 s), re-run both scorers over the archive set yourself, compare
   verdicts. Trust but verify.
5. **If the worker asks a supervisor question:** answer it via
   `subagent_supervisor({ action: "reply", replyTo: ... })` — reply promptly,
   it is blocked on you. If a worker hangs on a bad command, kill the exact
   process (`ps aux`), then `subagent({ action: "steer", ... })` with the fix
   and the rules.
6. **Bookkeeping:** tick the review-table row(s) ☑ for the finding(s) the
   round cleared, write a dated wiki page under `docs/wiki/` recording the
   decision (including supervisor rulings and rejected options), link it from
   `docs/wiki/index.md` under "Code reviews". Wiki pages are dated history —
   cite commits, never a bare "currently".
7. **Pause and check in with the user** before briefing the next round
   (unless, like the pending prompt above, they have already pre-approved it).

## Round 3 brief material (Run control A, finding 3 — next up)

The review's spec for round 3 (read the full finding + Possible-fix list in
the [review report](../reviews/2026-12-05-v2-thermo-nuclear-review.md),
section "### 3"): the ROS action status can disagree with the run result —
the mission sets a `FAULTED` result but checks the ROS cancellation state
first, so a cancelled-before-fault ordering publishes a `CANCELED` action
status alongside a `FAULTED` payload and topic. Fix order: **status selection
from the confirmed result first (Small)**, then **the three request slots →
one pending operation (Medium)** holding identity, request handle and
deadline, keeping the separate Start-registration timeout. Tests:
fault-before-cancel, cancel-before-fault, late replies, direct Stop ending a
run without an action cancellation (ROS goal state), a later run in the same
session; the result is published exactly once. Start pointers:
`ros2_ws/src/uamc_mission/src/practice_mission.cpp` (~L444 result publication,
~L173 request handling, ~L133 cancel admission),
`ros2_ws/src/uamc_mission/src/terminal_driver.cpp` (~L35 terminal
confirmation), `ros2_ws/src/uamc_authority/src/motion_authority.cpp` (~L265
old-run check — read-only context; the authority package is NOT in this
round's scope). Baseline: 220 tests / 13-recording scorer set as above.
Round 3 must not touch finding 7's territory (authority phase ownership) —
that is round 6.

## The parallel AD-research side-task (new in the pending prompt)

Launch **one separate research subagent** alongside Round 3 (not instead of
it): review `https://github.com/simonli357/AD` (ROS 1; known to the project
through the [design overview](../../design/README.md) "References for design
decisions" — prior evidence treats it as a bypass/planning reference) for its
**persistence module** — obstacle/dynamic-obstacle memory used by its bypass.
Question: does AD's memory-based bypass suggest an obviously simpler fix for
our bypass-alignment problem (finding 2, already fixed in round 2) with fewer
edge cases than our checked-alignment bundle? **Read-only research** —
findings go to the user as a decision item; no code changes without approval.
The design doc notes AD is ROS 1 + different hardware, so treat it as a
reference only. Use the research-skill conventions for capture if the user
wants a doc.

## Verified facts about the environment

- ROS 2 Jazzy at `/opt/ros/jazzy/setup.bash`; build from
  `/home/sreer/projects/uamc-v2/ros2_ws` with `colcon build --symlink-install`
  (9 packages, ~3 s incremental / ~15 s full) and `colcon test` (~15 s;
  baseline 220 tests). Source `install/setup.bash` after build for the Python
  scripts (archive import).
- `--packages-above <pkg>` covers dependents when a full build is unnecessary.
- Scoring 13 recordings takes a few minutes total; loop the case dirs.
- WSL: **never scan `/` or `/mnt/*`** (uninterruptible I/O on the Windows
  mount); `find` under `/home/sreer` only. This cost ~5 minutes of one worker
  (the supervisor had to `kill -9` it and steer the worker).
- Worker subagents: default model tier, `agent: "worker"`, `cwd:` the worktree
  root `/home/sreer/projects/uamc-v2`. Subagent artifacts land at
  `/home/sreer/.pi/agent/sessions/--home-sreer-projects-uamc-v2-ros2-ws--/subagent-artifacts/<runid>_worker_output.md`
  (notice paths sometimes contain typos — resolve with `find` if missing; the
  retention copy at `/tmp/pi-subagents-uid-1000/async-subagent-runs/<runid>/`
  holds `subagent-log-<runid>.md` with the final summary).
- When a worker finishes, the parent gets a `subagent-notify` message — read
  the saved summary, verify, do the bookkeeping, then check in with the user
  before the next round (they usually pre-approve).

## Suggested skills

- **`chief-of-staff`** — the delegation + wiki-memory pattern this whole task
  runs on (`.agents/skills/chief-of-staff/SKILL.md`).
- **`pi-subagents`** — worker launches, steering, supervisor replies, budgets
  (`/home/sreer/.pi/agent/npm/node_modules/pi-subagents/skills/pi-subagents/SKILL.md`).
- **`research`** — the AD persistence-module review side-task
  (`.agents/skills/research/SKILL.md`).
- **`code-review`** — if the user asks for a review pass on any round's diff.
- **`handoff`** — this note's format; call again when the next context fills up.