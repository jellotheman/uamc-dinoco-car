# Increment 3, stage B: what remains

> **Status after 2026-12-12 14:40:** tasks 1 to 3 and 5 are done (see the Stage B close entry in the
> [decisions log](../../wiki/2026-12-10-increment-03-decisions.md)); task 4, the T8 training, is running on Kaggle and
> its evaluation is pending.

Written 2026-12-12 13:15 UTC. Everything below was true then. Check the
current state (branches, worktrees, running processes, the state file) before
acting on any of it.

This handoff moves the work to a new harness, not just a new session. Read the
"Working preferences" section: it carries the user's standing rules, which
the previous harness kept in its own memory.

Companion handoff for the next stage:
[Increment 3, stage C](2026-12-12-increment-03-stage-c.md). The two can run in
parallel; see that page's "Parallel with this handoff" section.

## Context ingestion

Read these, in order, before any task-specific work:

1. [`AGENTS.md`](../../../AGENTS.md), the [root README](../../../README.md), the
   [docs index](../../README.md) and the
   [testing guide](../../guides/testing.md). The testing guide's
   "Running checks (people and agents)" and "Physical-car tests" sections are new
   today and say how every check must be called.
2. The [Increment 3 plan](../plans/2026-12-10-increment-03-intermediate-heat.md):
   its "Context ingestion" section (the reading list for the whole increment),
   stage B (T7, T8) and the checklist. Also its
   [decisions page](../../wiki/2026-12-10-increment-03-decisions.md); the log
   at the end records every stage B finding.
3. The previous handoff, [stages S and A](2026-12-11-increment-03-stages-s-a.md),
   and the [stage B review](../reviews/2026-12-11-increment-03-stage-b-review.md)
   with its "Fixes applied" section.
4. Local, untracked working files (on this machine, outside the repo):
   - `/home/sreer/.local/state/uamc/rewrite-delivery/increment-03-stage-b-state.md`:
     the ticket-by-ticket log of stage B ("T8b done" through "T8f-d part 3
     done", "Merge done", "Stale fix done" and the coordinator sections). It is
     the most detailed record. Read its last 8 sections at least.
   - `.../increment-03-seams.md`: the one-owner-per-idea table, including
     "Stage B additions". Update it when ownership moves.
   - `.../increment-03-common-brief.md`: the brief every worker reads (tools,
     how to run checks, reruns, scope).
   - `.../stage-b-research/`: `redundancy-audit.md` (the T8f findings),
     `sim-backgrounds-and-training-automation.md`, `techfest-stoplines.md`.
   - `.../increment-03-evidence/<ticket>/`: logs and images for every gate.

## Checkpoint

- **Branch:** `increment-3` in `/home/sreer/projects/uamc-increment-3`, at
  `67fca6c`. Local only, **not pushed**: ask the user before any push.
- **Since stage A** (`0c2bc61..67fca6c`, 59 commits):
  - T7;
  - T8a–T8c;
  - the stage B review and its R3 fixes;
  - T8d (nine organiser signs, HDRI skies, asphalt and slate ground);
  - T8e (Kaggle training pipeline);
  - T8f a–d (redundancy fixes; Qualification and Basic now come from the
    overlay course model);
  - T8g (the Intermediate floor painted from the organiser's `Track.svg`);
  - the test-speed work;
  - the stale-receipt scorer fix.

  The first-parent log lists them; the state file explains each.
- **Leftover worktrees and branches to delete** (all merged or abandoned):
  - worktrees `/home/sreer/projects/worktrees/inc3-t8fd2` and
    `/home/sreer/projects/worktrees/inc3-testspeed`, with their branches;
  - branch `inc3-t8fd`, an abandoned work-in-progress commit `69e499b`
    superseded by `a4a268e`;
  - their build caches under `~/.cache/uamc-ros-ws/`. The cache folder name is
    the SHA-1 of the worktree's `ros2_ws` path; see
    `scripts/lib/incremental.sh`.

## Last gate on `67fca6c`

Evidence is in `.../increment-03-evidence/final-1237/`. The run was cancelled
partway at the user's request:

| Check | Result |
| --- | --- |
| Clean `test-ros.sh` (car tests skipped) | 2038 tests, 0 failures |
| `test-sim.sh all` | 8/10: `basic prohibited` and `basic stale` failed (below) |
| `test-sim.sh basic --marks white` | 6/6 |
| `test-sim.sh course` | pass |
| `test-sim.sh localize --odom-error car_like` | pass |
| `test-sim.sh observe` | cancelled partway |
| `test-replay.sh` default, `--course`, `--marks white` | not run |
| `test-scorer-compat.sh` | not run on `67fca6c`; 13/13 on `0acb451` |

## Remaining tasks, in order

1. **Basic "stale" fault attribution (scorer gap, small).**
   - **What happened:** the case pauses `stopping_assessment`, and mission
     faulted safely. But the fault reason was "Required crossing occupancy
     observation lost" (from `uamc_mission/src/basic_handlers.cpp`).
   - **Why the scorer failed it:** `score_basic` (around line 548, `if case ==
     'stale'`) only attributes the reasons "request-bound scan assessment" and
     "course scan evidence". Which freshness check fires first is a race.
   - **Fix:** accept this third reason, with the expiry computed from the last
     valid crosswalk-zone message stamped before `perception_suspended_s`, plus
     `sensor_timeout_s`. Add a unit test in `test_score_basic.py`.
   - **Out of scope:** this is not the receipt-time issue fixed in `1a8d2c1`,
     and the 0.2 s receipt limit must not be widened.
2. **Basic "prohibited" shutdown crash.**
   - **What happened:** the case behaved correctly (held, then "Operator
     Stop"). Then `local_costmap` and Gazebo exited with -11 during shutdown,
     and `basic_smoke` counted the deaths.
   - **History:** the same Nav2 costmap crash appeared once during the merge.
   - **Decide with the user:** either record it as a known sim teardown
     issue, or have the smoke check ignore process deaths after the terminal
     result.
3. **Finish the gate, one check at a time, quiet machine.**
   - Run `observe`, then the three replays, then scorer-compat, all on one
     `--incremental` install.
   - scorer-compat needs:

     ```bash
     ./scripts/test-scorer-compat.sh \
       --archive-root /home/sreer/.local/state/uamc/rewrite-delivery/increment-02-evidence \
       --baseline /home/sreer/.local/state/uamc/rewrite-delivery/increment-03-evidence/T3b/scorer-baseline/baseline.json
     ```

   - After task 1, run `test-sim.sh basic` once to confirm "stale".
   - `test-sim.sh` can't run a single case yet; a `--cases` option would be
     a small addition if wanted.
4. **T8 training (the "T8e" leftover).** The pipeline exists:
   `scripts/dataset.sh`, `scripts/train.sh`, `uamc_sim/detector_recipe.py`,
   `kaggle_train.py`. A 2-epoch smoke run worked on a Kaggle T4.
   1. **Regenerate the dataset on the new paint** (T8g floor, nine signs,
      skies, grounds) with `./scripts/dataset.sh generate`, then `check`.
      Extend the ground beyond the drawing first, so the floor's edge doesn't
      show at the horizon (seen in T8g's frame sheet).
   2. **Run the training:** `./scripts/train.sh <dataset>`, under 3 GPU hours.
      The Kaggle token is at `~/.kaggle/access_token`. Only check that it
      exists: never read, print or copy it.
   3. **Evaluate:** `./scripts/dataset.sh evaluate`. Record the accuracy table
      by class and distance on a wiki page and the decisions log.
   4. **Compare with T8's provisional hold-out targets:** every sign class
      found in at least 90 % of frames at 0.5–1.5 m, and light state correct in
      at least 95 %.
5. **Stage B close.**
   - A code review (code-review skill) of the work after the first stage B
     review, `714a18b..HEAD`, then fixes.
   - One clean gate.
   - The stage B handoff and its index row.
   - The docs pass: tick the plan's Done column for T7 if its done-checks are
     met. Tick T8 only if the hold-out targets are met. Save the redundancy
     audit as a wiki page.
6. **Open items to carry:**
   - S6 needs a second signal head;
   - the pedestrian and obstacle car arrive at T11;
   - closed-loop detection while driving is not done;
   - the user's 3D sign models were not found on this machine (ask the user
     where they are);
   - `test-sim.sh` has no single-case option.

## Working preferences (from the user; keep them)

- **Pushing and secrets.** Commit locally; **never push without asking**.
  Never write passwords, credentials or SSH details into files.
- **ROS domains.** ROS domain 97 is replay-only.
- **Scope.** Sim and replay only: nothing counts as physical evidence.
  Qualification and Basic behaviour must not change. No speed increase.
- **Delegation.** The session is the coordinator. One fresh worker per
  ticket, chained by handoff notes, never a coordinator inside a worker. Read
  the context again after any context reset.
- **Tools.** Tell workers which skills and documentation tools fit their
  task.
- **Keep it simple.** Pick the simplest robust change that meets the
  requirement. Don't add proof bars, rewrites or extra goals. When a task
  grows, stop and ask the user.
- **Reruns are a judgement call.** Rerun when it answers a question (is a new
  failure flaky, did a fix work); record known failures instead of retrying.
  Prefer rerunning one case. For now, report a failure to the user with
  reasoning and let them judge.
- **Running checks.**
  - No shared lock (the user disabled `heavy.lock`): parallel workers get
    separate worktrees and ROS domains. Avoid running a sim while another
    worker builds, since sims time themselves by the wall clock.
  - Use `run-logged.sh` so background tasks show progress, and don't filter
    its output.
  - Use no polling or wait loops; leave no background processes; stop the
    ros2 daemon for your domain.
- **Physical-car tests** are skipped by default; run `--with-car` only when
  that code changes or before a physical trial.
- **Communication.** Explain jargon plainly, say what is sim-only and what is
  on the car, and end reports with a plain-language list of every check run
  and its result.
- **Machine.** WSL with 8 GB RAM, 24 threads, an RTX 4080 (sims render on it).
  Builds go through a shared ccache at 4 jobs.

## Suggested skills

Skills are in `/home/sreer/projects/uamc-v2/.agents/skills/` (untracked).
Read each `SKILL.md`.
- **`chief-of-staff`:** for coordinating workers.
- **`diagnosing-bugs`:** for the stale attribution and the shutdown crash.
- **`tdd`:** for the scorer fix.
- **`code-review`:** for the stage B close review.
- **`research`:** only if the training needs new primary facts.
- **`handoff`:** for the closing handoff. Save it in
  `docs/development/handoffs/`, as `AGENTS.md` requires.
