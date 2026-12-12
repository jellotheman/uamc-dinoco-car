# Increment 3 stage C, part 1

Written 2026-12-12 at 22:19 IST. Verify the branch tips, worktree, active
processes and plan status before using this checkpoint.

## Resume with T10, then T11

The user asked to prioritize the remaining tickets and leave the T9
verification open for a later session. Start with T10 (roundabout), then T11
(parking). Both can proceed from the stage A and B foundations. T12 waits
for T9–T11 and the trained detector. Stage B's hold-out results are still
pending at the shared base. See the [stage C ticket rows](../plans/2026-12-10-increment-03-intermediate-heat.md#stage-c-intermediate-capabilities-sim-provable)
and [D4, D7 and D9](../../wiki/2026-12-10-increment-03-decisions.md).

- Start with the [stage C starting handoff](2026-12-12-increment-03-stage-c.md),
  then read the [stage B context and working preferences](2026-12-12-increment-03-stage-b-remaining.md#context-ingestion).
  Read `AGENTS.md`, the root and docs READMEs, applicable package READMEs and
  [Running checks](../../guides/testing.md#running-checks-people-and-agents).
- Keep the ticket checklist in the main chat. Use one fresh Terra Medium
  worker per ticket, with a concise handoff to the next. Give the worker the
  ticket's acceptance checks and existing modules. Use the stage code review
  for both repository standards and ticket requirements.
- Work test-first, reuse the current modules, preserve Qualification and
  Basic behavior and speed, and limit work to simulation and replay. Wrap
  long checks in `run-logged.sh`, reuse the install, and keep Gazebo separate
  from other builds. Report failed checks and their causes for user judgment
  before manually retrying. End reports with each check and its result.
  Commit finished work locally and ask before any push.
- T10 should use the course snapshot, mission's existing task runner,
  `ZoneObservation` and simulator truth observer for ring occupancy. The
  cases cover an empty ring, waiting for a circulating car, and taking each
  of the first three assigned exits. T11 should extend the existing world
  props, occupancy, tracking, authority and finish checks. Cover parking
  between occupied neighbors and refusing an occupied or uncertain bay.

## Worktree checkpoint

- WSL Ubuntu-24.04, ROS domain 50. Stage C worktree
  `/home/sreer/.codex/worktrees/inc3-stage-c/uamc-increment-3`, branch
  `inc3-stage-c`. It was created from `increment-3` at `5121d58` and
  fast-forwarded to the subsequent Stage B documentation commit `2b84e66`.
  Both branch tips were at `2b84e66` at this checkpoint. Both worktrees
  listed the same 14 ROS packages.
- T9 changes are **uncommitted and unstaged** in the stage C worktree.
  Preserve them, including new files. For independent T10/T11 work, branch
  from the current shared `increment-3` checkpoint in a separate worktree,
  then reconcile shared interfaces during integration. Inspect the T9 diff
  for `CourseReference`, route-end proof and launch route binding before
  implementing any of them for T10. The T9 worktree contains the simulator
  changes and their verification evidence. The original
  `/home/sreer/projects/uamc-increment-3` checkout
  may have a separate Stage B worker.
- The per-worktree install is
  `/home/sreer/.cache/uamc-ros-ws/80996c0f3f14/install`. Its manifest still
  has the previous 0.70 m signal placement. The shared compiler cache is
  used across worktrees. No Gazebo/build process was running at handoff.
  The verification worker confirmed the domain 50 daemon was stopped.

## T9 implementation and remaining proof

The pending diff adds the sim-only `signal_junction` task through the
ordinary mission, tracker, motion authority and recorder. The existing
course matcher and course reference drive from `start_route` through node 56
to node 330. The controlled movement is `tl_junction_to_56`. The selected
exit zone is `z_junction_north_exit`. The observer refreshes visible
landmarks after Arm so authority can wait for a valid route position before
Start. The signal handler requires a fresh green and fully observed clear
exit before entry. The route finish independently checks end position and
measured standstill. Shared map-only stop targets apply the margin toward the
approach. The Basic camera-only path uses the existing branch.

The first live green run used a 0.35 m forward head position. It reached
Arm, localization and Start, then held until timeout when the green head
went out of view. The recorded exit remained clear. Changing the offset to
0.70 m passed the visibility check but placed the pole on paint. **The
source at handoff uses 1.27 m** and extends the visibility test to the
conservative early hold pose. Offline analysis found about 0.21 m of signal
range margin there and about 0.004 m over the existing paint-edge criterion.
The source and install differ and the 1.27 m fix has yet to run in either
the ROS suite or Gazebo. The approval prompt for these runs was superseded
by the user's handoff request.

To close T9 in a later session, use a new evidence directory for each run:

```bash
export ROS_DOMAIN_ID=50
./scripts/run-logged.sh /path/to/new/ros.log ./scripts/test-ros.sh --incremental
./scripts/run-logged.sh /path/to/new/signal-green.log ./scripts/test-sim.sh signal \
  --cases green --install-base /home/sreer/.cache/uamc-ros-ws/80996c0f3f14/install \
  --domain 50 --evidence-dir /path/to/new/green-evidence
```

If green passes, run the same sim command with
`--cases red,yellow,unknown,stale,blocked,red_green` and a new evidence
directory. Run `test-sim.sh all` on that install to establish Qualification
and Basic regression coverage. The sim cases use `signal_smoke.py` to launch
and drive the normal stack. `score_signal` scores the recording once the
probe completes. The five hold-only runs must stay before the stop line
until Stop. The two release runs must cross with fresh green and clear exit.
Then review the diff, document the command in the testing guide and affected
package READMEs, log results on the decisions page, and mark T9 done only
once its checks pass. Stop the ROS daemon for domain 50 when finished.

## Evidence

Saved logs and the failed-green recording under
`/home/sreer/.local/state/uamc/rewrite-delivery/increment-03-evidence/T9/`.
The local `increment-03-stage-c-state.md` and `increment-03-t9-verification.md`
in the same delivery state directory carry the earlier worker-level details.

| Check | Result |
| --- | --- |
| `test-ros.sh --incremental`, first full run | Built 14 packages. 2,013 tests, six failure entries from three outdated expectations, five skipped. One contract test lost motion feedback on the parallel pass and passed the script's serial check. |
| `test-ros.sh --incremental`, updated test expectations | 2,074 tests, zero failures, five skipped. Mission course-bound request and authority finish dwell passed. This predates the later simulator placement changes. |
| Post-Arm landmark visibility test | Expected fail-first result, then passed. The failed-green live recording also shows the course matcher localizing after Arm. |
| `test-sim.sh signal --cases green`, 0.35 m placement | Timed out while safely holding after losing sight of green. The scorer was not reached. Known Gazebo and costmap shutdown crashes appeared after timeout. Recording in `live-green/`. |
| Hold and entry visibility at 0.70 m | Expected fail-first at 0.35 m, then passed at 0.70 m. |
| Full `test-ros.sh --incremental` at 0.70 m | 2,056 tests, two entries for the same paint-placement failure, five skipped. The failure reproduced in the script's automatic serial check. |
| `test-scorer-compat.sh` | 13 of 13 archived cases matched the Stage B close baseline. Baseline at `increment-03-evidence/stage-b-close/scorer-baseline/baseline.json`, archive at `increment-02-evidence/`. |
| Final 1.27 m ROS suite, seven signal cases and `test-sim.sh all` | Pending. |

## Suggested skills

- `tdd` and `codebase-design` for the existing handler, course and authority
  interfaces. Use Context7 when a worker needs current framework or API docs.
- `diagnosing-bugs` for a failed gate. Inspect the saved recording and first
  failure before deciding what a retry would prove.
- `chief-of-staff` for one worker at a time and `code-review` for the Stage C
  standards and spec review, using Sol at High reasoning for that review.
