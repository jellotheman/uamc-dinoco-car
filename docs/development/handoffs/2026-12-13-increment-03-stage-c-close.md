# Increment 3 stage C close: what T12 delivered, what was skipped, what is open

Written 2026-12-13 on branch `inc3-stage-c`. Everything below is simulation or
unit-test evidence. None of it is physical evidence, and passing it does not
establish readiness on the car. Check the branch and `git status` before acting
on any of it.

Earlier notes in this series: [stage C start](2026-12-12-increment-03-stage-c.md),
[part 1](2026-12-12-increment-03-stage-c-part-01.md) and
[part 2](2026-12-13-increment-03-stage-c-part-02.md) (paused mid-T12; its
"Initialise the next session" list still applies). The user's standing rules are
in the [stage B remaining](2026-12-12-increment-03-stage-b-remaining.md)
handoff, under "Working preferences".

## 1. What T12 delivered since `19249d8`

`19249d8` is the architecture report that preceded this work. Commits in
`9aa8a01^..2e775f0`, oldest first:

| Commit | What it did, in plain words |
| --- | --- |
| `9aa8a01` | The car never holds with its body on a crosswalk. A route line's stop point moves short of any crosswalk, and scorers judge the hold there. |
| `6604499` | Stop lines mean stop. A `kind: stop` line has a conflict zone. The handler makes a full stop, then goes only on a fresh clear view. |
| `10e604e` | Sim signal-lamp range raised from 2.0 m to 2.3 m, so the car sees the light from its new hold short of the crosswalk. |
| `e2c6871` | Stop lines on the route, mirrored for keep-left driving (decision D10), as the crosswalk bars are. New scorer event `route_stop_line`. |
| `a3bbe75` | Bus lane. The real red lane from the organiser's `Track.svg` replaces the example zone. The planner never routes over it, any bypass holds instead of entering it, and every course run fails if the car's footprint touches it. |
| `6ae8d78` | Static obstruction bypass on route tasks (an obstacle post on the bottom road), reusing Basic's bypass reference. |
| `b6843de` | The bypass is held in the odometry frame (wheel-and-IMU position, no map). Junction zones resized so the camera sees them whole from the stop line. |
| `8e184ed` | Docs only: the part 2 handoff. |
| `2e775f0` | Localisation fix, below. |

**The localisation fix (`2e775f0`), and why.** During a bypass the car sits
about 0.36 m to the side of the route. A sign or bay snap (the matcher
re-aligning the car's route position when it sees a sign or a bay) wrote that
sideways offset into the map-frame position as if it were route error. The fix
makes a snap correct the position along the route only, not the lane offset.
Replaying the same recording, the position error was 0.149 m and 0.179 rad
before the fix and 0.013 m and 0.003 rad after it. This is a replay of a
simulated run, not a car measurement.

**Scorer and bypass commits and the nominal result.** The part 2 handoff
recorded an uncommitted scorer and bypass fix (bus-lane geometry, 0.5 s stop
measurement, route-order times, bypass chord and settle). It is not in the log
above.

On 2026-12-13 the final commits were `2e775f0` (localisation: a sign or bay snap corrects the route position only), `cf9a60d` (scorer: bus lane, true standstill duration, stop-line windows, 0.08 m return tolerance, `test_route_events.py` registered) and `54bf2dc` (bypass: settled needs 0.06 m and 0.04 rad held for 0.5 s; mission settle tolerance 0.06 m). One `intermediate --cases nominal` sim passed on the first run (250 s; return offset 0.007 m; sim only). `test-scorer-compat.sh` matched 13 of 13 archived cases. A temporary offline check ran the real detector on the recorded frames: the traffic light was found in 105 of 105 truth frames and every sign in range was found with the right class, but the light's colour and the 2.0-2.3 m range were not confirmed, and a false light near the parking bays appeared at scores 0.60-0.70 (evidence: `increment-03-evidence/T12-obstruction/detector-offline-check.md`). The live detector-to-handler run is still open.

## 2. The reduced close gate the user chose on 2026-12-13

The user chose a reduced gate for the stage close: **one nominal Intermediate
sim, the scorer comparison (`test-scorer-compat.sh`), then a local merge** of
`inc3-stage-c` into `increment-3`. Nothing is pushed.

The following were **not run, by the user's decision**. They are skipped, not
passed. Each carries a risk that stays open until it is run.

| Not run | Risk it leaves |
| --- | --- |
| Code review of `9aa8a01..HEAD` (the plan was a Sonnet review) | The resized junction zones may not cover the paths crossing traffic takes; the odometry-frame handover back to route tracking is unreviewed; the shared `approach_speed` and `has_bus_lane` changes in Basic's path may alter Basic, unchecked by a second reader. |
| Clean rebuild and the full `./scripts/test-ros.sh` from scratch | A stale incremental install could hide a build or test break. The unit tests were run on the incremental install only. |
| Per-mode sims after the localisation fix: `signal`, `roundabout`, `parking`, `basic` | The snap change touches all route tasks. A regression in signal, roundabout, parking or Basic after `2e775f0` would not show until these run. Their last passes predate the fix. |
| Real-detector Intermediate run (`detector:=true observation:=true`) | Every Intermediate result uses sim ground-truth detections. Closed-loop behaviour with the real detector is unshown. |
| Replay runs (`test-replay.sh`, `--course`) | Replay and archive decoding were not re-checked after the scorer and event changes. The scorer comparison covers frozen S6/S7 bags only. |

The wiki page
[getting simulation failures sooner](../../wiki/2026-12-13-sim-feedback-speed.md)
records where Intermediate sim time goes (about 251 s a case, 225 s of it
wall-paced driving) and a ladder of cheaper checks to run before the next sim.

## 3. Open items

- **Lamp range 2.3 m is a sim assumption.** S2 never measured a failure at
  2.0 m. Reading a lamp at about 2.2 m with the real camera is car check C3.
- **No real oncoming lane at the bottom-road bypass.** That road has one
  0.36 m lane with bays on both sides, and the two-lane arms are too short for
  the 2.55 m bypass. Accepted as a sim assumption.
- **Return tolerance.** The scorer uses 0.08 m and the mission 0.06 m for the
  car's return to the route after a bypass. This is an unconfirmed sim choice
  with no design basis.
- **Bus-lane and fog rules** are still due from the organiser.
- **Real-detector Intermediate run.** The T8 hold-out met its targets (see
  [verified detector training](../../wiki/2026-12-13-verified-detector-training.md)),
  but closed-loop detection is not yet shown.
- **Replay script 75 s limit** is shorter than an Intermediate run.
- **Own-lane crosswalk zones** are not modelled.
- **No parking correction move** (a small re-adjust inside the bay) was
  exercised.
- **Forward bay entry** is not exercised.
- **Rear re-check of the bay** (looking behind before and during the reverse)
  is not exercised.
- **`test_route_events.py` was not registered in the gate until this stage.**
  It was missing from `ros2_ws/src/uamc_bringup/CMakeLists.txt`, so
  `test-ros.sh` had never run the scorer's stop-line, obstruction and bus-lane
  unit tests. Confirm the registered run passes at the merge commit.
- **Known flakes (record, don't retry):** `ekf_synthetic_test` under load;
  `test_terminal_continuity` and `mission_authority_contract_test` in the
  parallel pass; Basic `stale` or `prohibited` receipt timing; the authority
  join blip (`9b13204`).

## 4. Next steps

The [post-T12 task architecture plan](../plans/2026-12-13-post-t12-task-architecture.md)
holds tickets AR0 to AR9. Summary:

- **AR0** pins the closeout and reconciles the review against this checkout.
  Start here.
- **Tickets that simplify:** **AR1** (resolve the routed task setup once),
  **AR3** (one maneuver reference for bypass and parking) and **AR4** (share
  routed Basic rule logic where it matches).
- **Tickets that add features:** **AR2** (bind and score every route visit),
  **AR5** (a speed constraint across route steps), **AR6** (authority verifies
  the bay finish itself), **AR7** (lane evidence and reference handoff in sim),
  **AR8** (lane evidence on the car, with C4) and **AR9** (integrated review and
  verification).
- Suggested order: AR0, then AR1 and AR2; AR0, AR3, AR4; AR2 and AR3, then AR5;
  AR1, then AR6; AR7 then AR8; AR9 last.

Two new wiki pages came from this stage:

- [Getting simulation failures sooner](../../wiki/2026-12-13-sim-feedback-speed.md):
  where the Intermediate sim minutes go, which cheaper layer would have caught
  each failure, and the gate hole above.
- [BFMC reference comparison](../../wiki/2026-12-13-bfmc-reference-comparison.md):
  a read-only comparison with one public BFMC team's stack (one controller
  process, an `if`-driven state machine, no rule-level tests seen). One
  reference, not a ranking.

Before AR work, run the skipped checks in section 2 or record the user's
decision to carry them forward.
