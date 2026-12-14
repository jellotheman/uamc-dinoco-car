# UAMC v2 development handoffs

Handoffs are dated continuation notes named `YYYY-MM-DD-topic.md` (add
`-part-NN` for a series), prepared on request.

These dated snapshots trace the rewrite, the work ahead of Intermediate
Heat, and the review fix rounds. Start with the latest handoff for follow-up
work. Read the older notes in order for decision history. Each note's branch
state, permissions, and next actions refer to its own date.

| Date | Handoff | Checkpoint |
| --- | --- | --- |
| 2026-12-02 | [Rewrite planning](2026-12-02-rewrite-planning.md) | Whole-project visibility review and rewrite scope |
| 2026-12-02 | [Increment 1 delivery](2026-12-02-increment-01-delivery.md) | Qualification rehearsal and the architecture review leading to Increment 2 |
| 2026-12-03 | [Increment 2 delivery, part 1](2026-12-03-increment-02-delivery-part-01.md) | S0–S5 and saved S6 integration before live verification |
| 2026-12-04 | [Increment 2 delivery, part 2](2026-12-04-increment-02-delivery-part-02.md) | Verified S6 and S7, S8 closeout, and the authority source follow-up |
| 2026-12-04 | [Before Increment 3](2026-12-04-pre-increment-03-physical-navigation.md) | Physical adapter, localization, tracking, costmaps and evidence from the Pi runs |
| 2026-12-05 | [Review fix rounds, part 1](2026-12-05-review-fix-rounds-part-01.md) | Rounds 1–2 of the thermo-nuclear review fix plan, the checkpoint process, and the Round 3 continuation prompt |
| 2026-12-06 | [Review fix rounds, part 2](2026-12-06-review-fix-rounds-part-02.md) | Verified Round 3, checkpoint commit instructions, and Round 4 Launch scope |
| 2026-12-06 | [Review fix rounds, part 3](2026-12-06-review-fix-rounds-part-03.md) | Committed Round 3, Round 4 Launch, and Basic bypass live-evidence fix; Round 5 Firmware scope |
| 2026-12-09 | [A6-sim RPP](2026-12-09-a6-sim-rpp.md) | Fresh-session start for A6-sim after A1–A5: reading list, A6-relevant open items, process and starting prompt (superseded: A6-sim is merged) |
| 2026-12-10 | [A6-sim close](2026-12-10-a6-sim-close.md) | A6-sim merged and verified; environment, the A6-phys next step, and the open context-packet and plan-archive questions |
| 2026-12-10 | [A6-phys Phase A](2026-12-10-a6-phys-phase-a.md) | Car-free A6-phys work done on `A6-phys` (not pushed): DRIVE firmware, `vehicle_link`, camera, actuator sweep, physical launch, review fixes and gates; the car steps next |
| 2026-12-10 | [A6-phys Phase B, part 1](2026-12-10-a6-phys-phase-b-part-01.md) | T7 done and the `usb_cam` timestamp fix; T8 blocked on a flat drive battery; T9 board not detectable when hand-drawn |
| 2026-12-11 | [Increment 3, stages S and A](2026-12-11-increment-03-stages-s-a.md) | Stages S and A done in simulation on `increment-3` at `f22c8a0` (not pushed; S3 waits for the Pi): tickets with commits, final gate, open items, ownership seams, and the stage B go-ahead as the next action |
| 2026-12-12 | [Increment 3, stage B remaining](2026-12-12-increment-03-stage-b-remaining.md) | Written at `67fca6c` (not pushed). Done since: the stale attribution fix, the finish gates (the `prohibited` shutdown crash did not recur and is not fixed) and the stage B close (see the decisions log). Since then, the [verified T8 hold-out](../../wiki/2026-12-13-verified-detector-training.md) met its targets; T8 closed-loop detection remains open; T7's pre-T7 archived Basic replay passed on 2026-12-13. Also the context ingestion and the user's working preferences for a new harness |
| 2026-12-12 | [Increment 3, stage C](2026-12-12-increment-03-stage-c.md) | Start of T9–T12 (junction, roundabout, parking, end to end), none built yet: what to build on (course, mission, zones, sim, scorer owners), how to check, known flakes, and what can run in parallel with the stage B leftovers |
| 2026-12-12 | [Increment 3, stage C, part 1](2026-12-12-increment-03-stage-c-part-01.md) | Resume with T10 and T11; T9 to T12 were since done in sim (`3643b30`, `5326a9d`, `c3e93e3`, `a1f8323`, `d75740d`, T12 `23ddfa5`..`9b13204` with review fixes `fd32c1b`..`d761601`; T12 has open items), the stage close is next. Includes the signal placement evidence. |
| 2026-12-13 | [Increment 3, stage C, part 2](2026-12-13-increment-03-stage-c-part-02.md) | Paused mid-T12: crosswalk hold, stop lines (mirrored for keep-left), lamp range, bus lane and route obstruction committed (`9aa8a01`..`b6843de`); Intermediate nominal fails six scorer items with an untested fix in progress. How to initialise the next session; next: finish obstruction, Sonnet review, docs pass, stage close |
| 2026-12-13 | [Increment 3, stage C close](2026-12-13-increment-03-stage-c-close.md) | Stage C closed in sim on a reduced gate chosen by the user (`2e775f0`, `cf9a60d`, `54bf2dc`): one nominal Intermediate run and the scorer comparison passed; code review, clean rebuild, per-mode sims, replays and the live detector run were skipped. Open items and next steps. |
| 2026-12-13 | [Architecture discussion](2026-12-13-architecture-discussion.md) | Continue the post-T12 architecture review and plan with the analysis and the competition run walkthrough; every D entry and ticket to be addressed; constraints and open questions. |

The rewrite-planning note was recovered from the original write in the
**Rewrite planning** chat after its Temp file was unavailable. The Increment 1
and Part 1 notes retain their checkpoint details. Links use the current
documentation layout.

Use the [design overview](../../design/README.md) for design authority, the
[dated Basic Heat rehearsal](../../wiki/2026-12-04-basic-heat-rehearsal.md)
for recorded evidence and open gates, and the
[motion authority follow-up prompt](../../archive/motion-authority-source-refactor-prompt.md)
for the scope of the completed authority follow-up. Local paths point to
evidence from the original host. On another host, start with the checked-in
docs and verify which local artifacts are available.
| 2026-12-13 | [Post-T12 Track B, part 1](2026-12-13-post-t12-track-b-part-01.md) | B1 to B5 done in sim on `increment-3` (B3 split; B3b planned on `b3b-session-settings`, not implemented); working method at the top of the post-T12 plan; next: B3b implementer, then B6 when the user says. Not pushed. |
| 2026-12-14 | [Post-T12 Track B, part 2](2026-12-14-post-t12-track-b-part-02.md) | B3b, B6, B7 (a, b) and B8 (a, b) done in sim on `increment-3` (B8b T1 and T4, S-21 and S-8, reverted); B9 planned, not implemented; B10 not started; working rules and a starting prompt for the next session. Not pushed. |
