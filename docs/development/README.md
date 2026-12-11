# Development

Implementation plans, reviews and handoffs for the UAMC rewrite. Each
sub-folder README carries its own file index.

- [Pre-Increment 3 physical navigation plan](plans/2026-12-06-pre-increment-03-physical-navigation.md)
  is the common checklist, branch-nesting map, and bookkeeping reference for
  tasks `U1–U4` and `A1–A6` from checkpoint `ec54f18`.
- [Increment 3 plan](plans/2026-12-10-increment-03-intermediate-heat.md)
  is the umbrella plan for the Intermediate Heat and the foundations
  Increments 4 and 5 reuse. **Partial (2026-12-11):** stages S and A are done in
  simulation on `increment-3` (S3 waits for the Pi); stages B (T7, T8), C
  (T9–T12) and D (C1–C5) are not started and wait for a go-ahead. Nothing is
  physical evidence. Resume from the
  [stages S and A handoff](handoffs/2026-12-11-increment-03-stages-s-a.md).
- [Before Increment 3](handoffs/2026-12-04-pre-increment-03-physical-navigation.md)
  lists the physical navigation prerequisites, evidence and open checks.
- [Plans](plans/README.md) and [reviews](reviews/README.md) index the dated
  implementation plans and code reviews, including the two Increment 3
  stage A reviews.
- [Handoffs](handoffs/README.md) lists the dated continuation notes prepared
  on request.

Use the [system design](../design/README.md) for project-wide requirements
and interfaces, the [wiki](../wiki/index.md) for dated task results, and the
[archive](../archive/README.md) for completed plans and follow-up prompts.

## Local Pi sessions

Save raw Pi session exports under `docs/development/pi-sessions/` as
`YYYY-MM-DD-topic.jsonl`, for example `2026-12-05-physical-navigation.jsonl`.
Create the folder if needed. Git ignores the whole folder.
