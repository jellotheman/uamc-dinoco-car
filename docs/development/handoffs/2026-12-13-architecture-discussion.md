# Handoff: continue the post-T12 architecture discussion

Written 2026-12-13, about 08:10 UTC, at `inc3-stage-c` / `increment-3` `b007b1f` plus two uncommitted review
files (committed with this note). Every claim below was true then and may have moved on. Check the
branch, `git status --short --branch` and the files named here before acting on any of it. Everything in
this project is simulation or document evidence; none of it is physical evidence.

**MAKE NO MISTAKES.** The user said this twice. Read the sources, verify every claim against the code at
`HEAD` with file and line, and do not paraphrase from memory.

## What the next session is for

1. **Update the architecture review and the post-T12 plan** using the two new documents below, **without
   deleting or overwriting what is already written**. Add dated sections and mark superseded claims as
   superseded, leaving the old text in place (the wiki rule in `AGENTS.md`: dated claims, new claim added,
   old one marked superseded).
2. **Then continue the discussion with the user**: find the quickest way to address **every** D entry
   (D-1 to D-11) and **every** ticket (AR0 to AR9). The user holds that all of them are important enough to
   address individually. If no shortcut fits, address them all individually and refine the plan, the order,
   the groups and the review until the plan cannot fail by construction: each group has a stated check that
   proves it, a stated fallback, and a stated order. Do not answer with "I cannot guarantee"; put the
   guarantee into the plan's structure instead.

## Read first (in order)

`AGENTS.md`, `README.md`, `docs/README.md`, `docs/design/README.md`, `ros2_ws/src/README.md`,
`docs/development/handoffs/README.md`, then:

- The review: `docs/development/reviews/2026-12-13-increment-03-task-architecture.md` (D-1 to D-11).
- The plan: `docs/development/plans/2026-12-13-post-t12-task-architecture.md` (AR0 to AR9; its status line
  says it starts after T12 closeout, which has now happened on a reduced gate).
- **The architecture analysis** (an Opus agent, 2026-12-13, read-only):
  `docs/development/reviews/2026-12-13-architecture-review-analysis.md`. It checks every D entry against the
  code, finds the review's section 4 out of date, and proposes work groups A to E.
- **The competition run walkthrough** (an Opus agent, 2026-12-13, read-only):
  `docs/development/reviews/2026-12-13-competition-run-walkthrough.md`. It describes what a competition run is
  (heats, arm and start, hands-off, what is scored) and lists the unknowns.
- The stage close: `docs/development/handoffs/2026-12-13-increment-03-stage-c-close.md` and
  `...-stage-c-part-02.md`; the umbrella plan `docs/development/plans/2026-12-10-increment-03-intermediate-heat.md`;
  the decisions log `docs/wiki/2026-12-10-increment-03-decisions.md`; design docs `docs/design/` (requirements,
  interface control, concept of operations, verification).
- Cheap-check ladder: `docs/wiki/2026-12-13-sim-feedback-speed.md`. Comparison with another team's stack:
  `docs/wiki/2026-12-13-bfmc-reference-comparison.md`.

## What the two documents found (summary; verify before relying on it)

- The review's section 4 is out of date: stop lines and the static obstruction are now on the Intermediate
  route and scored (`6604499`, `e2c6871`, `6ae8d78` to `54bf2dc`); the localisation fix is `2e775f0`.
- A signal-handler bug from that section is still present (`signal_handler.cpp:61-79`): if the light stops
  being green after the hold point but before the stop line, the car can stop on the crosswalk.
- The analysis says the plan's AR1 and AR3 each add a new interface as written, AR4 asks for a recording T12
  already produced, and AR2, AR5, AR6, AR7 add features. It proposes deferring five D entries (D-1, full D-2,
  D-4, D-8, full D-6) to later plans or to the car. **The user does not accept deferral by default:** treat each
  proposed deferral as a question to settle with them, with a reason tied to a requirement.
- The walkthrough says the real event structure and rules come from the Techfest UAMC problem statement
  (heats 16 to 17 December and Semifinal and Grand Finale on 18 December, **year unstated**; the user must
  confirm the dates). The route, time limit, attempts, start procedure, official layout, bus-lane, fog and
  speed-zone rules and parking tolerance are unconfirmed. It also says only Qualification can launch on the
  car, the car has no reverse (so cannot park), and U4 and A6-phys are open. **Verify that last claim directly
  in the firmware and design docs before building anything on it.**

## Constraints (carry over from the user's standing rules)

- Simulation and documents only. Qualification and Basic behaviour unchanged. No speed increase. Nothing
  counts as physical evidence. Explain jargon plainly and say what is sim-only and what is on the car.
- Never push without asking. Commit locally with the trailer
  `Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>`. Never write credentials into files. Never read or
  print `~/.kaggle`.
- ROS_DOMAIN_ID 50 (97 is replay-only). One Gazebo at a time. Run long checks through
  `./scripts/run-logged.sh LOG COMMAND...` with `--incremental`; reuse one install; write no polling loops;
  stop the domain-50 daemon and leave no background processes.
- When a check fails, run that one failing case alone once to learn whether it is load, report both results
  with reasoning, do not rerun a whole mode. End every report with a plain list of each check run and its result.
- Subagents: atomic, small, briefed with context pointers and told to find what they need themselves.
  Implementers, diagnosers and reviewers on Opus; research and very large context ingestion on Sonnet. The
  session coordinates; never put a coordinator inside a worker.
- The user has very little time and is frustrated by delay: keep reports short, lead with the outcome and the
  decision needed. Their latest instruction overrides the earlier "no scope creep" note: they want every D entry
  and ticket addressed.
- The user's other session edits docs in this worktree. Never stage, revert or reformat files you did not
  change; commit with explicit paths only.
- A separate new session is investigating whether the operator overhead map matches the organiser's full
  Intermediate track (`Track.svg`, T8g). Do not duplicate that work; if it finds a real mismatch, it affects
  the whole plan, so ask the user for its result first.

## Suggested skills

`codebase-design` (module and seam vocabulary), `grilling` or `grill-with-docs` (to press the user on the open
D-5 crosswalk rule and each proposed deferral), `domain-modeling` (decisions log entries), `writing-for-agents`
(for the updated review and plan), `tdd` and `diagnosing-bugs` for any worker briefs, `chief-of-staff` for
delegation and the wiki.

## Next actions

1. Confirm the state (`git status`, the two review files committed, no stray processes).
2. Read the sources above; verify the analysis's claims about the code at `HEAD`.
3. Update the review and the plan by appending dated sections; keep all old text; mark superseded items.
4. Ask the user the open questions: the dates and year of the event, the D-5 crosswalk rule, which proposed
   deferrals they accept, and whether the map-comparison session found anything.
5. Produce the refined plan: every D entry and every AR ticket, grouped, ordered, each group with its own check
   and fallback, using the cheapest checks first. Present it to the user for approval before any implementation.

## Update 2026-12-13: map comparison result

The map-comparison session finished; this answers next action 4's last question. **No track mismatch.**
The overhead map, the Gazebo floor and all T9–T12 tests use the organiser's track. The map only looks
different because it is a schematic of graph edges.

One real item: four stop lines sit off the drawn bars because of the keep-left reading (D10). It is
recorded in the review's section 6 and in the plan's "Inputs added 2026-12-13". The same section records
the D-4 and costmap facts: route tasks steer on the Dijkstra route with our pure pursuit by default, RPP
is opt-in, and nothing reads `/local_costmap`. Report:
`~/.local/state/uamc/rewrite-delivery/increment-03-evidence/T12-obstruction/map-comparison.md`.
