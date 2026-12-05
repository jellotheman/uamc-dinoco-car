# UAMC v2 handoff — whole-project visibility review

Prepared 2026-12-02. This is the continuation note for the latest request.
The previous handoff was a temporary save point and predates the two pushes
and the user's diagnosis below.

## Resume here

The user identified the main problem after scanning the newly reviewed
documents: **the rewrite reads like a plan for the first increment rather
than a plan for the whole project**. Phase 1 was tentative. It should not
appear to define the system. The other phases exist in the operating
scenarios, requirements and delivery mapping, but readers must assemble the
picture across files. The architecture and ICD go much deeper on the first
run than anything after it. This is a genuine hierarchy and scope issue,
not just a request to add links or more paragraphs.

When resuming this work, invoke the project-local **chief-of-staff** skill.
Do a short pre-analysis of the planning set as a whole, then orchestrate
**fresh** subagents using the concerns and relationships that emerge. The
user explicitly left the agents' approaches and assignments freeform.
Do not reuse the last fixed review procedure or mechanically assign the
same Phase 1 visibility check to one agent per file. Allow cross-document
investigation and synthesis. The Chief should coordinate ownership of
overlapping edits and integrate the findings into a coherent planning set.

The user permits a relaxed interpretation of their earlier documentation
constraints where that clearly advances or makes the goal easier. Use
judgment about structure, grouping, ownership and detail. Preserve the
project's intent, evidence boundaries and actual operating constraints.
There is no mandate for a particular new file, document count, template,
phase taxonomy or review rubric. Treat the artifact set as revisable, not
as text to preserve. The goal is that a teammate can see the intended
whole system, understand how the increments build on it, and locate the
relevant level of detail without hunting. This is a documentation task.

## Workspace and checkpoint

Use Ubuntu-24.04 WSL. The design lives on **v2** in
/home/sreer/projects/uamc-v2. The **v1** proof of concept is in
/home/sreer/projects/uamc. The Windows workspace's AGENTS.md explains the
pointer setup. Read the v2 AGENTS.md and root README before editing, and
recheck the Git status of both worktrees.

On 2026-12-02 both checkouts were clean. v2 tracked origin/v2 at
997e343bf58c9baeed66c248a7bc0a62b8ee60f8. The earlier design snapshot is
15959188fee0ac1901d1a127e72250b601e3c575. Both were committed and pushed at
the user's request. v2 deliberately starts from initial commit decc82b,
not from the v1 tip. v1 remained at 89ae81230bcb4816932c719d8505b7b6361460cc.
The current turn saved this note only. Follow the next request for any
new commit or push.

## Read before deciding

- [Design overview](../../design/README.md), the
  entry point for event mapping and the design documents. The
  [first-run guide](../../guides/practice-simulation.md) covers operation.
- The five supporting files beside it: concept-of-operations.md,
  system-requirements.md, system-architecture.md, interface-control.md and
  verification-validation.md. Jump from the index, then read across
  documents, including later behavior and scenario validation. The last
  pass verified 50 requirement rows against 50 verification rows and
  separated simulation, replay, bench, vehicle and event evidence.
- [Dated wiki](../../wiki/index.md).
  The user agreed to this location. It contains the baseline and operator
  workflow review records. Use it with Chief of Staff as historical memory.
  The [earlier ConOps methodology note](../../archive/conops-guidance.md) is archived.
- The v1 [planning/control comparison](https://github.com/jellotheman/uamc-dinoco-car/blob/cdfd243aa8ab7cd321dbcd38f0f2fba7c188bc9e/docs/development/planning-control-comparison.md)
  and [code quality review](https://github.com/jellotheman/uamc-dinoco-car/blob/cdfd243aa8ab7cd321dbcd38f0f2fba7c188bc9e/docs/development/code-quality-review.md).
  The user repeatedly called out these as valuable sources, especially the
  review's conclusions outside the numbered findings. The v1 operation
  guide, dashboard package and validation archive give concrete evidence.
- The design overview pins the competition brief by checksum and links the
  Dinoco Pi/ESP32 repository, Simon Li's AD and Bosch BFMC references.
  The supplied PDF was in Windows Downloads as
  UAMC_Problem_Statement_compressed.pdf. Treat outside examples as evidence
  and keep the organizer's authoritative inputs distinct. Do not copy
  private access information from supplied media.

## How the work got here

This began with cleaning up v1's Markdown: remove redundant or stale material,
preserve the information rather than duplicate wording, establish clear
responsibilities and keep navigation useful to teammates. It shifted to
control/planning and a code quality review when the user saw duplicated
responsibilities and bespoke machinery before a trusted whole system existed.
The audit compared the prototype with AD and maintained ROS packages. Its
overarching lessons were to prove a small end-to-end run, minimize owned
code, evaluate stock infrastructure before writing substitutes, and define
who owns behavior and motion authority. Consult the two v1 artifacts for
technical detail. A practice simulation reached an obstacle stop. That is
bounded prototype evidence, not verified physical operation of this stack.

The user then commissioned a clean v2 rewrite for the full competition using
ROS 2 Jazzy, Gazebo Harmonic and straightforward C++17. That supersedes
Python-first advice from the older review. They want one well-made system
that gains capabilities cumulatively, not a separate rewrite per stage.
The tentative delivery mapping is qualification, Basic Heat, Intermediate
Heat, Semifinal and Grand Finale. The vehicle itself should be understandable
as an autonomous RC car for marked, controlled courses, with competition
rules as deployment constraints and evidence priorities. Let future
capabilities inform early choices without building every future mechanism
before the first drive.

The ConOps was deliberately expanded from a thin outline into operating
walkthroughs, including later runs. The user asked how the five documents
should evolve when the system is built in increments. The working answer
was one traceable set, refined together as design and test evidence arrives.
The last Chief of Staff pass completed the other four files, then a separate
fresh review rewrote all six planning files and improved the operator path.
That pass made the next build easier to follow but still foregrounded it
over the whole project. The user now wants the broader framing corrected,
with permission to revisit how the documents divide responsibility.

Keep the useful usability gains: the user dislikes v1's cumbersome run
workflow and does not want it recreated. Its RViz views, C++ dashboard and
tests are candidates for selective reuse in a simpler v2 experience.
Current docs distinguish the first working demonstration from full
increment acceptance. No v2 runtime or hardware validation has happened.
Pi access, installed firmware/cutoff and genuine feedback without a wheel
odometer remain physical evidence gaps. Exact course data and some event
procedures remain organizer inputs. These gaps need not prevent making the
whole project's intent and decisions legible.

User working preferences: make routine decisions independently, ask only
when evidence cannot resolve a material choice, delegate substantial reading
to fresh agents, and provide roughly 10% progress updates on substantial
work. Terra or Luna may be useful for bounded research, with stronger models
for substantive judgment. Use small sets of primary sources when needed.

## Suggested skills

- **chief-of-staff** is explicitly requested for the resumed work. Use the
  active project's skill and existing wiki.
- **research** is available if the pre-analysis uncovers a genuine factual
  gap requiring primary sources.
- **codebase-design** may help if the review reveals a disputed responsibility
  or boundary. The user left other procedures and assignments open.
