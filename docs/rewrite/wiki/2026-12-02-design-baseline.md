# 2026-12-02 design baseline

On 2026-12-02, the team chose `docs/rewrite/wiki/` as the home for dated
rewrite decisions. The [wiki index](index.md) links this record. The
[rewrite index](../README.md) owns the current plan and checkpoint.

On 2026-12-02, the team commissioned the four remaining design documents
alongside the [ConOps](../concept-of-operations.md). The scope was one vehicle
built through cumulative capabilities. The first capability was a repeatable
lane and obstruction run. Later event rules and runs were to guide early design
without requiring every later behavior in the first build.

On 2026-12-02, the design pass used the `v1` codebase at
`jellotheman/uamc-dinoco-car@89ae812` for lessons, including the earlier
[planning/control comparison](https://github.com/jellotheman/uamc-dinoco-car/blob/cdfd243aa8ab7cd321dbcd38f0f2fba7c188bc9e/docs/development/planning-control-comparison.md)
and [code quality review](https://github.com/jellotheman/uamc-dinoco-car/blob/cdfd243aa8ab7cd321dbcd38f0f2fba7c188bc9e/docs/development/code-quality-review.md).
The referenced `v1` results and team-reported Dinoco run were separate from
evidence for the rewrite.

On 2026-12-02, the [requirements](../system-requirements.md) separated the
qualification obstacle finish from a healthy traffic wait and from a fault.
The [architecture](../system-architecture.md) assigned task behavior and
final movement permission to separate owners. The [ICD](../interface-control.md)
carried that split into commands, source age, session identity and status.
The [verification matrix](../verification-validation.md) associated checks
with requirement IDs and kept simulation, replay and vehicle evidence distinct.

On 2026-12-02, the architecture pass kept maintained launch and recording
tools as defaults and made Nav2 tracking a trial with a measured fit decision.
The [first-increment design](../system-architecture.md#first-increment)
recorded the trial and the local tracking fallback.

On 2026-12-02, the authoring retrospective identified one coordination cost:
dependent authors had to confirm filenames before linking their drafts. The
verification brief included the exact filenames. Use one shared file-to-owner
list the next time these documents are revised in parallel.

On 2026-12-02, the team moved the earlier [ConOps research note](../archive/conops-guidance.md)
to the archive. Its working process had already been incorporated into the
rewrite index.

Later on 2026-12-02, the [whole-project planning review](2026-12-02-whole-project-planning-review.md)
expanded the architecture, interfaces and acceptance planning across all
increments. It kept the first practice build as one step in that sequence.
