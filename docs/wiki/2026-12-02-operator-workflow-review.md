# 2026-12-02 operator workflow review

On 2026-12-02, the user asked for a fresh review of the six rewrite planning
files and clarified that the v1 run workflow had been cumbersome. The review
started from the published [design checkpoint](https://github.com/jellotheman/uamc-dinoco-car/commit/15959188fee0ac1901d1a127e72250b601e3c575).
This follows the [earlier design-baseline record](2026-12-02-design-baseline.md).

At `jellotheman/uamc-dinoco-car@89ae812`, the
[v1 operation guide](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/operation.md)
used multiple prepared terminals for its command-line workflow. The
[v1 dashboard](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/dashboard/README.md)
gave the review useful examples of visualization, stale status and uncertain
command outcomes. The user directed the team to retain useful assets and
lessons where they serve a simpler operator experience.

On 2026-12-02, three fresh reviewers used the perspectives of a systems lead,
a robotics integrator and an operator/test lead. They traced a first run,
challenged assumptions against the prototype, revised the owning documents
and reconciled shared behavior. Use the [rewrite index](../design/README.md) for the
current workflow and the [wiki index](index.md) for dated decisions.

On 2026-12-02, the review separated the planned first working simulation from
full [increment acceptance](../design/verification-validation.md#first-increment-acceptance).
The first demonstration called for a default launch, operator controls,
automatic recording and a nominal obstacle stop. Full acceptance added fault
checks, headless repeatability and isolated replay. The
[architecture](../design/system-architecture.md#first-increment) tied operator Stop
to independent motion authorization and kept the useful dashboard assets as
reuse candidates for that workflow.

Later on 2026-12-02, the [whole-project planning review](2026-12-02-whole-project-planning-review.md)
moved the practice workflow under the cumulative delivery map and extended
the shared run workflow through waits, maneuver handoffs and full-course
evidence.
