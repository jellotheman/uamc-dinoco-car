# Whole-codebase thermo-nuclear review on 2026-12-05

On 2026-12-05, the team requested a read-only audit of the entire UAMC
`v2` implementation at `af72359628d404870eb2beb482758174bc6e2753`.
Three reviewers covered motion and interfaces, bringup and operator
workflows, and sensing, simulation and firmware. The
[review report](../development/reviews/2026-12-05-v2-thermo-nuclear-review.md)
contains the ranked findings, code pointers and verification checks.

At `af72359`, the audit confirmed two geometry problems to resolve before
depending on the Basic stack for physical navigation. Stopping assessment
accepted a malformed scan rotation as clear, and the bypass could steer
using an alignment different from the one used for full-path clearance.
The audit also reproduced disagreement between a cancelled ROS action
status and a faulted mission outcome. A separate firmware finding covered
startup bus recovery and rejected samples changing the decoder baseline.

At `af72359`, the audit identified explicit ownership of a qualified
bypass, an authority phase, a replay session and a scored evidence record
as the main opportunities to remove complexity. Keep independent motion
authorization and stopping checks, separate receipt and source times, and
historical wire compatibility. The 959-line Basic scorer was the nearest
file to the skill's 1,000-line threshold.

On 2026-12-05, the review's scratch verification passed all nine ROS package
builds and 173 test entries. Current scorers passed ten saved S6/S7
recordings, and both ESP32 variants compiled. Worktree edits from the review
were confined to the report and wiki. See the
[earlier cleanup](2026-12-05-deslop-review.md),
[Basic Heat evidence](2026-12-04-basic-heat-rehearsal.md), and
[physical navigation handoff](../development/handoffs/2026-12-04-pre-increment-03-physical-navigation.md).
