# Review fix round 1 on 2026-12-05

On 2026-12-05, a Chief of Staff worker cleared finding 1 of the
[thermo-nuclear review](../development/reviews/2026-12-05-v2-thermo-nuclear-review.md)
as [round 1](../development/plans/2026-12-05-thermo-nuclear-review-fixes.md)
of the fix plan, in the `v2` worktree after checkpoint `7453150`.

The swept stopping assessment `uamc::assess` had accepted a malformed scan
rotation as clear. As of round 1, `assess` reuses the library's
`valid_transform` check (orthonormal, right-handed, finite origin) after the
tilt check, and rejects invalid footprints and non-finite curvature or
horizon before computing stopping distance. The path and conflict-region
assessments were unchanged, and the three calculations stay separate.

The round added six `SweptAssessment` tests: non-orthonormal rotation,
left-handed rotation, NaN and infinite curvature, zero, NaN and infinite
footprint extents (all `Unknown`), plus a valid 0.35 rad yaw rotation with
left curvature (still `Clear`). A standalone repro of the review case
(`rotation[0][0] = 2.0`) then matched `assess` and `assess_path` with
`Unknown` and the reason "Invalid horizontal scan transform".

Verification used a fresh `colcon build --packages-above uamc_assessment`
(uamc_assessment, uamc_perception, uamc_authority, uamc_mission,
uamc_bringup) and reported 208 tests with zero errors, failures or skips,
including the prior contact distance, scan coverage and clearance
expectations. The change is offline library work; nothing is committed, and
live nodes keep receiving tf2 transforms in normal operation.

Round 2 (finding 2, bypass alignment) follows the plan's order. See the
[fix plan](../development/plans/2026-12-05-thermo-nuclear-review-fixes.md)
for the remaining rounds.