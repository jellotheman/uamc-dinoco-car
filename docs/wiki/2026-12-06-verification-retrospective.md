# Verification retrospective — 2026-12-06

The starting checkpoint was `2a07cd1` (checked bypass alignment). This result
covers the verified retrospective diff applied to that checkpoint, not a new
commit. Production launches, driving code, both scorers and ROS interfaces
were unchanged.
The work makes three verification paths repeatable:

| Check | Observed result |
| --- | --- |
| [Clean Jazzy verification](../../ros2_ws/src/README.md#clean-build-and-test) | The local clean run built all nine ROS packages and reported 222 colcon test entries with zero errors, failures or skips. The workflow calls the same script on GitHub Actions; hosted CI had not run. |
| [Bag-free launch checks](../../ros2_ws/src/uamc_bringup/README.md#launch-checks-and-simulation-smoke-tests) | The expanded tests checked replay preflight and read-only action assembly, full bringup's rejection of domain `97`, combined simulator artifacts against matching saved settings for both tasks, and standalone obstacle and sensor switches. No launch children were started. |
| [Archived scorer regression](../archive/scorer-regression.md) | Using the original [rehearsal archive](2026-12-04-basic-heat-rehearsal.md) and the unchanged interface definitions, both scorers from `2a07cd1` captured 13 passing reports. The retrospective tree matched all 13 full JSON reports, with only Basic `trace.record` normalized to its manifest-relative path. The cases are six Basic each from S6 and S7 and one S7 Qualification. A separate check matched a relocated archive and exercised failure paths. |

The archive, baseline and test output stayed outside Git. Archived equality
checks scoring on fixed data, not whether new runs reproduce it. The launch
checks are not evidence of runtime replay isolation, live Gazebo behavior,
GUI behavior, or vehicle readiness. No new live simulation, replay smoke or
physical acceptance was run in this retrospective.

The [Round 4 runtime fixes](../development/plans/2026-12-05-thermo-nuclear-review-fixes.md)
remain separate and open: enforce exclusive replay ownership and release on
shutdown or failure, validate live domains in both entry points, and make
saved settings authoritative when combined-launch inputs disagree. Use the
[bringup acceptance gates](../../ros2_ws/src/uamc_bringup/README.md#open-round-4-acceptance-gates)
and the [conflicting-input check](../../ros2_ws/src/uamc_sim/README.md#combined-session-precedence)
to distinguish bag-free regression coverage from runtime evidence.
