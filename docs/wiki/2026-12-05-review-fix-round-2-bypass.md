# Review fix round 2 on 2026-12-05

On 2026-12-05, a Chief of Staff worker cleared finding 2 of the
[thermo-nuclear review](../development/reviews/2026-12-05-v2-thermo-nuclear-review.md)
as [round 2](../development/plans/2026-12-05-thermo-nuclear-review-fixes.md)
of the fix plan, in the `v2` worktree after `07662dd`. The first Round 2
worker timed out after gathering a 14-recording scorer baseline; the retry
finished, using that baseline for the regression comparison.

The Basic bypass could steer a lane alignment different from the one its
clearance-checked path was built from. As of round 2, `BasicCourse` owns one
`BypassCandidate` bundling the checked `BasicBypassReference`, the alignment
it was clearance-checked against, the lane observation image stamp, the
clearance-check scan stamp, the coverage verdict and the build origin.
`assess_departure` rebuilds the candidate — restarting clearance checking —
when the standstill lane fit drifts past 0.008 m lateral or 0.04 rad heading,
when axle progress creeps past `DEPARTURE_DRIFT_M`, or when the checked lane
observation ages past the sensor freshness window. During the bypass,
steering uses the checked alignment from the single `bypass_started_m_`
departure anchor, and a live alignment that deviates from the checked path's
own `expected_alignment(progress)` beyond 0.03 m / 0.10 rad drops the tracking
evidence so the policy faults through the existing
"Required bypass tracking evidence lost" path.

On 2026-12-05, the supervisor ruled Option B for the published provenance:
no wire change. In WaitBypass and Bypass, `camera_source.stamp` in
`BasicStateV2` carries the camera image of the lane observation that defined
the checked path (documented in the message), while `scan_source.stamp` keeps
the clearance-check scan meaning. Extending the message was rejected because
the strict recorded-hash gate and name-resolved deserialization in the
archived-bag tooling would permanently unscore the six S7 Basic recordings.

The round added four tests: the review's reproduced scenario (a realigned
candidate scores `Occupied` against the same scan where the checked path
scored `Clear`, so the departure holds until the re-check), the WaitBypass
re-check hold and release, a mid-bypass lane-drift fault, and
`expected_alignment` behavior. A fresh `colcon build` of all nine packages and
`colcon test` reported 220 tests with zero errors, failures or skips, and both
scorers passed all archived recordings — S7 Basic nominal/blocked/prohibited/
stale/uncertain/withheld, S6 Basic nominal plus the five variants, and the
S6/S7 Qualification runs — with checks and `result_s` byte-identical to the
pre-change baseline.

Rounds 3–8 remain in the
[fix plan](../development/plans/2026-12-05-thermo-nuclear-review-fixes.md).
Per-request stopping checks in motion authority stayed independent.