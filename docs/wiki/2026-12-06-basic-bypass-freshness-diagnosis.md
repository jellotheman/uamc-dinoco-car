# Basic nominal bypass freshness diagnosis — 2026-12-06

This read-only diagnosis followed the [Round 4 launch checks](2026-12-06-review-fix-round-4-launch.md) on `v2` at `83c4e60`. Two candidate runs and one pre–Round 4 launch comparison using the same binaries and effective settings terminated at 2.79–2.80 m with `Waiting for matching current Basic state, intent and observations`.

## Findings

- At `83c4e60`, `BasicCourse::publish_state` publishes the camera and scan timestamps of the path cleared at departure throughout active bypass. `MotionAuthority::basic_state_current` treats both timestamps as current evidence and requires each to be no more than 0.35 s old. An unmatched join holds neutral and then faults after the 0.2 s wall-clock command timeout. The two uses of the timestamps conflict once the checked path's inputs age.
- In the first failed bag, bypass started at simulation time 22.588 s with camera and scan stamps of 22.350 and 22.500 s. The camera aged out at 22.700 s. The first recorded matching-evidence wait was at 22.716 s and the recorded fault at 22.936 s. The other failing captures also retained the departure source stamps. Bag receipt order does not establish authority callback order or rule out an additional failing predicate on a given tick.
- The [S7 nominal recording](2026-12-04-basic-heat-rehearsal.md), at runtime checkpoint `32b8b3c`, used advancing bypass observation stamps and completed at 5.4812 m of progress. [Round 2](2026-12-05-review-fix-round-2-bypass.md), commit `2a07cd1`, introduced the implicated publication behavior to preserve the checked path's provenance, but the diagnosis did not run a fresh simulation at that exact commit. The evidence brackets the observed fresh-run regression after the S7 pass and no later than `83c4e60`; later offline scoring of old bags does not narrow it.
- The generated Basic world has a magenta finish marker at x = 6.00 m and a declared rear-axle standstill zone at x = 5.38–5.56 m. Nominal requires the intersection stop, crossing yield and release, permitted bypass and lane return, then a fresh finish observation and measured standstill. The crossing actor was removed in the failing runs; they ended near bypass entry, not at a missing or unreachable finish.

## Follow-up

Confirm the mechanism with an isolated differential run before changing the contract. Keep the historical checked-path timestamps truthful, and distinguish them from the independent live evidence required to authorize motion. Do not relax freshness or clearance to make nominal pass. A regression should exercise a sustained bypass beyond the freshness window, successful finish with valid inputs, and a safe stop when live evidence goes stale. Check archived wire compatibility before selecting a representation.

Retained local analysis: `/tmp/uamc-basic-diagnosis.txt` and `/tmp/uamc-join-comparison.out`. The diagnosis compared captured bag evidence and source; it did not change runtime code or run a new Gazebo or vehicle test.
