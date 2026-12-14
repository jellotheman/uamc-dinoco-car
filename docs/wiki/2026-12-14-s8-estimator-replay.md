# S-8: B8b T4 offline estimator replay (simulation only)

- **Verdict (a) for the estimate:** T4 writes biased camera-path offsets/headings into the estimator. The errors recur without steering feedback; simulator-true lane inputs largely remove them with the same correction math. The nominal stop itself was an upstream stop-line re-hold, not a crosswalk hold caused by route-distance drift.
- Replay at `f32ab38` restored only `71a3454`'s lane inputs to one of two `RouteLocalizer`s. Both received the same recorded Arm, odometry and landmarks in bag order. The failing nominal (`B8b/sim-intermediate-r`, `20261214T041124Z-69536a81`) replayed ON and the passing nominal (`sim-intermediate-r2`, `20261214T043055Z-89eb40fa`) replayed OFF exactly matched recorded `s`, `d`, `psi` and validity at all 6,560 odometry stamps in each bag. Graph and overlay hashes matched.
- Failing-bag RMS versus `/sim/route_truth` interpolated at odometry stamps, ON / OFF (`d` and `psi` only when each estimate marked them valid):

| Truth route s | Along-route error (m) | Sideways error (m) | Heading error (rad) |
| --- | ---: | ---: | ---: |
| `sl_ring_318`, 8–9 m | 0.036 / 0.035 | 0.009 / 0.005 | 0.049 / 0.054 |
| `cw_east_road` approach, 15–20 m | 0.085 / 0.114 | 0.027 / 0.014 | 0.170 / 0.025 |

- On the lane spans feeding those approaches (3.10–7.35 and 12.70–16.85 m), accepted lane inputs already had RMS errors of 0.048 m / 0.118 rad and 0.045 m / 0.133 rad, respectively, with errors of both signs. ON's propagated heading RMS was 0.159 and 0.243 rad; truth substituted at the lane stamps cut it to 0.003 and 0.031 rad (no other math changed). A quadratic tangent extrapolation of the same observed points was worse, not a demonstrated small fix.
- ON made the nominal ring-crossing snap 0.063 m instead of 0.050 m; both accepted it. In the two `car_like` recordings (`sim-odom-r`, `sim-odom-r2`), the last ring view was partial at the hold, neither car reached 8 m (7.987 / 7.654 m max), and neither mode accepted a ring snap on either bag. That stall is not specific to T4.
- At sim 112.420 s, the nominal failure re-held at `sl_junction_north` (truth s = 17.357 m) as its clear zone coverage fell from 100% to 80%, just before the handoff to the crosswalk. The two estimates differed by only about 0.2 mm there (both ≈17.373 m). The passing bag handed off with full coverage still available. The scorer reports the earlier standstill against the crosswalk approach; replay does not prove that T4 caused the trajectories or coverage timing to diverge.
- No runtime changes; T4 stays reverted. Local replay, per-stamp CSVs and run logs: `build/s8/` in the S-8 worktree and `~/.local/state/uamc/runs/*-S8-*`. Offline rescoring confirmed the recorded crosswalk fail/pass. Nothing here validates the physical car.
