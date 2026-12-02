# Qualification rehearsal — 2026-12-02

The v2 worktree at `15dbd0d8fd00bb94cae70a91b184240324ed6492`,
with uncommitted implementation and review corrections, was exercised on
Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic. The practice scene was
`qualification_practice_1`; the post-review profile was `qualification_sim_2`
with full-azimuth simulated scan, 0.16 m/s cruise and 0.60 m lookahead.
Scoring used independent simulator world pose and fixed rehearsal geometry
and uncertainty. These results apply to this scene and profile.

| Run | Conservative lane margin | Finish clearance | Independent dwell peak |
| --- | ---: | ---: | ---: |
| Headless `f03fbba0-1909-4301-ab37-2e3efe62aab7` | +2.752 mm | 0.209985 ± 0.003389 m | 0 m/s |
| Qt `9f20a2d0-d03a-b4b0-6286-f48a45861df8` | +2.770 mm | 0.211189 ± 0.005084 m | 0 m/s |
| Final Qt `4f13e84a-fbdd-e0cc-6ab3-2ca787de5211` | +2.785 mm | 0.214267 ± 0.005931 m | 0 m/s |

These runs completed with independent score passes and neutral authority
after the result. The two Qt runs exercised the actual PracticeView controls.
The first Qt fixture used an owned adapter stop after the terminal result to
close that bag. The public owner Ctrl-C fixture verified graceful closure.

Controlled cases covered adjacent and removed obstacles, Stop during an
approach and pending Start, lost lane and stopping assessment, startup input
and recording blockers, held source timestamps, clock pause and reset,
authority expiry, obsolete session requests, adapter and bridge exit, owner
shutdown, and action cancellation. Post-review checks included curved-flank
scan coverage, bridge discovery and expiration of a Start reservation without
fresh intent. The clock-reset case faulted, stayed neutral and denied reset.
Measured standstill after reset is unknown because the selected Gazebo motion
topic stopped publishing.

Replay exercised nominal completion, input loss, interruption and restart in an
isolated graph alongside a separate disarmed simulation. The post-review Qt
record replayed 1,053 historical commands and recomputed 246 valid lane
outputs. Lane recomputation starts from the beginning of the bag to load
static transforms. Interrupted playback showed the capture-end cause and
whether a confirmed mission result was present.

Final authority fixtures refreshed unrelated inputs during an active run
and confirmed that wrong-source, nonfinite, obsolete and stale requests,
and empty or stale raw scans, led to the targeted fault and neutral output.
Explicit replay-domain Arm, Start and drive attempts left the separate live
graph disarmed with 1,209 neutral commands. Delayed Arm and Start replies
were tested with the actual Qt view and controlled DDS session and backend
identity changes. Old-session request rejection was tested on a separate
Gazebo relaunch. The final Qt completion followed the delayed Start fix.

The local evidence root is
`/home/sreer/.local/state/uamc/rewrite-delivery/increment-01-evidence/`.
`gate-145320/pre-review-verification.md` records the earlier full baseline,
including its earlier `qualification_sim_1` profile and test commands;
`review-150847/post-review-focused.md` records the post-review build, scores,
fixtures, UI and replay artifacts. `final-authority`,
`final-replay-traffic-pass` and `restart-fixture` hold the final targeted
checks and scored Qt repeat. The delivery log is
`/home/sreer/.local/state/uamc/rewrite-delivery/increment-01.md`.
The records are stored in local state outside the Git checkout.

After an interruption left the mission source empty and temporary recovery
copies absent, the reviewed mission and package guide were restored from the
prior local task record, followed by the authority completion check. A fresh
five-package sequential one-job build passed; a later one-job incremental build
also passed after review corrections. Simulations were run one at a time, and
owned processes were stopped before WSL cache reclamation. This preserved Windows memory headroom on the test host.

Actual vehicle inspection, calibration, firmware and wiring, genuine feedback,
independent cutoff and supervised commissioning remain open. Physical actuation, the qualification submission and official event gates
require their own evidence. Later competition scenarios and their official inputs
also remain open.
