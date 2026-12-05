# Basic Heat rehearsal — 2026-12-04

Increment 2 S6 was committed as b4933a4. The S7 interface binding is
5940c4c794711f84a91cbc2fc0ec4a3f4cca2352 and runtime is
32b8b3ccdaf34d000569cb5473a3ffbcd3c29c0b. The S7 checkpoint audit
verified the committed runtime tree against the tested tree. The
[interface binding](../design/interface-control.md) and
[verification gates](../design/verification-validation.md) describe the contracts
and acceptance scope. The [practice guide](../../ros2_ws/src/uamc_bringup/README.md)
provides operating and replay commands.

The clean S7 build passed nine packages and 172 colcon entries. Six Basic
cases passed independent scoring, including nominal, uncertain, withheld,
prohibited, blocked and stale cases. The fresh nominal reached 5.4812 m of
progress, with 0.047047 m minimum obstacle clearance and a positive 0.077 mm
return margin. That narrow margin applies to this measured run and declared
scoring assumptions. Fresh Qualification nominal passed with 3.0168 mm
lane margin, 0.2098990 ± 0.0076261 m finish clearance and 0 m/s dwell peak.
Nine affected Qualification regressions passed. Clock reset established
neutral output while measured standstill remained unverified.

The original S6 stale smoke passed, but its score JSON failed despite a zero
wrapper exit. Earlier claims that all six original S6 scores passed were
incorrect. Receipt-aware rescoring passed both preserved S6 and S7 stale bags.
Recorder receipt order supplies measured chronology and does not establish
exact authority callback order. The S7 audit checked eight raw score verdicts.

Native isolated replay passed for archived and fresh Qualification and Basic
recordings. Both Basic read-only Qt outcome checks passed. Replay had no
command sinks or authority services, the separate live graph remained disarmed
and neutral, and archive hashes were unchanged. Camera stamp matches were
795/799 for archived Basic and 821/828 for fresh Basic. Replay stopped after
sufficient samples and did not cover full bags. Synthetic Qt and read-only
replay leave independent live teammate operation open.

The local evidence root is
/home/sreer/.local/state/uamc/rewrite-delivery/increment-02-evidence/.
The S7 checkpoint-audit.json, qualification-regressions, replay-matrix-resume
and stale-proof-fix retain the audit, checks and correction. S8
authority-assessment-review.md and closeout-inventory.md record the source
review and full dependency inventory. These records live
outside the Git checkout. The earlier
[Qualification rehearsal](2026-12-02-qualification-rehearsal.md) retains its
own scene and evidence.

## Remaining dependencies

- State estimation needs modeled wheel measurement and simulated IMU for an
  opt-in wheel and IMU trial, with drift scored independently against Gazebo
  truth. A physical IMU-only experiment needs Pi and car access and must ignore
  any publishing wheel stream. Qualified wheel odometry and transforms precede
  localization and RPP or rolling costmap trials. Optional MPC also needs a
  calibrated model, usable state and optimizer timing. Keep the sensor-relative
  Basic baseline until an alternative is justified.
- Practice track and perception trials depend on the actual track and
  assignment. Pi measurements of frame age, CPU and misses inform detector and
  processing decisions. Neural detector trials remain deferred.
- Installed vehicle commissioning needs Pi and physical access and a supervised
  restrained bench. Verify controller, firmware and protocol, watchdog, wiring,
  genuine feedback, calibration, neutral and expiry, cutoff and safety
  protections before enabling actuation. Twelve offline fake-serial cases
  passed and do not establish installed readiness. See
  [vehicle interfaces](../design/interface-control.md) and
  [evidence by environment](../design/verification-validation.md#evidence-by-environment).
- Official acceptance needs organizer layout, route, assignment and procedures,
  including maneuver and scoring criteria. Actual track evidence, applicable
  submission and inspections remain open. Team practice uses labeled assumptions.
- Intermediate Heat needs selected course and route, qualified state and
  steering limits for signals, roundabout and parking. Semifinal depends on
  preceding capabilities and applicable rules across a continuous repeatable
  circuit. Grand Finale needs qualified moving-object and gap evidence and the
  announced rule. See [scenario gates](../design/verification-validation.md#scenario-validation-and-increment-gates).
- The live legacy authority endpoint is retired. Old schema remains for archive
  decoding. Deletion needs a separate decision and verified old-bag decoding.
  The proposed S6 interface note also needs a separate binding decision. A
  same-session authority revision reset needs an epoch contract if that lifecycle
  becomes necessary.
- S5 timing failures remain available for attribution if they recur or the
  profile changes. Narrow Basic margins limit generalization. The
  [authority source map](../../ros2_ws/src/uamc_authority/README.md#source-navigation)
  and [assessment contract](../../ros2_ws/src/uamc_assessment/README.md)
  document the present seams. A reusable authority policy extraction would need
  its own design and ordering verification.

Simulation and replay support the measured properties above. Physical
commissioning, official event acceptance and independent live teammate use
remain open.
