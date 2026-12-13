# Physical command cadence and LiDAR scan gate

2026-12-13; code checkpoint `cb01f84` on `increment-3`. During T11 setup, the
full physical launch produced invalid motion feedback (encoder state B), though
the sensor-only launch and T8/T10 actuator sweeps had normal wheel telemetry.

The saved T8 and T10 sweeps sent commands every 50 ms and recorded about 100 Hz
wheel and 50 Hz IMU data. With drive power cut and the port exclusively owned,
a raw serial comparison on the Pi gave about 150 telemetry lines/s without
commands and with valid neutral commands every 50 ms, but about 13 lines/s with
valid neutral commands every 20 ms. Malformed commands at 20 ms did not cause
the slowdown. Consecutive encoder sequence numbers carried device timestamps
160–200 ms apart and state B: the sampling loop itself was delayed, rather than
only host delivery. The exact firmware operation causing that delay remains
unconfirmed.

`cb01f84` keeps the simulated authority's 20 ms period and sets the physical
launch to 50 ms. Stop and cancellation still publish neutral in their service
callbacks; periodic stale-input and obstacle checks can take up to 30 ms longer.
An isolated extra neutral command in a 50 ms stream did not interrupt normal
telemetry. A focused authority test covers immediate Stop at the physical period;
physical stopping response and behaviour under changing motion commands have not
been demonstrated by this stationary check.

On the Pi with the full launch unarmed, a settled strict probe observed about
101 Hz wheel twist and 100 Hz valid motion feedback (802 valid, zero invalid in
8 s), plus about 51 Hz IMU and 10 Hz LiDAR. Lane detection subsequently became
valid for all 55 observations in another 8 s probe. Probe JSON is saved outside
the repository under `~/.local/state/uamc/rewrite-delivery/increment-03-evidence/car/t11-cadence/`.

The authority still refused readiness because the C1 scan failed the full-azimuth
geometry check. The observed scan has 720 bins from -179° to 180° in about
0.4993° increments, leaving a 1° seam. [The pinned RPLIDAR driver](https://github.com/Slamtec/rplidar_ros/blob/24cc9b6dea97e045bda1408eaa867ce730fd3fc3/src/rplidar_node.cpp#L479-L508)
fills 720 compensated slots from angular bins but labels the source span 0°–359°; it
also maps unpopulated zero-distance slots to infinity. Correcting metadata alone
would not establish which gaps were observed clear. The physical stopping
assessment requires a coverage model supported by the C1's actual scan, and this
remains open before a run.

Verification: 60 physical-launch Python tests, two focused authority Stop tests,
and `test-sim.sh quick` (Qualification and Basic) passed. The clean `test-ros.sh`
reported the already-known `route_reference_config_test` failure: reference
radius 0.411 m versus the T10 physical profile's 0.592 m. T11/T12 physical
driving and the final stopping-envelope checks remain open.

## C1 driver correction and remaining coverage (2026-12-13)

Driver patch `7cbadaf` corrects the angular endpoints and maps each actual
nonzero return to its nearest angular bin, preserving empty bins and invalid
zero-distance samples as NaN. The Pi built the patched pinned driver with
ccache. A stationary scan on the track contained 720 bins at 0.5° spacing:
446 finite returns, 274 NaNs and zero infinity readings. Of 60 bins within
±15° of the car's forward axis, 23 were unknown. The former reported
full-circle geometry error no longer occurs. The patch does not relax stopping
assessment checks.

The live assessment instead reported `Swept footprint extends outside scan
ranges`. The vendor driver reports `range_min` 0.15 m, while the scanner is
approximately 0.071 m behind the front bumper. Slamtec specifies the C1's
minimum distance as 0.05 m ([manufacturer specifications](https://www.slamtec.com/en/c1/spec));
the driver still reports 0.15 m pending near-range vehicle verification. An
offline call to the production assessment with this captured scan and the
physical straight-path geometry changed the result to `Invalid beam inside
swept footprint` when given 0.05 m. Thus changing the minimum alone does not
establish the missing coverage. The scan and the 0.15/0.08/0.05 m range checks
are saved outside the repo at
`~/.local/state/uamc/rewrite-delivery/increment-03-evidence/car/t11-c1-scan/`.
A direct device mode query reported Standard and DenseBoost at 5 kHz each; no
higher sample-rate mode was offered. T11 remains unarmed while the coverage
model is resolved.

The driver was built on the Pi; focused Pi setup and binning tests passed (23,
with two ShellCheck-dependent skips). The source patch also built against the
exact pinned driver on Jazzy. `test-ros.sh` and the simulation check are tracked
separately from this stationary hardware evidence.

With the car disarmed and the box placed about 40 cm ahead of the front bumper,
12 consecutive scans had a return 0.402–0.407 m ahead of the bumper in the
central 20 cm corridor. The live assessment still reported that the footprint
extends outside scan ranges. This confirms the sensor saw the box on the
straight during the stationary check. T11 driving and T12 remain open.

## Lane delivery during commissioning

Start was rejected after authority revoked the arm on a stale lane observation.
With the car stationary, all 95 lane messages in a 10 s sample reported paired
markings, but the largest gap plus delivery age was about 468 ms against the
350 ms freshness limit. In a separate 8 s sample, the camera published 118
camera-info messages with about 70 ms between capture stamps. Lane perception
published 88 observations with matching capture stamps. These samples locate
the timing problem after capture without distinguishing image delivery,
callback scheduling, and processing time.

The physical launch now asks for reliable camera image delivery with a
one-frame queue. It keeps the freshness limit at 350 ms. In commissioning
mode it also starts the recorder four seconds after the other nodes, which
resolved the missed camera subscriptions in a live restart. The Pi built the
camera change with ccache. The battery ran out before its lane timing could be
checked on the car.
