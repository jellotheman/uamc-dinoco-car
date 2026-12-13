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
