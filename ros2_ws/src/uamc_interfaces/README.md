# Practice interfaces

The Basic observation bindings use two separate recorded streams.

| Topic | Message | Time and validity |
| --- | --- | --- |
| `/perception/course_features` | `CourseFeatures` | Header identifies the original color image. A valid ground view reports explicit observed flags for the stop, crosswalk and finish edges. Distances are forward from the rear axle in the acquisition-time body frame. |
| `/perception/zones` | `ZoneObservation` | Header identifies the original scan; `meta.inputs` holds the paired camera image, then the scan. One `ZoneState` per conflict area whose mark the camera saw (the session's `course_intersection_zone_id`, `course_crosswalk_zone_id`); an area not observed is absent. Coverage may be Unknown. Only observed Clear resolves the area; consumers also check both original sources for freshness. Before T8f-c this was `CrossingOccupancy` on `/perception/crossing_occupancy` (archived, still read for old recordings). |


See the [interface control document](../../../docs/design/interface-control.md)
for authority and provenance. The practice action UUID becomes the run ID.
The current authority revision is an Arm and Reset precondition. Stop targets
the current authority session and can revoke any arm within that session.
Registration reserves the arm and proposed run. The first fresh intent
activates the reservation. Completion binds to the active arm and run. Command, lane and scan
stamps identify distinct source samples. All transport is local to the
selected ROS session. These bindings do not enable physical output.

## S7 wire declarations

S7 adds `RunIdentity`, stamp-only `SourceRef`, `AuthorityReply` and
seven versioned messages: `AuthorityStatusV2`, `AuthorizedDriveV2`,
`DriveIntentV2`, `DriveRequestV2`, `StoppingAssessmentV2`,
`MissionStatusV2` and `BasicStateV2`. The named source reference identifies
its input by use site. The existing message, service and action definitions
remain available unchanged for historical recordings.

The typed authority services and endpoint bindings are specified in the
[S7 ICD binding](../../../docs/design/interface-control.md#s7-authority-and-provenance-binding).
These declarations alone do not migrate the runtime or establish replay
compatibility. The existing `ChangeAuthority` endpoint is deprecated for the
migration; its schema remains available for archived service events.

## Increment 3 interface set

Declared by T3a (`98cb3f9`); the existing messages are unchanged. Publishers
today: mission publishes `TaskState` (`/mission/task_state`) and `DecisionRecord`
(`/mission/decision_record`) for Qualification and Basic; the course matcher
publishes `RouteProgress` (`/localization/route_progress`); the sim-only truth
observer publishes the observations and `LandmarkEvent` on `/perception/*` and
its own `RouteProgress` on `/sim/route_truth`. Detectors (T7, T8) are not built.
Rebuild cost: a change here rebuilds every package that depends on it, so an
edit costs a near-full incremental build (see the
[testing guide](../../../docs/guides/testing.md#changing-uamc_interfaces)). Edge, landmark, movement, signal, bay and zone
fields hold the stable string IDs of the course overlay. See the
[ICD binding](../../../docs/design/interface-control.md#increment-3-interface-set-t3a).

| Message | Purpose |
| --- | --- |
| `TaskState` (with `NamedSourceRef`) | Generic task state that replaced `BasicStateV2` in T3b (`BasicStateV2` now only decodes archived recordings): `task_id`, `handler`, `phase` and `phase_id`, `state` (Travel, Hold, Finish, Fault), `hold`, `epoch` (never decreases) with `epoch_since` (today's `reference_since`), `progress_m`, route edge and `s`, `reverse_allowed`, `finish_status`, named `sources` (Basic camera and scan), `evidence_coverage` (Basic bypass coverage), `reason`. The task definition (required inputs, finish rule, start pose, handlers) is configuration, not a message. |
| `RouteProgress` | Edge, `s` along the edge and `route_s_m` along the whole route, `d`, heading error, `status` (uninitialised, acquiring, localised, dead reckoning, lost), correction age and size, snaps accepted and rejected. |
| `LandmarkEvent` | Overlay landmark seen or crossed: kind, body-relative `ahead_m`, optional along-route `s`, variance, confidence. |
| `ObservationMeta` | Source (`SOURCE_CAMERA`, `LIDAR`, `WIFI`, `TRUTH`, `FUSED`), producer, input `SourceRef`s, validity. Used by every observation, so truth and camera publishers differ only in this field. |
| `SignalObservation` (`SignalState`) | Red, yellow, green or unknown per controlled movement. |
| `SignObservation` (`SignInstance`) | Voted signs with class, matched landmark and optional range. |
| `BayObservation` (`BayState`) | Free, occupied or unknown per bay, with optional relative pose. |
| `ZoneObservation` (`ZoneState`) | Clear, occupied or unknown per conflict area: an overlay zone (ring yield, junction exit), a crosswalk, or the Basic intersection and crosswalk (the one conflict-area message, T8f-c). |
| `ObjectObservation` (`ObjectInstance`) | Car, pedestrian or obstacle with pose and optional velocity. |
| `DecisionRecord` (`HandlerProposal`) | One record per tick: every handler's proposal and the chosen cap, hold and path owner. |

`gtest test_increment3_messages` pins the constants and defaults.

## Physical sensor topics

| Topic | Message | Time and validity |
| --- | --- | --- |
| `/wheel/encoder` | `WheelEncoder` | Published by `sensor_bridge` for every wheel frame it can stamp. The header stamp is the ESP32 sample time mapped onto ROS time. `state` is a `uint8` with `STATE_ERROR`, `STATE_MISSING_MAGNET`, `STATE_BASELINE` and `STATE_VALID` constants. Each optional value (`magnet_status`, `raw_counts`, `delta_counts`, `shaft_rad_s`) has its own `*_valid` flag and is 0 when the flag is false. `rate_valid` is false when no continuous speed exists, which means unknown, not standstill. Sequence gaps are in `/diagnostics`, not in the message. |

The bridge's other topics use standard messages (`/imu/data_raw`,
`/wheel/twist`, `/diagnostics`); see the
[Physical sensor bridge](../uamc_bringup/README.md#physical-sensor-bridge).
