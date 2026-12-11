# Practice perception

## Basic course observations

The labeled Basic practice scene enables two additional observations in the
existing perception nodes. Lane perception classifies blue stop, green
crosswalk and magenta finish paint in color images. It uses the same
calibrated ground projection and acquisition-time transform as lane
perception. A fit to a transverse edge reports forward and lateral metres
and road heading in the image-time `base_link`. A valid view can contain no
course mark. Use its observed flags before using the corresponding geometry.

### White stop lines and crosswalks (T7, D6)

Lane perception's `course_mark_paint` parameter selects the paint of the stop line
and the crosswalk: `colour` (default) is the rehearsal paint above, `white` is the
competition paint. Both fill the same `CourseMarkings` (`observe_course_markings`, one
output struct and one `/perception/course_features` message); the paint is a second
implementation behind it, chosen per run, so Qualification, the old Basic and old
recordings are unchanged. Sim and replay evidence only, until C3 captures real paint.

The white detector samples the same ground grid (1 cm, through the shared
`GroundProjection` and camera model, forward 0.40 to 1.50 m) and treats a ground sample
as white when every channel is at least `lane_min_brightness` (145) and the channels
differ by at most 50. A row is *wide* when its white, ignoring runs under 5 cm (lane
lines, a dashed centre line), reaches across 75 % of the 0.35 m lane (and not more than
0.34 m) and is at least 20 % of its extent, so a doll standing on a crosswalk still
leaves its stripes readable. Consecutive wide rows form a band 2 to 10 cm deep.
- **Stop line:** a band with no other chunky white within 4 to 15 cm either side and
  whose far side is in view; a lone bar near the far limit is left undecided, since the
  next stripe of a crosswalk could be just beyond it. A stop line is reported down to
  0.41 m, like the colour mark.
- **Crosswalk:** two or more bands, 2 to 12 cm apart, with pitches within a factor 1.4
  (the real crosswalk's 3 cm stripes and 4 cm gaps are inside this; C3 checks the range
  at which they resolve).
- **Edge:** the near edge of the band, fitted as for colour marks (forward, lateral,
  heading); glare blobs, which are round, fail the straight-edge fit.
- **Finish:** still the magenta colour mark in both paints, because the organiser's
  finish marking is not known.

`publish_landmarks` (default false, needs `observe_course_marks`) also publishes one
`LandmarkEvent` per observed mark on `/perception/landmarks`, `source = camera`,
`source_id = lane_perception`, geometry in the image's `base_link`
(`landmark_events`, `landmark_events.hpp`). Off by default because in a course session
the truth observer already feeds the matcher; the white Basic variant turns it on. A
mark is bound to an overlay landmark ID by `LandmarkBinder` (built from the
`uamc_course` snapshot and the planned route) when `graph_file`, `overlay_file`,
`route_start_id`, `route_via` and `route_to` are given and the matcher's
`/localization/route_progress` is fresh: the landmark of that kind nearest to
`route_s + ahead_m` within 0.75 m. Basic has no course, so its events carry an empty
landmark ID ("could not be associated", which the matcher ignores). Wiring a course
session to camera events (and the full-width bars and longitudinal zebra of the course
scene, which this detector does not read) is T12's.

Stopping assessment associates the observed stop and crosswalk edges with
the selected practice region depths and width. It checks the entire region
against actual scan rays. It emits at most one result per original scan and
requires the original image and scan stamps to differ by at most 0.10 s in
the labeled scene. The query adds localization padding and bounds planar
translation and yaw across the actual source skew with the vehicle profile's
speed, wheelbase and steering limits. Live transport and rendered camera
behavior need practice verification. The result retains both stamps. An
unseen mark or an inadequately covered region yields Unknown. Consumers
check both original source ages and advancement independently.

See [practice interfaces](../uamc_interfaces/README.md) for message bindings and
[Basic scene geometry](../uamc_sim/README.md#basic-practice-scene) for dimensions.


## Camera model

Lane perception reads `/camera/camera_info` and projects ground points into the
image as captured; it never rectifies a frame. With every `D` entry zero (the
simulator) it is a pinhole camera taken from `P`, as before. With a non-zero
`D` it uses `K` and projects through the distortion model, the same model as
`cv::projectPoints`: `plumb_bob` with 4 or 5 coefficients, or
`rational_polynomial` with 8. Any other model or size is refused, and the lane
observation says why ("Unsupported camera distortion: ..."). The frame id,
image size, stamp skew and acquisition-time transform checks are unchanged. The
course-mark observations share the projection, so they use the same model.

Lane perception projects paired camera paint into a body-relative path.
The [practice launch](../uamc_bringup/README.md) starts lane perception and
stopping assessment. Isolated replay can also recompute the lane observation.

Stopping assessment uses the scan frame at acquisition, the same footprint
and wheelbase as the simulator profile, and the exact requested steering.
The assessment reports swept contact distance separately from nearest
footprint clearance. It checks the newly swept front and flanks, including
the rear-corner sweep during a turn. Invalid, occluded or insufficient
coverage yields unknown. The horizontal 360-degree simulation scan assumes
an obstacle intersects the scan plane and uses positive infinity for an
observed clear ray. Full physical coverage and obstacle observability remain
commissioning checks. The [ROS-free assessment library](../uamc_assessment/README.md)
computes swept geometry. The stopping node owns scan and request freshness,
TF lookup at acquisition time, and assessment provenance.

The shared sample header applies ROS time to source age and steady time to
source advancement. The stopping node, mission and authority each apply it
to their own inputs. See the [interface control document](../../../docs/design/interface-control.md#shared-conventions).

## Stopping assessment sources

`stopping_assessment` answers a `/drive/request` whose `source` is a reference source
the `task` parameter's definition ([`uamc_task`](../uamc_task/README.md)) declares,
not only `lane_tracker`.
