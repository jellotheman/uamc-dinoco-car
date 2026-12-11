# Practice perception

## Basic course observations

The labeled Basic practice scene enables two additional observations in the
existing perception nodes. Lane perception classifies blue stop, green
crosswalk and magenta finish paint in color images. It uses the same
calibrated ground projection and acquisition-time transform as lane
perception. A fit to a transverse edge reports forward and lateral metres
and road heading in the image-time `base_link`. A valid view can contain no
course mark. Use its observed flags before using the corresponding geometry.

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
