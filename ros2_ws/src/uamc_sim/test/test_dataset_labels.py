"""Labels of a rendered frame from the course index and the car's pose (T8c).

Expected pixel values below are worked by hand from the pinhole model (focal length 343 px,
640 x 480, camera 0.23 m ahead of and 0.22 m above the rear axle, pitched down 0.30 rad), not by the
code under test.
"""
import math
import random

import numpy as np
import pytest

from uamc_sim import dataset_labels as dl

PITCH = 0.30


def sim_camera():
    c, s = math.cos(PITCH), math.sin(PITCH)
    body_from_camera = np.array([[0, -s, c], [-1, 0, 0], [0, -c, -s]], dtype=float)
    t = np.array([0.23, 0.0, 0.22])
    return dl.CameraView(
        k=np.array([[343.0, 0, 320.0], [0, 343.0, 240.0], [0, 0, 1.0]]), width=640, height=480,
        camera_from_body=body_from_camera.T, camera_origin_in_body=t)


def scene(yaw=0.0):
    return {'signs': {'s1': {'type': 'stop', 'x': 5.0, 'y': 2.0, 'yaw': yaw}},
            'signals': {'h1': {'x': 5.0, 'y': 2.0, 'yaw': yaw}}}


def car_before(thing_x, thing_y, yaw, distance, lateral=0.0):
    """Car pose `distance` metres before the thing along its heading, `lateral` m to its left."""
    nx, ny = -math.sin(yaw), math.cos(yaw)
    return (thing_x - distance * math.cos(yaw) + lateral * nx,
            thing_y - distance * math.sin(yaw) + lateral * ny, yaw)


def labels_for(index, camera, pose, lamp_state=None):
    # The hand-worked camera above puts the optical centre 0.22 m above the floor, so the
    # axle height is 0 here (the real camera's transform is relative to the axle).
    return dl.label_frame(index, camera, pose, lamp_state=lamp_state, axle_height_m=0.0)


def only_sign():
    index = scene()
    index['signals'] = {}
    return index


def test_sign_box_is_the_face_only_not_the_pole():
    x, y, yaw = car_before(5.0, 2.0, 0.0, 1.0)
    labels = labels_for(only_sign(), sim_camera(), (x, y, yaw))
    assert [l.class_name for l in labels] == ['stop']
    box = labels[0].box
    # Face 0.77 m ahead of the lens, 0.145 to 0.205 m up (the organiser's mounting, T8g): rows 141.2
    # (top) and 169.4 (bottom) once the 0.30 rad tilt is worked through, so 28.3 px tall; 27.5 px wide
    # (343 * 0.06 / 0.7489, the depth of the face's centre).
    assert box[2] - box[0] == pytest.approx(27.5, abs=0.7)
    assert box[3] - box[1] == pytest.approx(28.3, abs=0.7)
    assert (box[1] + box[3]) / 2 == pytest.approx(155.3, abs=0.7)
    assert (box[0] + box[2]) / 2 == pytest.approx(320.0, abs=0.5)
    # With the pole (0.20 m down to the floor) the box would be about 90 px tall.
    assert labels[0].range_m == pytest.approx(1.0, abs=1e-6)
    assert labels[0].bearing_rad == pytest.approx(0.0, abs=1e-6)


def test_range_and_bearing_are_polar_about_the_rear_axle_like_the_observation_node():
    x, y, yaw = car_before(5.0, 2.0, 0.0, 1.0, lateral=-0.3)   # car 0.3 m to the right of the line
    label = labels_for(only_sign(), sim_camera(), (x, y, yaw))[0]
    assert label.range_m == pytest.approx(math.hypot(1.0, 0.3))
    assert label.bearing_rad == pytest.approx(math.atan2(0.3, 1.0))  # thing is to the left: positive


def test_a_sign_seen_from_behind_is_not_labelled():
    # The car drives the same way the sign points: it sees the sign's back, which has no face.
    x, y, yaw = 5.0 - 1.0, 2.0, math.pi
    assert labels_for(only_sign(), sim_camera(), (x, y, yaw)) == []


def test_a_sign_behind_the_car_or_too_far_to_resolve_is_not_labelled():
    assert labels_for(only_sign(), sim_camera(), (5.0 + 1.0, 2.0, 0.0)) == []
    far = car_before(5.0, 2.0, 0.0, 3.5)
    assert labels_for(only_sign(), sim_camera(), far) == []   # about 8 px: below MIN_BOX_PX


def test_a_box_mostly_out_of_the_image_is_not_labelled():
    # 0.55 m to the left at 0.6 m: the face centre is far outside the 86 degree field of view.
    pose = car_before(5.0, 2.0, 0.0, 0.6, lateral=-0.55)
    assert labels_for(only_sign(), sim_camera(), pose) == []


def test_housing_is_labelled_over_its_whole_height_and_carries_the_lamp_state():
    index = {'signs': {}, 'signals': scene()['signals']}
    pose = car_before(5.0, 2.0, 0.0, 1.0)
    label = labels_for(index, sim_camera(), pose, lamp_state='green')[0]
    assert label.class_name == 'traffic_light'
    assert label.lamp_state == 'green'
    # 24 cm tall housing from the floor, about 1.0 m ahead: roughly 24 / 6 times the face's height.
    assert 90 < label.box[3] - label.box[1] < 125
    assert labels_for(only_sign(), sim_camera(), pose)[0].lamp_state is None


def test_views_sampled_for_a_thing_label_it_at_the_sampled_distance_and_bearing():
    rng = random.Random(7)
    thing = {'type': 'stop', 'x': 5.0, 'y': 2.0, 'yaw': 0.4}
    cfg = dl.ViewConfig()
    seen = 0
    for _ in range(200):
        view = dl.sample_view(rng, thing, cfg)
        assert cfg.min_distance_m <= view.distance_m <= cfg.max_distance_m
        labels = labels_for({'signs': {'s': thing}, 'signals': {}}, sim_camera(), view.pose)
        if labels:
            seen += 1
            assert labels[0].range_m == pytest.approx(view.distance_m, abs=1e-6)
            assert labels[0].bearing_rad == pytest.approx(view.bearing_rad, abs=1e-6)
    assert seen > 120   # most sampled views have the sign in the picture


def test_sampling_is_reproducible_from_the_seed():
    thing = {'x': 1.0, 'y': 1.0, 'yaw': 0.0}
    a = dl.sample_view(random.Random(3), thing, dl.ViewConfig())
    b = dl.sample_view(random.Random(3), thing, dl.ViewConfig())
    assert a == b


def test_camera_view_round_trips_through_json():
    camera = sim_camera()
    again = dl.CameraView.from_json(camera.to_json())
    assert np.allclose(again.k, camera.k) and (again.width, again.height) == (640, 480)
    assert all(isinstance(v, (int, float)) for v in again.to_json()['camera_from_body'])  # flat
    assert np.allclose(again.camera_from_body, camera.camera_from_body)
    assert np.allclose(again.camera_origin_in_body, camera.camera_origin_in_body)


def test_a_camera_built_from_the_tf_transform_matches_the_origin_form():
    camera = sim_camera()
    translation = -camera.camera_from_body @ camera.camera_origin_in_body
    again = dl.CameraView.from_transform(camera.k, 640, 480, camera.camera_from_body, translation)
    assert np.allclose(again.camera_origin_in_body, camera.camera_origin_in_body)


# Stage B review S7: the facing rule is the truth observer's (measured from the lens, limit accepted).
# The same cases are pinned in test_truth_observer.cpp (FacingTheCameraIsMeasuredFromTheLens).
def _lens_at_angle(degrees, distance=2.0):
    """A car (yaw 0) whose lens is `distance` from a thing at the origin, `degrees` off its normal."""
    a = math.radians(degrees)
    lens = (-distance * math.cos(a), distance * math.sin(a))
    return (lens[0] - 0.23, lens[1], 0.0)   # the camera is 0.23 m ahead of base_link


def test_facing_is_measured_from_the_lens_like_the_truth_observer():
    thing = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
    camera = sim_camera()
    assert dl.faces_camera(thing, camera, _lens_at_angle(74.5))
    assert not dl.faces_camera(thing, camera, _lens_at_angle(75.5)), \
        'base_link is inside the limit here but the lens is outside it'
    assert dl.faces_camera(thing, camera, _lens_at_angle(0.0))
    assert not dl.faces_camera(thing, camera, _lens_at_angle(120.0))
    # The limit itself is accepted (>=), as in the C++ rule.
    assert dl.faces_camera(thing, camera, _lens_at_angle(math.degrees(dl.MAX_VIEW_ANGLE_RAD) - 1e-9))
