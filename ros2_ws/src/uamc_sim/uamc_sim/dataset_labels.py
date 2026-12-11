"""Labels of a rendered camera frame from the course index and the car's pose (T8c, D5).

The truth observer and the dataset generator ask the same question of the same data: which of the
simulator's drawn signs and signal heads does the camera see from the car's true pose? The scene's
`index` (the pose of every sign and head as the world writer drew it, see `course_world`) is the
only list of things; there is no second one. This module is pure (numpy only, no ROS and no
Gazebo): a pose in, labelled pixel boxes out, so it is unit-tested against hand-worked pinhole
numbers.

A sign is labelled on its FACE only (the 6 cm square, not the pole), a signal head over its whole
housing. A thing is labelled when its face looks at the camera (the truth observer's 75 degree
limit, measured from the lens), it lies ahead of the camera, at least `MIN_VISIBLE_FRACTION` of its box is inside the
image and the box is at least `MIN_BOX_PX` in both directions. Occlusion by other models is not
modelled (the scene is sparse; the README says so).
"""
from dataclasses import dataclass
import math
import random
from typing import Optional

import numpy as np

from uamc_sim.course_world import HOUSING_SIZE_M, SIGN_FACE_M, SIGN_FACE_Z_M
from uamc_sim.truth_config import DEFAULTS

MAX_VIEW_ANGLE_RAD = DEFAULTS['max_view_angle_rad']
MIN_BOX_PX = 8.0
MIN_VISIBLE_FRACTION = 0.7
AXLE_HEIGHT_M = 0.052   # base_link above the floor when the car is placed with set_pose
LIGHT_CLASS = 'traffic_light'


@dataclass(frozen=True)
class Label:
    object_id: str
    class_name: str
    box: tuple              # x1, y1, x2, y2 in image pixels, clipped to the image
    range_m: float          # from the base_link origin, in the ground plane (the observation node's range)
    bearing_rad: float      # atan2(left, ahead) from the base_link origin
    visible_fraction: float
    lamp_state: Optional[str] = None


class CameraView:
    """The camera as the labels need it: intrinsics (pinhole, the sim has no distortion) and the
    transform from `base_link` to the optical frame (x right, y down, z forward)."""

    def __init__(self, k, width, height, camera_from_body, camera_origin_in_body):
        self.k = np.asarray(k, dtype=float).reshape(3, 3)
        self.width = int(width)
        self.height = int(height)
        self.camera_from_body = np.asarray(camera_from_body, dtype=float).reshape(3, 3)
        self.camera_origin_in_body = np.asarray(camera_origin_in_body, dtype=float).reshape(3)

    @classmethod
    def from_transform(cls, k, width, height, rotation, translation):
        """From the TF `lookup_transform('camera_optical_frame', 'base_link')`: a point's optical
        coordinates are `rotation @ body + translation`."""
        rotation = np.asarray(rotation, dtype=float).reshape(3, 3)
        return cls(k, width, height, rotation, -rotation.T @ np.asarray(translation, dtype=float))

    def to_json(self):
        """Flat on purpose (no nested arrays): the offline evaluation reads it with OpenCV's
        FileStorage."""
        return {'fx': self.k[0, 0], 'fy': self.k[1, 1], 'cx': self.k[0, 2], 'cy': self.k[1, 2],
                'width': self.width, 'height': self.height,
                'camera_from_body': self.camera_from_body.reshape(9).tolist(),
                'camera_origin_in_body': self.camera_origin_in_body.tolist()}

    @classmethod
    def from_json(cls, data):
        k = [[data['fx'], 0, data['cx']], [0, data['fy'], data['cy']], [0, 0, 1]]
        return cls(k, data['width'], data['height'], data['camera_from_body'],
                   data['camera_origin_in_body'])

    def to_pixels(self, body_points):
        """Pixels of points given in base_link, or None if any is not in front of the camera."""
        out = []
        for point in body_points:
            cam = self.camera_from_body @ (np.asarray(point, dtype=float) - self.camera_origin_in_body)
            if cam[2] <= 0.05:
                return None
            out.append((self.k[0, 0] * cam[0] / cam[2] + self.k[0, 2],
                        self.k[1, 1] * cam[1] / cam[2] + self.k[1, 2]))
        return out


def _box_corners(x, y, yaw, half_depth, half_width, z0, z1):
    corners = []
    for u in (-half_depth, half_depth):
        for v in (-half_width, half_width):
            for z in (z0, z1):
                corners.append((x + u * math.cos(yaw) - v * math.sin(yaw),
                                y + u * math.sin(yaw) + v * math.cos(yaw), z))
    return corners


def faces_camera(thing, camera, pose):
    """Whether the thing's face looks at the camera's lens within the truth observer's limit.

    This is the one Python copy of the truth observer's rule (`faces_camera` in
    uamc_sim/src/truth_observer.cpp): the angle is measured from the lens position, not from
    `base_link`, and the limit itself is accepted (>=). Both tests pin the same numbers."""
    car_x, car_y, car_yaw = pose
    ox, oy = camera.camera_origin_in_body[0], camera.camera_origin_in_body[1]
    lens_x = car_x + ox * math.cos(car_yaw) - oy * math.sin(car_yaw)
    lens_y = car_y + ox * math.sin(car_yaw) + oy * math.cos(car_yaw)
    wx, wy = lens_x - thing['x'], lens_y - thing['y']
    length = math.hypot(wx, wy)
    if length < 1e-9:
        return True
    # The face's outward normal is the model's -x axis.
    return (-math.cos(thing['yaw']) * wx - math.sin(thing['yaw']) * wy) / length \
        >= math.cos(MAX_VIEW_ANGLE_RAD)


def _label_one(object_id, class_name, thing, corners_world, camera, pose, axle_height_m, lamp_state):
    car_x, car_y, car_yaw = pose
    if not faces_camera(thing, camera, pose):
        return None
    c, s = math.cos(car_yaw), math.sin(car_yaw)
    body = [(dx * c + dy * s, -dx * s + dy * c, z - axle_height_m)
            for dx, dy, z in ((x - car_x, y - car_y, z) for x, y, z in corners_world)]
    pixels = camera.to_pixels(body)
    if pixels is None:
        return None
    us, vs = [p[0] for p in pixels], [p[1] for p in pixels]
    full = (max(us) - min(us)) * (max(vs) - min(vs))
    x1, x2 = max(0.0, min(us)), min(float(camera.width), max(us))
    y1, y2 = max(0.0, min(vs)), min(float(camera.height), max(vs))
    if x2 - x1 < MIN_BOX_PX or y2 - y1 < MIN_BOX_PX or full <= 0:
        return None
    fraction = (x2 - x1) * (y2 - y1) / full
    if fraction < MIN_VISIBLE_FRACTION:
        return None
    dx, dy = thing['x'] - car_x, thing['y'] - car_y
    ahead, left = dx * c + dy * s, -dx * s + dy * c
    return Label(object_id, class_name, (x1, y1, x2, y2), math.hypot(ahead, left),
                 math.atan2(left, ahead), min(1.0, fraction), lamp_state)


def label_frame(index, camera, pose, lamp_state=None, axle_height_m=AXLE_HEIGHT_M):
    """The labels of everything in `index` (`signs` and `signals` as `course_world` writes them,
    plus any extra signs of the same shape) that the camera sees from `pose` = (x, y, yaw) of
    base_link. `lamp_state` is the state every signal head shows (red, yellow or green)."""
    labels = []
    for name, sign in index.get('signs', {}).items():
        corners = _box_corners(sign['x'], sign['y'], sign['yaw'], 0.001, SIGN_FACE_M / 2,
                               SIGN_FACE_Z_M - SIGN_FACE_M / 2, SIGN_FACE_Z_M + SIGN_FACE_M / 2)
        label = _label_one(name, sign['type'], sign, corners, camera, pose, axle_height_m, None)
        if label:
            labels.append(label)
    depth, width, height = HOUSING_SIZE_M
    for name, head in index.get('signals', {}).items():
        corners = _box_corners(head['x'], head['y'], head['yaw'], depth / 2, width / 2, 0.0, height)
        label = _label_one(name, LIGHT_CLASS, head, corners, camera, pose, axle_height_m, lamp_state)
        if label:
            labels.append(label)
    return labels


@dataclass(frozen=True)
class ViewConfig:
    """Where the car may stand relative to a thing (the plan's 0.5 to 2 m, a bearing and an
    approach angle: the car is rarely square to a sign)."""
    min_distance_m: float = 0.5
    max_distance_m: float = 2.0
    max_bearing_rad: float = 0.35     # where in the picture the thing sits
    max_incidence_rad: float = 0.5    # how far off the sign's normal the car stands


@dataclass(frozen=True)
class SampledView:
    pose: tuple            # x, y, yaw of base_link
    distance_m: float      # base_link origin to the thing
    bearing_rad: float     # atan2(left, ahead) of the thing from base_link
    incidence_rad: float


def sample_view(rng: random.Random, thing, config: ViewConfig = ViewConfig()) -> SampledView:
    """A car pose `distance` from `thing` that sees it at `bearing`, `incidence` off its normal."""
    distance = rng.uniform(config.min_distance_m, config.max_distance_m)
    bearing = rng.uniform(-config.max_bearing_rad, config.max_bearing_rad)
    incidence = rng.uniform(-config.max_incidence_rad, config.max_incidence_rad)
    toward = thing['yaw'] + incidence   # direction from the car to the thing
    x = thing['x'] - distance * math.cos(toward)
    y = thing['y'] - distance * math.sin(toward)
    return SampledView((x, y, toward - bearing), distance, bearing, incidence)
