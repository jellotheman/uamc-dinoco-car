"""lane_perception node with a distorted camera: a known ground lane maps to known pixels."""

from contextlib import contextmanager
import math
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import cv2
from geometry_msgs.msg import TransformStamped
import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage
from uamc_interfaces.msg import CourseFeatures, LandmarkEvent, LaneObservation, ObservationMeta

WIDTH, HEIGHT = 640, 480
K = np.array([[480.0, 0.0, 322.0], [0.0, 475.0, 238.0], [0.0, 0.0, 1.0]])
D = np.array([-0.28, 0.09, 0.0012, -0.0008, -0.012])
REAR_AXLE_HEIGHT = 0.042
CAMERA_XYZ = np.array([0.235, 0.0, 0.163])  # in base_link
PITCH = 0.30
LANE_HALF_SPACING = 0.185
PAINT_WIDTH = 0.03
LANE_OFFSET = 0.07
# REP 103 body-aligned camera axes (x forward, y left, z up) to the optical frame.
R_BODY_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


def camera_rotation():
    c, s = math.cos(PITCH), math.sin(PITCH)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]) @ R_BODY_OPTICAL


def render(distortion):
    """Two white lines on a dark floor, drawn through the true lens model."""
    rotation = camera_rotation()
    image = np.full((HEIGHT, WIDTH), 30, np.uint8)
    for centre in (LANE_OFFSET - LANE_HALF_SPACING, LANE_OFFSET + LANE_HALF_SPACING):
        for forward in np.arange(0.30, 1.40, 0.01):
            quad = np.array([
                [f, left, -REAR_AXLE_HEIGHT]
                for f, left in ((forward, centre - PAINT_WIDTH / 2),
                                (forward + 0.0105, centre - PAINT_WIDTH / 2),
                                (forward + 0.0105, centre + PAINT_WIDTH / 2),
                                (forward, centre + PAINT_WIDTH / 2))])
            camera = (quad - CAMERA_XYZ) @ rotation  # rotation.T applied to each row
            if np.any(camera[:, 2] < 0.05):
                continue
            pixels, _ = cv2.projectPoints(camera, np.zeros(3), np.zeros(3), K, distortion)
            cv2.fillConvexPoly(image, np.round(pixels.reshape(-1, 2) * 16).astype(np.int32),
                               255, cv2.LINE_8, 4)
    return image


def camera_info(stamp, distortion, model='plumb_bob'):
    info = CameraInfo()
    info.header.stamp = stamp
    info.header.frame_id = 'camera_optical_frame'
    info.width, info.height = WIDTH, HEIGHT
    info.distortion_model = model
    info.d = [float(v) for v in distortion]
    info.k = [float(v) for v in K.reshape(-1)]
    info.p = [float(v) for v in np.hstack([K, np.zeros((3, 1))]).reshape(-1)]
    info.r = [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0]
    return info


def static_transform():
    rotation = camera_rotation()
    rvec, _ = cv2.Rodrigues(rotation)
    angle = float(np.linalg.norm(rvec))
    axis = rvec.reshape(3) / angle if angle > 1e-12 else np.array([0.0, 0.0, 1.0])
    tf = TransformStamped()
    tf.header.frame_id = 'base_link'
    tf.child_frame_id = 'camera_optical_frame'
    tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = CAMERA_XYZ
    sine = math.sin(angle / 2.0)
    tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z = (
        float(axis[0] * sine), float(axis[1] * sine), float(axis[2] * sine))
    tf.transform.rotation.w = math.cos(angle / 2.0)
    return tf


def stop(proc):
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=2.0)


@contextmanager
def lane_perception(tmp_path, extra_args=()):
    env = dict(os.environ, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               ROS_LOG_DIR=str(tmp_path / 'ros_logs'))
    env.setdefault('ROS_DOMAIN_ID', '95')
    (tmp_path / 'ros_logs').mkdir()
    exe = Path(get_package_prefix('uamc_perception')) / 'lib/uamc_perception/lane_perception'
    assert exe.is_file(), f'Missing executable: {exe}'
    log = (tmp_path / 'lane_perception.log').open('w')
    proc = subprocess.Popen(
        [str(exe), '--ros-args', '-p', f'rear_axle_height:={REAR_AXLE_HEIGHT}', *extra_args],
        env=env, stdout=log, stderr=subprocess.STDOUT)
    os.environ['ROS_DOMAIN_ID'] = env['ROS_DOMAIN_ID']
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init()
    try:
        yield proc
    finally:
        rclpy.shutdown()
        stop(proc)
        log.close()


def observe(tmp_path, image, info_distortion, model='plumb_bob', wait_s=8.0):
    """Publish one fixed scene until /perception/lane answers; return the last observation."""
    with lane_perception(tmp_path):
        node = rclpy.create_node('lane_perception_test_feeder')
        static = node.create_publisher(
            TFMessage, '/tf_static',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        images = node.create_publisher(Image, '/camera/image_raw', qos_profile_sensor_data)
        infos = node.create_publisher(CameraInfo, '/camera/camera_info', qos_profile_sensor_data)
        seen = []
        node.create_subscription(LaneObservation, '/perception/lane', seen.append,
                                 qos_profile_sensor_data)
        message = Image()
        message.header.frame_id = 'camera_optical_frame'
        message.width, message.height = WIDTH, HEIGHT
        message.encoding, message.step = 'mono8', WIDTH
        message.data = image.tobytes()
        tf = static_transform()
        tf.header.stamp = node.get_clock().now().to_msg()
        static.publish(TFMessage(transforms=[tf]))
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        deadline = time.monotonic() + wait_s
        try:
            while time.monotonic() < deadline:
                stamp = node.get_clock().now().to_msg()
                message.header.stamp = stamp
                infos.publish(camera_info(stamp, info_distortion, model))
                images.publish(message)
                executor.spin_once(timeout_sec=0.1)
                # The first frames can precede the node's subscriptions and static TF.
                fresh = [s for s in seen if s.valid or 'Unsupported' in s.reason]
                if len(fresh) >= 2:
                    break
            return seen[-1] if seen else None
        finally:
            executor.shutdown()
            node.destroy_node()


def centre_error(observation):
    ys = [pose.pose.position.y for pose in observation.path.poses]
    return abs(float(np.mean(ys)) - LANE_OFFSET), observation.path.poses[0].pose.position.z


@pytest.mark.parametrize('distortion', [np.zeros(5), D], ids=['pinhole', 'plumb_bob'])
def test_known_ground_lane_is_recovered_through_the_lens_model(tmp_path, distortion):
    observation = observe(tmp_path, render(distortion), distortion)
    assert observation is not None and observation.valid, observation and observation.reason
    error, z = centre_error(observation)
    assert error < 0.012, f'lane centre off by {error:.4f} m'
    assert z == pytest.approx(-REAR_AXLE_HEIGHT)
    assert len(observation.path.poses) >= 9


def test_unsupported_distortion_model_is_refused_with_its_reason(tmp_path):
    observation = observe(tmp_path, render(D), D[:4], model='equidistant')
    assert observation is not None and not observation.valid
    assert 'Unsupported camera distortion' in observation.reason
    assert 'equidistant' in observation.reason


def render_marks(distortion, stop_forward=0.80):
    """The two lane lines and a white transverse bar (0.28 m wide, 0.06 m deep), as a BGR image."""
    rotation = camera_rotation()
    image = np.full((HEIGHT, WIDTH, 3), 30, np.uint8)

    def fill(forward_range, left_range, step=0.01):
        for forward in np.arange(forward_range[0], forward_range[1], step):
            quad = np.array([
                [f, left, -REAR_AXLE_HEIGHT]
                for f, left in ((forward, left_range[0]), (forward + step * 1.05, left_range[0]),
                                (forward + step * 1.05, left_range[1]), (forward, left_range[1]))])
            camera = (quad - CAMERA_XYZ) @ rotation
            if np.any(camera[:, 2] < 0.05):
                continue
            pixels, _ = cv2.projectPoints(camera, np.zeros(3), np.zeros(3), K, distortion)
            cv2.fillConvexPoly(image, np.round(pixels.reshape(-1, 2) * 16).astype(np.int32),
                               (240, 240, 240), cv2.LINE_8, 4)

    for centre in (-LANE_HALF_SPACING, LANE_HALF_SPACING):
        fill((0.30, 1.40), (centre - PAINT_WIDTH / 2, centre + PAINT_WIDTH / 2))
    fill((stop_forward, stop_forward + 0.06), (-0.14, 0.14), step=0.005)
    return image


def observe_marks(tmp_path, image, parameters, wait_s=10.0, wanted=3):
    """Publish one fixed colour scene until course features arrive; return what the node published."""
    arguments = [item for name, value in parameters.items() for item in ('-p', f'{name}:={value}')]
    with lane_perception(tmp_path, arguments):
        node = rclpy.create_node('lane_perception_marks_feeder')
        static = node.create_publisher(
            TFMessage, '/tf_static',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        images = node.create_publisher(Image, '/camera/image_raw', qos_profile_sensor_data)
        infos = node.create_publisher(CameraInfo, '/camera/camera_info', qos_profile_sensor_data)
        features, landmarks = [], []
        node.create_subscription(CourseFeatures, '/perception/course_features', features.append, 5)
        node.create_subscription(LandmarkEvent, '/perception/landmarks', landmarks.append, 20)
        message = Image()
        message.header.frame_id = 'camera_optical_frame'
        message.width, message.height = WIDTH, HEIGHT
        message.encoding, message.step = 'bgr8', WIDTH * 3
        message.data = image.tobytes()
        tf = static_transform()
        tf.header.stamp = node.get_clock().now().to_msg()
        static.publish(TFMessage(transforms=[tf]))
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        deadline = time.monotonic() + wait_s
        try:
            while time.monotonic() < deadline:
                stamp = node.get_clock().now().to_msg()
                message.header.stamp = stamp
                infos.publish(camera_info(stamp, np.zeros(5)))
                images.publish(message)
                executor.spin_once(timeout_sec=0.1)
                if len([f for f in features if f.valid]) >= wanted:
                    break
            executor.spin_once(timeout_sec=0.2)
            return [f for f in features if f.valid], landmarks
        finally:
            executor.shutdown()
            node.destroy_node()


MARK_PARAMETERS = {'observe_course_marks': 'true', 'course_mark_paint': 'white',
                   'publish_landmarks': 'true'}


def test_white_stop_line_is_reported_and_published_as_a_camera_landmark_event(tmp_path):
    features, landmarks = observe_marks(tmp_path, render_marks(np.zeros(5)), MARK_PARAMETERS, wanted=6)
    assert len(features) >= 4, 'too few valid course features'
    # White paint is confirmed over 3 of 5 frames: the first frame alone is not reported.
    assert not features[0].stop_line_observed
    assert all(f.stop_line_observed for f in features[-2:])
    assert features[-1].stop_line_distance_m == pytest.approx(0.80, abs=0.03)
    assert not features[-1].crosswalk_observed
    stops = [m for m in landmarks if m.kind == LandmarkEvent.KIND_STOP_LINE]
    assert stops, 'no stop-line landmark event'
    event = stops[-1]
    assert event.meta.source == ObservationMeta.SOURCE_CAMERA
    assert event.meta.source_id == 'lane_perception'
    assert event.ahead_valid and event.ahead_m == pytest.approx(0.80, abs=0.03)
    assert event.landmark_id == '', 'a session without a course names no overlay landmark'
    assert event.header.frame_id == 'base_link'


def test_course_marks_without_a_paint_refuse_to_start_instead_of_defaulting_to_colour(tmp_path):
    # T8f-a: the colour detector sees nothing on white paint, so there is no default paint.
    env = dict(os.environ, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_LOG_DIR=str(tmp_path))
    env.setdefault('ROS_DOMAIN_ID', '95')
    exe = Path(get_package_prefix('uamc_perception')) / 'lib/uamc_perception/lane_perception'
    done = subprocess.run(
        [str(exe), '--ros-args', '-p', 'observe_course_marks:=true'], env=env,
        capture_output=True, text=True, timeout=30, check=False)
    assert done.returncode != 0
    assert 'course_mark_paint' in done.stderr + done.stdout


def test_colour_mode_ignores_white_paint_and_publishes_no_landmark_events_by_default(tmp_path):
    parameters = {'observe_course_marks': 'true', 'course_mark_paint': 'colour'}
    features, landmarks = observe_marks(tmp_path, render_marks(np.zeros(5)), parameters)
    assert features and not any(f.stop_line_observed for f in features)
    assert landmarks == []


def test_landmark_events_are_opt_in_even_for_white_marks(tmp_path):
    parameters = {'observe_course_marks': 'true', 'course_mark_paint': 'white'}
    features, landmarks = observe_marks(tmp_path, render_marks(np.zeros(5)), parameters, wanted=6)
    assert features and features[-1].stop_line_observed
    assert landmarks == [], 'the truth observer owns /perception/landmarks unless this node is asked'
