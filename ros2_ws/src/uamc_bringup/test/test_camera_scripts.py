"""The camera_capture, camera_intrinsics and camera_mount command-line tools."""

import json
import os
from pathlib import Path
import subprocess
import sys
import time

import cv2
import numpy as np
import pytest

from camera_synthetic import Camera
from test_camera_tools import (
    CAMERA_RPY, CAMERA_POSITION, D_TRUE, K_TRUE, REAR_AXLE_HEIGHT, VIEWS, photo, view_of_board)
from uamc_bringup.camera_calibration import read_camera_info

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'


def run(script, *args, **kwargs):
    return subprocess.run([sys.executable, str(SCRIPTS / script), *map(str, args)],
                          capture_output=True, text=True, timeout=120, **kwargs)


@pytest.fixture(scope='module')
def camera():
    return Camera(640, 480, **K_TRUE, distortion=D_TRUE)


@pytest.fixture(scope='module')
def calibrated(camera, tmp_path_factory):
    directory = tmp_path_factory.mktemp('calibration')
    for index, (distance, tilt_x, tilt_y, spin, shift) in enumerate(VIEWS):
        rotation, translation = view_of_board(distance, tilt_x, tilt_y, spin, shift)
        cv2.imwrite(str(directory / f'view-{index:02d}.png'), camera.render(rotation, translation))
    result = run('camera_intrinsics', directory, '--debug-dir', directory / 'debug')
    assert result.returncode == 0, result.stdout + result.stderr
    return directory, result


def test_intrinsics_tool_writes_a_loadable_calibration_and_report(calibrated):
    directory, result = calibrated
    info = read_camera_info(directory / 'camera_calibration.yaml')
    assert info['camera_name'] == 'uamc_camera' and (info['width'], info['height']) == (640, 480)
    assert info['k'][0] == pytest.approx(K_TRUE['fx'], rel=0.01)
    report = json.loads((directory / 'camera_calibration.json').read_text())
    assert report['accepted'] and report['rms_px'] < 0.5
    assert {'views_used', 'rms_px', 'fx', 'fy', 'cx', 'cy', 'distortion'} <= report.keys()
    assert all('rms_px' in view for view in report['views_used'])
    assert 'ACCEPTED' in result.stdout and 'RMS reprojection error' in result.stdout
    assert len(list((directory / 'debug').glob('*.png'))) >= 12


def test_intrinsics_tool_refuses_a_run_with_too_few_views(calibrated, tmp_path):
    directory, _ = calibrated
    for path in sorted(directory.glob('view-*.png'))[:6]:
        (tmp_path / path.name).write_bytes(path.read_bytes())
    result = run('camera_intrinsics', tmp_path)
    assert result.returncode == 1
    assert 'REJECTED' in result.stdout and 'need at least 10' in result.stdout
    assert not (tmp_path / 'camera_calibration.yaml').exists()
    assert not json.loads((tmp_path / 'camera_calibration.json').read_text())['accepted']


def test_intrinsics_tool_reports_a_missing_directory(tmp_path):
    result = run('camera_intrinsics', tmp_path / 'nothing')
    assert result.returncode == 2 and 'not a directory' in result.stderr


def test_mount_tool_prints_the_pose_and_profile_values(calibrated, camera, tmp_path):
    directory, _ = calibrated
    image = tmp_path / 'floor.png'
    cv2.imwrite(str(image), photo(camera, 'upright', 0.55, 0.02))
    result = run('camera_mount', image, '--intrinsics', directory / 'camera_calibration.yaml',
                 '--near-edge-x', 0.55, '--center-y', 0.02, '--report', tmp_path / 'mount.json',
                 '--debug-image', tmp_path / 'debug.png')
    assert result.returncode == 0, result.stdout + result.stderr
    report = json.loads((tmp_path / 'mount.json').read_text())
    # The camera is calibrated by the previous tool, so its few-pixel intrinsics error shows here.
    assert report['camera_in_base_link'] == pytest.approx(list(CAMERA_POSITION), abs=0.012)
    assert report['pitch_down_deg'] == pytest.approx(np.degrees(CAMERA_RPY[1]), abs=0.6)
    assert 'mounts.camera_link' in result.stdout and 'xyz: [' in result.stdout
    assert 'Against the hand estimates' in result.stdout
    assert (tmp_path / 'debug.png').exists()
    assert report['inputs']['rear_axle_height_m'] == REAR_AXLE_HEIGHT
    assert all(row['consistent'] for row in report['comparison'])


def test_mount_tool_failures_are_reported_not_raised(calibrated, camera, tmp_path):
    directory, _ = calibrated
    intrinsics = directory / 'camera_calibration.yaml'
    flat = tmp_path / 'blank.png'
    cv2.imwrite(str(flat), np.full((480, 640), 100, np.uint8))
    for image, extra, message in (
            (flat, [], 'were not found'),
            (tmp_path / 'absent.png', [], 'not a readable image')):
        result = run('camera_mount', image, '--intrinsics', intrinsics, '--near-edge-x', 0.55, *extra)
        assert result.returncode == 1 and message in result.stderr, result.stderr
    small = tmp_path / 'small.png'
    cv2.imwrite(str(small), np.zeros((240, 320), np.uint8))
    result = run('camera_mount', small, '--intrinsics', intrinsics, '--near-edge-x', 0.55)
    assert result.returncode == 1 and 'intrinsics are for 640x480' in result.stderr
    result = run('camera_mount', flat, '--intrinsics', tmp_path / 'none.yaml', '--near-edge-x', 0.5)
    assert result.returncode == 1 and 'none.yaml' in result.stderr
    # The board is on the floor ahead of the car; telling the tool it lies across the other
    # way cannot give a camera that looks forward.
    image = tmp_path / 'floor.png'
    cv2.imwrite(str(image), photo(camera, 'upright', 0.55, 0.0))
    result = run('camera_mount', image, '--intrinsics', intrinsics, '--near-edge-x', 0.55,
                 '--six-square-side', 'along')
    assert result.returncode == 1 and 'no physically valid camera pose' in result.stderr


# ---------------------------------------------------------------- camera_capture (needs ROS)

def publish_scene(tmp_path, camera, run_capture, seconds=12.0):
    """Publish a board image and its camera_info while ``run_capture`` drives the tool."""
    import rclpy
    from sensor_msgs.msg import CameraInfo, Image
    from rclpy.qos import qos_profile_sensor_data

    os.environ['ROS_DOMAIN_ID'] = os.environ.get('ROS_DOMAIN_ID', '96')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init()
    node = rclpy.create_node('camera_capture_test_feeder')
    images = node.create_publisher(Image, '/camera/image_raw', qos_profile_sensor_data)
    infos = node.create_publisher(CameraInfo, '/camera/camera_info', qos_profile_sensor_data)
    board = cv2.cvtColor(photo(camera, 'upright', 0.50, 0.0), cv2.COLOR_GRAY2RGB)
    try:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            stamp = node.get_clock().now().to_msg()
            message = Image()
            message.header.stamp, message.header.frame_id = stamp, 'camera_optical_frame'
            message.height, message.width, message.encoding = 480, 640, 'rgb8'
            message.step, message.data = 640 * 3, board.tobytes()
            info = CameraInfo()
            info.header = message.header
            info.width, info.height, info.distortion_model = 640, 480, 'plumb_bob'
            info.d = [float(v) for v in D_TRUE]
            info.k = [float(v) for v in camera.k.reshape(-1)]
            images.publish(message)
            infos.publish(info)
            rclpy.spin_once(node, timeout_sec=0.05)
            if run_capture():
                return
        raise AssertionError('camera_capture did not finish in time')
    finally:
        node.destroy_node()
        rclpy.shutdown()


def capture_environment():
    env = dict(os.environ)
    env.setdefault('ROS_DOMAIN_ID', '96')
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    return env


def test_capture_saves_frames_periodically_with_camera_info(camera, tmp_path):
    out = tmp_path / 'frames'
    proc = subprocess.Popen(
        [sys.executable, str(SCRIPTS / 'camera_capture'), '--output', str(out), '--every', '0.4',
         '--count', '3'], env=capture_environment(), stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        publish_scene(tmp_path, camera, lambda: proc.poll() is not None)
        output = proc.communicate(timeout=10)[0]
    finally:
        if proc.poll() is None:
            proc.kill()
    assert proc.returncode == 0, output
    assert sorted(p.name for p in out.glob('*.png')) == [
        'frame-0000.png', 'frame-0001.png', 'frame-0002.png']
    assert output.count('board found') == 3
    log = json.loads((out / 'capture.json').read_text())
    assert log['image_size'] == [640, 480]
    assert log['camera_info']['distortion_model'] == 'plumb_bob'
    assert log['camera_info']['d'] == pytest.approx(D_TRUE)
    assert log['camera_info']['frame_id'] == 'camera_optical_frame'
    assert all(frame['board_found'] for frame in log['frames'])
    image = cv2.imread(str(out / 'frame-0000.png'))
    assert image.shape == (480, 640, 3)


def test_capture_saves_a_frame_on_each_enter(camera, tmp_path):
    out = tmp_path / 'frames'
    proc = subprocess.Popen(
        [sys.executable, str(SCRIPTS / 'camera_capture'), '--output', str(out), '--count', '2'],
        env=capture_environment(), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT, text=True)
    state = {'last_sent': 0.0}

    def drive():
        if proc.poll() is not None:
            return True
        # One Enter every 0.7 s: those before the camera delivers an image save nothing, and
        # --count 2 ends the tool after the second saved frame.
        if time.monotonic() - state['last_sent'] > 0.7:
            try:
                proc.stdin.write('\n')
                proc.stdin.flush()
            except BrokenPipeError:
                return True
            state['last_sent'] = time.monotonic()
        return False

    try:
        publish_scene(tmp_path, camera, drive)
        output = proc.communicate(timeout=10)[0]
    finally:
        if proc.poll() is None:
            proc.kill()
    assert proc.returncode == 0, output
    assert len(list(out.glob('frame-*.png'))) == 2
    assert 'saved frame-0001.png' in output


def test_capture_without_a_camera_saves_nothing_and_says_so(tmp_path):
    env = capture_environment()  # a domain nobody publishes the camera on
    proc = subprocess.Popen(
        [sys.executable, str(SCRIPTS / 'camera_capture'), '--output', str(tmp_path / 'f'),
         '--every', '0.2'], env=env, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT, text=True)
    time.sleep(2.0)
    proc.send_signal(2)   # Ctrl-C
    output = proc.communicate(timeout=10)[0]
    assert proc.returncode == 1
    assert 'no image received yet' in output and '0 frames saved' in output
    assert not list((tmp_path / 'f').glob('*.png'))
