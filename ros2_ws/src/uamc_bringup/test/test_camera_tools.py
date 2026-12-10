"""Offline camera calibration maths on boards rendered from a known camera."""

import math
from pathlib import Path

import cv2
import numpy as np
import pytest

from camera_synthetic import Camera, board_on_floor_to_camera, rotation_xyz, view_of_board
from uamc_bringup import camera_tools as tools

K_TRUE = dict(fx=470.0, fy=468.0, cx=322.0, cy=238.0)
D_TRUE = [-0.27, 0.075, 0.0012, -0.0006, 0.0]
R_BODY_OPTICAL = tools.R_BODY_OPTICAL
REAR_AXLE_HEIGHT = 0.042


@pytest.fixture(scope='module')
def camera():
    return Camera(640, 480, **K_TRUE, distortion=D_TRUE)


# (distance, tilt_x, tilt_y, spin, shift): spread over the frame, tilted in several directions.
VIEWS = [
    (0.55, 0.0, 0.0, 0.0, (0.0, 0.0)),
    (0.50, 0.45, 0.0, 0.1, (0.0, 0.0)),
    (0.50, -0.45, 0.1, -0.1, (0.0, 0.0)),
    (0.50, 0.0, 0.5, 0.0, (0.0, 0.0)),
    (0.50, 0.1, -0.5, 0.2, (0.0, 0.0)),
    (0.60, 0.3, 0.3, 0.8, (-0.12, -0.08)),
    (0.60, -0.3, 0.3, -0.7, (0.12, -0.08)),
    (0.60, 0.3, -0.3, 1.6, (-0.12, 0.08)),
    (0.60, -0.3, -0.3, 3.0, (0.12, 0.08)),
    (0.45, 0.2, 0.2, 0.3, (0.0, 0.1)),
    (0.70, 0.4, -0.2, -0.3, (-0.1, 0.0)),
    (0.70, -0.4, 0.2, 0.4, (0.1, 0.0)),
    (0.55, 0.0, 0.35, 1.2, (0.05, -0.1)),
    (0.55, 0.35, 0.0, -1.2, (-0.05, 0.1)),
]


@pytest.fixture(scope='module')
def board_images(camera, tmp_path_factory):
    directory = tmp_path_factory.mktemp('board_images')
    for index, (distance, tilt_x, tilt_y, spin, shift) in enumerate(VIEWS):
        rotation, translation = view_of_board(distance, tilt_x, tilt_y, spin, shift)
        cv2.imwrite(str(directory / f'view-{index:02d}.png'), camera.render(rotation, translation))
    return directory


def test_synthetic_views_are_detected(board_images):
    found = [tools.find_board(cv2.imread(str(p))) is not None for p in tools.list_images(board_images)]
    assert sum(found) >= 12, found


def test_intrinsics_are_recovered(board_images):
    report = tools.calibrate_intrinsics(board_images)
    assert report['accepted'], report['reasons']
    assert report['rms_px'] < 0.5
    assert report['fx'] == pytest.approx(K_TRUE['fx'], rel=0.01)
    assert report['fy'] == pytest.approx(K_TRUE['fy'], rel=0.01)
    assert report['cx'] == pytest.approx(K_TRUE['cx'], abs=2.0)
    assert report['cy'] == pytest.approx(K_TRUE['cy'], abs=2.0)
    k1, k2, p1, p2, k3 = report['distortion']
    assert (k1, k2) == pytest.approx(D_TRUE[:2], abs=0.04)
    assert (p1, p2) == pytest.approx(D_TRUE[2:4], abs=0.003)
    assert k3 == 0.0 and report['k3_free'] is False
    assert len(report['views_used']) >= 12
    assert all(view['rms_px'] < 1.0 for view in report['views_used'])
    assert report['distortion_model'] == 'plumb_bob' and report['image_size'] == [640, 480]


def test_too_few_good_views_are_rejected(board_images, tmp_path):
    for path in sorted(board_images.glob('*.png'))[:8]:
        (tmp_path / path.name).write_bytes(path.read_bytes())
    report = tools.calibrate_intrinsics(tmp_path)
    assert not report['accepted']
    assert any('need at least 10' in reason for reason in report['reasons'])
    assert 'rms_px' not in report


def test_unusable_images_are_listed_and_not_counted(board_images, tmp_path):
    for path in board_images.glob('*.png'):
        (tmp_path / path.name).write_bytes(path.read_bytes())
    cv2.imwrite(str(tmp_path / 'blank.png'), np.full((480, 640), 128, np.uint8))
    (tmp_path / 'garbage.png').write_bytes(b'not an image')
    (tmp_path / 'notes.txt').write_text('ignored')
    report = tools.calibrate_intrinsics(tmp_path)
    reasons = {item['file']: item['reason'] for item in report['views_rejected']}
    assert reasons['blank.png'] == 'board not found'
    assert reasons['garbage.png'] == 'unreadable image'
    assert 'notes.txt' not in reasons and report['accepted']


def test_mixed_image_sizes_are_rejected(board_images, tmp_path):
    for path in board_images.glob('*.png'):
        (tmp_path / path.name).write_bytes(path.read_bytes())
    big = Camera(800, 600, 600.0, 600.0, 400.0, 300.0, [0, 0, 0, 0, 0])
    rotation, translation = view_of_board(0.6, 0.0, 0.0, 0.0)
    cv2.imwrite(str(tmp_path / 'view-99.png'), big.render(rotation, translation))
    report = tools.calibrate_intrinsics(tmp_path)
    assert not report['accepted']
    assert any('different sizes' in reason for reason in report['reasons'])


def test_curled_board_gives_a_high_rms_and_is_rejected(camera, tmp_path):
    """Paper that curls differently in every photo is not a flat board: its corners do not fit."""
    grid_x, grid_y = np.meshgrid(np.arange(640, dtype=np.float32), np.arange(480, dtype=np.float32))
    for index, (distance, tilt_x, tilt_y, spin, shift) in enumerate(VIEWS):
        rotation, translation = view_of_board(distance, tilt_x, tilt_y, spin, shift)
        image = camera.render(rotation, translation)
        phase = 1.7 * index
        map_x = grid_x + 5.0 * np.sin(2 * np.pi * grid_y / 140.0 + phase)
        map_y = grid_y + 5.0 * np.sin(2 * np.pi * grid_x / 170.0 - phase)
        cv2.imwrite(str(tmp_path / f'view-{index:02d}.png'),
                    cv2.remap(image, map_x, map_y, cv2.INTER_LINEAR))
    report = tools.calibrate_intrinsics(tmp_path)
    assert report['rms_px'] > 1.0
    assert not report['accepted']
    assert any('RMS reprojection error' in reason for reason in report['reasons'])


def test_rms_threshold_is_applied_but_the_numbers_are_still_reported(board_images):
    report = tools.calibrate_intrinsics(board_images, max_rms=0.001)
    assert not report['accepted'] and 'fx' in report
    assert any('worst views' in reason for reason in report['reasons'])


def test_flat_untilted_views_warn_about_pose_variety(camera, tmp_path):
    for index in range(10):
        rotation, translation = view_of_board(0.5 + 0.02 * index, 0.0, 0.0, 0.0)
        cv2.imwrite(str(tmp_path / f'view-{index:02d}.png'), camera.render(rotation, translation))
    report = tools.calibrate_intrinsics(tmp_path)
    assert any('tilted' in warning for warning in report['warnings'])


def test_missing_directory_is_an_error(tmp_path):
    with pytest.raises(ValueError, match='not a directory'):
        tools.calibrate_intrinsics(tmp_path / 'nothing')


# ---------------------------------------------------------------- mount

CAMERA_POSITION = np.array([0.235, 0.012, 0.163])
CAMERA_RPY = (0.01, 0.30, 0.02)   # roll, pitch (nose down), yaw of the body-aligned camera_link


def r_base_optical(rpy):
    return rotation_xyz(*rpy) @ R_BODY_OPTICAL


def floor_board(placement, near_edge_x, centre_y, six_square_side='across'):
    """Board-to-base pose for a board lying on the floor as an operator would place it."""
    h = -REAR_AXLE_HEIGHT
    if six_square_side == 'across':
        # Board x (7-square side) runs forward, board y (6-square side) runs left.
        rotation = np.eye(3)
        origin = np.array([near_edge_x, centre_y - tools.BOARD_WIDTH_M / 2, h])
        if placement == 'turned':       # the same footprint, rotated half a turn
            rotation = rotation_xyz(0, 0, math.pi)
            origin = np.array([near_edge_x + tools.BOARD_LENGTH_M,
                               centre_y + tools.BOARD_WIDTH_M / 2, h])
    else:
        # The 6-square side runs forward, so board x runs left and board y runs back.
        rotation = rotation_xyz(0, 0, math.pi / 2)
        origin = np.array([near_edge_x, centre_y - tools.BOARD_LENGTH_M / 2, h])
        # board y maps to -x_base after a quarter turn: shift the origin to the far x edge
        origin[0] = near_edge_x + tools.BOARD_WIDTH_M
        if placement == 'turned':
            rotation = rotation_xyz(0, 0, -math.pi / 2)
            origin = np.array([near_edge_x, centre_y + tools.BOARD_LENGTH_M / 2, h])
    return rotation, origin


def photo(camera, placement, near_edge_x, centre_y, six_square_side='across', rpy=CAMERA_RPY,
          position=CAMERA_POSITION):
    r_cam = r_base_optical(rpy)
    board_rotation, origin = floor_board(placement, near_edge_x, centre_y, six_square_side)
    rotation, translation = board_on_floor_to_camera(r_cam, position, board_rotation, origin)
    return camera.render(rotation, translation)


def solve(camera, image, near_edge_x, centre_y, six_square_side='across', **extra):
    found = tools.find_board(image)
    assert found is not None
    pattern, corners = found
    return tools.solve_mount(
        corners, pattern, camera.k, camera.d, near_edge_x=near_edge_x, centre_y=centre_y,
        six_square_side=six_square_side, rear_axle_height=REAR_AXLE_HEIGHT, **extra)


@pytest.mark.parametrize('placement, side, near, centre', [
    ('upright', 'across', 0.60, 0.0),
    ('turned', 'across', 0.60, 0.0),
    ('upright', 'across', 0.62, 0.05),
    ('upright', 'along', 0.60, 0.0),
    ('turned', 'along', 0.60, -0.04),
])
def test_mount_is_recovered_from_one_board_on_the_floor(camera, placement, side, near, centre):
    result = solve(camera, photo(camera, placement, near, centre, side), near, centre, side)
    assert result['rms_px'] < 0.6
    assert result['camera_in_base_link'] == pytest.approx(list(CAMERA_POSITION), abs=0.002)
    roll, pitch, yaw = result['camera_link']['rpy']
    assert (roll, pitch, yaw) == pytest.approx(CAMERA_RPY, abs=math.radians(0.15))
    assert result['pitch_down_deg'] == pytest.approx(math.degrees(CAMERA_RPY[1]), abs=0.15)
    assert result['height_above_floor_m'] == pytest.approx(
        CAMERA_POSITION[2] + REAR_AXLE_HEIGHT, abs=0.002)


def test_mount_values_round_trip_through_the_profile_convention(camera):
    """camera_link xyz/rpy as the profile and URDF read them rebuild the optical pose."""
    result = solve(camera, photo(camera, 'upright', 0.60, 0.0), 0.60, 0.0)
    roll, pitch, yaw = result['camera_link']['rpy']
    rebuilt = rotation_xyz(roll, pitch, yaw) @ R_BODY_OPTICAL
    assert rebuilt == pytest.approx(r_base_optical(CAMERA_RPY), abs=0.01)
    optical = result['camera_optical']['rpy']
    assert rotation_xyz(*optical) == pytest.approx(rebuilt, abs=1e-9)


def test_hand_estimate_comparison_flags_what_is_off(camera):
    result = solve(camera, photo(camera, 'upright', 0.60, 0.0), 0.60, 0.0)
    rows = {row['quantity']: row for row in tools.compare_with_hand_estimate(result)}
    assert all(row['consistent'] for row in rows.values()), rows
    far = dict(result, height_above_floor_m=0.30, camera_in_base_link=[0.235, 0.0, 0.2],
               pitch_down_deg=2.0)
    flagged = {row['quantity'] for row in tools.compare_with_hand_estimate(far)
               if not row['consistent']}
    assert flagged == {'height above the floor', 'pitch down'}


def test_unknown_side_name_is_rejected(camera):
    image = photo(camera, 'upright', 0.60, 0.0)
    with pytest.raises(ValueError, match='six_square_side'):
        solve(camera, image, 0.60, 0.0, 'sideways')


def test_image_without_the_board_has_no_corners(camera):
    assert tools.find_board(np.full((480, 640), 90, np.uint8)) is None
    noise = np.random.default_rng(1).integers(0, 255, (480, 640), dtype=np.uint8)
    assert tools.find_board(noise) is None


def test_reprojection_error_over_the_limit_is_rejected(camera):
    image = photo(camera, 'upright', 0.60, 0.0)
    found = tools.find_board(image)
    pattern, corners = found
    corners = corners + np.random.default_rng(3).normal(0.0, 4.0, corners.shape)
    with pytest.raises(ValueError, match='reprojection error'):
        tools.solve_mount(corners, pattern, camera.k, camera.d, near_edge_x=0.60, centre_y=0.0,
                          six_square_side='across', rear_axle_height=REAR_AXLE_HEIGHT)


def test_corner_order_does_not_matter(camera):
    """The detector's start corner and direction are not trusted: any layout gives the same pose."""
    image = photo(camera, 'upright', 0.60, 0.0)
    pattern, corners = tools.find_board(image)
    cols, rows = pattern
    grid = corners.reshape(rows, cols, 2)
    expected = solve(camera, image, 0.60, 0.0)
    for layout in (grid[:, ::-1], grid[::-1], grid[::-1, ::-1]):
        result = tools.solve_mount(
            layout.reshape(-1, 2), pattern, camera.k, camera.d, near_edge_x=0.60, centre_y=0.0,
            six_square_side='across', rear_axle_height=REAR_AXLE_HEIGHT)
        assert result['camera_in_base_link'] == pytest.approx(
            expected['camera_in_base_link'], abs=1e-6)
        assert result['camera_link']['rpy'] == pytest.approx(
            expected['camera_link']['rpy'], abs=1e-6)


def test_a_camera_looking_sideways_is_not_accepted(camera):
    """With the board side given wrongly the only fit has the camera yawed about 90 degrees."""
    image = photo(camera, 'upright', 0.60, 0.0, 'across')
    with pytest.raises(ValueError, match='no physically valid camera pose'):
        solve(camera, image, 0.60, 0.0, 'along')


def test_rotation_to_rpy_matches_the_urdf_convention():
    for rpy in ((0.0, 0.3, 0.0), (0.1, -0.4, 1.2), (-0.2, 0.5, -2.0)):
        assert tools.rotation_to_rpy(rotation_xyz(*rpy)) == pytest.approx(rpy, abs=1e-12)


# ---------------------------------------------------------------- frame capture helpers

class FakeImage:
    def __init__(self, encoding, array, step=None, **extra):
        self.encoding = encoding
        self.height, self.width = array.shape[:2]
        channels = 1 if array.ndim == 2 else array.shape[2]
        self.step = step or self.width * channels
        rows = array.reshape(self.height, -1)
        pad = self.step - rows.shape[1]
        self.data = np.pad(rows, ((0, 0), (0, pad))).tobytes()


def test_image_messages_convert_to_bgr():
    bgr = np.random.default_rng(2).integers(0, 255, (4, 5, 3), dtype=np.uint8)
    assert np.array_equal(tools.image_message_to_bgr(FakeImage('bgr8', bgr)), bgr)
    assert np.array_equal(tools.image_message_to_bgr(FakeImage('rgb8', bgr[:, :, ::-1])), bgr)
    gray = bgr[:, :, 0]
    assert np.array_equal(tools.image_message_to_bgr(FakeImage('mono8', gray))[:, :, 0], gray)
    padded = tools.image_message_to_bgr(FakeImage('bgr8', bgr, step=20))   # row padding
    assert np.array_equal(padded, bgr)
    rgba = np.dstack([bgr[:, :, ::-1], np.full((4, 5), 255, np.uint8)])
    assert np.array_equal(tools.image_message_to_bgr(FakeImage('rgba8', rgba)), bgr)


def test_unsupported_or_inconsistent_image_messages_are_rejected():
    bgr = np.zeros((4, 5, 3), np.uint8)
    with pytest.raises(ValueError, match='unsupported image encoding'):
        tools.image_message_to_bgr(FakeImage('16UC1', bgr))
    short = FakeImage('bgr8', bgr)
    short.data = short.data[:-1]
    with pytest.raises(ValueError, match='inconsistent'):
        tools.image_message_to_bgr(short)
    narrow = FakeImage('bgr8', bgr)
    narrow.step = 3
    with pytest.raises(ValueError, match='inconsistent'):
        tools.image_message_to_bgr(narrow)


def test_frame_saver_numbers_frames_logs_them_and_resumes(camera, tmp_path):
    import json
    board = photo(camera, 'upright', 0.50, 0.0)
    bgr = cv2.cvtColor(board, cv2.COLOR_GRAY2BGR)
    saver = tools.FrameSaver(tmp_path / 'frames', image_topic='/camera/image_raw',
                             info_topic='/camera/camera_info')
    summary = {'frame_id': 'camera_optical_frame', 'width': 640, 'height': 480}
    first = saver.save(bgr, stamp_s=12.5, camera_info=summary)
    second = saver.save(np.full_like(bgr, 90), stamp_s=13.0)
    assert (first['file'], second['file']) == ('frame-0000.png', 'frame-0001.png')
    assert first['board_found'] is True and second['board_found'] is False
    log = json.loads((tmp_path / 'frames' / 'capture.json').read_text())
    assert log['image_size'] == [640, 480] and log['camera_info'] == summary
    assert [f['file'] for f in log['frames']] == ['frame-0000.png', 'frame-0001.png']
    assert log['image_topic'] == '/camera/image_raw'
    again = tools.FrameSaver(tmp_path / 'frames', image_topic='/x', info_topic='/y')
    assert again.save(bgr, stamp_s=14.0)['file'] == 'frame-0002.png'
    assert len(json.loads((tmp_path / 'frames' / 'capture.json').read_text())['frames']) == 3
    assert np.array_equal(cv2.imread(str(tmp_path / 'frames' / 'frame-0000.png')), bgr)


def test_frame_saver_can_skip_the_board_check(tmp_path):
    saver = tools.FrameSaver(tmp_path, image_topic='/a', info_topic='/b', check_board=False)
    entry = saver.save(np.zeros((8, 8, 3), np.uint8), stamp_s=1.0)
    assert 'board_found' not in entry
