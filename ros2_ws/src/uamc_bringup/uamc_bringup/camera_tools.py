"""Offline camera calibration maths shared by the camera_* tools (OpenCV and numpy only).

The calibration target is the TechFest start board: 7 x 6 squares of 5 cm, so 6 x 5 inner
corners (docs/reference/techfest-racetrack.md). Nothing here imports ROS, so the tools run on a
laptop or on the Pi with python3, OpenCV, numpy and PyYAML.

Frames. ``base_link`` is REP 103 / REP 105: x forward, y left, z up, origin at the rear-axle
centre, so the floor is at ``z = -rear_axle_height``. The camera optical frame is x right,
y down, z forward out of the lens, which is also the OpenCV camera frame. ``camera_link`` is the
body-aligned camera frame (x forward, y left, z up); positive pitch tilts the lens down.
"""

import math
from pathlib import Path

import cv2
import numpy as np

BOARD_SQUARE_M = 0.05
BOARD_SQUARES = (7, 6)            # along the long side, along the short side
BOARD_INNER_CORNERS = (6, 5)      # the same, as inner corners (OpenCV pattern size)
BOARD_LENGTH_M = BOARD_SQUARES[0] * BOARD_SQUARE_M   # 0.35, the 7-square side
BOARD_WIDTH_M = BOARD_SQUARES[1] * BOARD_SQUARE_M    # 0.30, the 6-square side
IMAGE_SUFFIXES = ('.png', '.jpg', '.jpeg', '.bmp')

# Rotation taking REP 103 optical coordinates to body-aligned camera_link coordinates (the
# columns are the optical x, y, z axes written in body coordinates).
R_BODY_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


# ---------------------------------------------------------------- board detection

def board_grid(pattern=BOARD_INNER_CORNERS):
    """Inner-corner indices in the order OpenCV returns them: row-major, ``pattern[0]`` per row.

    Returns an (n, 2) array of (column, row) integers.
    """
    cols, rows = pattern
    return np.array([(c, r) for r in range(rows) for c in range(cols)], dtype=np.int64)


def board_object_points(pattern=BOARD_INNER_CORNERS, square=BOARD_SQUARE_M):
    """Board-plane coordinates (x along the row, y across rows, z = 0) for ``calibrateCamera``."""
    grid = board_grid(pattern).astype(np.float64) * square
    return np.hstack([grid, np.zeros((len(grid), 1))])


def to_gray(image):
    if image.ndim == 2:
        return image
    if image.ndim == 3 and image.shape[2] in (3, 4):
        code = cv2.COLOR_BGR2GRAY if image.shape[2] == 3 else cv2.COLOR_BGRA2GRAY
        return cv2.cvtColor(image, code)
    raise ValueError(f'unsupported image shape {image.shape}')


def _plausible(corners, pattern):
    """No two neighbouring corners on top of each other (the classic detector can return that)."""
    grid = corners.reshape(pattern[1], pattern[0], 2)
    steps = np.concatenate([np.linalg.norm(np.diff(grid, axis=1), axis=2).ravel(),
                            np.linalg.norm(np.diff(grid, axis=0), axis=2).ravel()])
    return bool(np.all(steps > 3.0))


def find_board(image):
    """Find the 6 x 5 inner corners; returns (pattern, corners (n, 2) float64) or None.

    The sector-based detector (``findChessboardCornersSB``) goes first: it copes with the small,
    strongly foreshortened board of a floor photo, where the classic detector can return a
    wrong corner set. The classic detector with sub-pixel refinement is the fallback. Both
    orientations of the pattern size are tried, because some OpenCV versions fail on a board
    turned a quarter turn.
    """
    gray = to_gray(image)
    patterns = (BOARD_INNER_CORNERS, BOARD_INNER_CORNERS[::-1])
    sb_flags = cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
    for pattern in patterns:
        found, corners = cv2.findChessboardCornersSB(gray, pattern, sb_flags)
        if found and _plausible(corners.reshape(-1, 2), pattern):
            return pattern, corners.reshape(-1, 2).astype(np.float64)
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
    for pattern in patterns:
        found, corners = cv2.findChessboardCorners(gray, pattern, flags)
        if found:
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
            corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            if _plausible(corners.reshape(-1, 2), pattern):
                return pattern, corners.reshape(-1, 2).astype(np.float64)
    return None


def list_images(directory):
    directory = Path(directory)
    if not directory.is_dir():
        raise ValueError(f'{directory}: not a directory')
    return sorted(path for path in directory.iterdir()
                  if path.is_file() and path.suffix.lower() in IMAGE_SUFFIXES)


# ---------------------------------------------------------------- intrinsics

def view_errors(object_points, image_points, rvec, tvec, k, d):
    """RMS reprojection error in pixels of one view."""
    projected, _ = cv2.projectPoints(object_points, rvec, tvec, k, d)
    diff = projected.reshape(-1, 2) - image_points.reshape(-1, 2)
    return float(math.sqrt(np.mean(np.sum(diff * diff, axis=1))))


def calibrate_intrinsics(directory, *, min_views=10, max_rms=1.0, free_k3=False):
    """Calibrate a plumb-bob camera from the board images in ``directory``.

    Returns a report dict. ``report['accepted']`` is false (with ``report['reasons']``) when the
    run has too few good views or its RMS reprojection error is above ``max_rms``; the numbers
    are still reported so the worst views can be retaken. ``max_rms`` defaults to 1 px: a good
    printed-board calibration of a 640 x 480 webcam fits its own corners to a few tenths of a
    pixel (sub-pixel corner detection noise), so more than a pixel means misdetected corners, a
    bent board, motion blur or a bad model, and a 1 px intrinsics error is already centimetres
    on the ground at 1 m.
    """
    paths = list_images(directory)
    views, rejected, sizes = [], [], set()
    for path in paths:
        image = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
        if image is None:
            rejected.append({'file': path.name, 'reason': 'unreadable image'})
            continue
        found = find_board(image)
        if found is None:
            rejected.append({'file': path.name, 'reason': 'board not found'})
            continue
        sizes.add((image.shape[1], image.shape[0]))
        views.append((path.name, found[0], found[1], (image.shape[1], image.shape[0])))
    report = {
        'images_found': len(paths), 'views_used': [], 'views_rejected': rejected,
        'accepted': False, 'reasons': [], 'warnings': [],
        'board': {'inner_corners': list(BOARD_INNER_CORNERS), 'square_m': BOARD_SQUARE_M},
        'thresholds': {'min_views': min_views, 'max_rms_px': max_rms},
    }
    if len(sizes) > 1:
        report['reasons'].append(f'images have different sizes: {sorted(sizes)}')
        return report
    if len(views) < min_views:
        report['reasons'].append(
            f'only {len(views)} usable views of {len(paths)} images; need at least {min_views}')
        return report
    width, height = next(iter(sizes))
    object_points = [board_object_points(pattern) for _, pattern, _, _ in views]
    image_points = [corners.reshape(-1, 1, 2).astype(np.float32) for _, _, corners, _ in views]
    object_points = [points.astype(np.float32) for points in object_points]
    flags = 0 if free_k3 else cv2.CALIB_FIX_K3
    rms, k, d, rvecs, tvecs = cv2.calibrateCamera(
        object_points, image_points, (width, height), None, None, flags=flags)
    d = d.reshape(-1)[:5]
    per_view = [view_errors(op, ip, rv, tv, k, d)
                for op, ip, rv, tv in zip(object_points, image_points, rvecs, tvecs)]
    report.update({
        'image_size': [width, height], 'rms_px': float(rms),
        'fx': float(k[0, 0]), 'fy': float(k[1, 1]), 'cx': float(k[0, 2]), 'cy': float(k[1, 2]),
        'camera_matrix': [float(v) for v in k.reshape(-1)],
        'distortion_model': 'plumb_bob', 'distortion': [float(v) for v in d],
        'k3_free': bool(free_k3),
        'views_used': [{'file': name, 'rms_px': error}
                       for (name, _, _, _), error in zip(views, per_view)],
    })
    all_points = np.vstack([corners for _, _, corners, _ in views])
    report['coverage'] = {
        'x': [float(all_points[:, 0].min() / width), float(all_points[:, 0].max() / width)],
        'y': [float(all_points[:, 1].min() / height), float(all_points[:, 1].max() / height)]}
    tilts = []
    for rvec in rvecs:
        normal = cv2.Rodrigues(rvec)[0][:, 2]   # board normal in the camera frame
        tilts.append(math.degrees(math.acos(min(1.0, abs(float(normal[2]))))))
    report['tilt_deg'] = [float(t) for t in tilts]
    reasons = report['reasons']
    if rms > max_rms:
        worst = sorted(report['views_used'], key=lambda view: -view['rms_px'])[:3]
        reasons.append(f'RMS reprojection error {rms:.3f} px is above {max_rms:g} px; worst '
                       'views: ' + ', '.join(f'{v["file"]} {v["rms_px"]:.2f} px' for v in worst))
    ratio = k[1, 1] / k[0, 0]
    if not 0.9 <= ratio <= 1.1:
        reasons.append(f'fy/fx is {ratio:.3f}; expected square pixels (0.9 to 1.1)')
    if not (0.3 * width <= k[0, 0] <= 5 * width):
        reasons.append(f'fx {k[0, 0]:.1f} px is implausible for a {width} px wide image')
    if abs(k[0, 2] - width / 2) > 0.2 * width or abs(k[1, 2] - height / 2) > 0.2 * height:
        reasons.append(f'principal point ({k[0, 2]:.1f}, {k[1, 2]:.1f}) is more than 20% from '
                       'the image centre')
    warnings = report['warnings']
    if report['coverage']['x'][1] - report['coverage']['x'][0] < 0.7 \
            or report['coverage']['y'][1] - report['coverage']['y'][0] < 0.7:
        warnings.append('the corners cover less than 70% of the image width or height; '
                        'move the board into the corners and edges of the frame')
    if sum(t > 15 for t in tilts) < 3:
        warnings.append('fewer than 3 views have the board tilted more than 15 degrees; '
                        'tilt the board in several directions')
    report['accepted'] = not reasons
    return report


# ---------------------------------------------------------------- mount from the floor board

def board_corner_hypotheses(pattern, near_edge_x, centre_y, six_square_side, rear_axle_height):
    """Candidate base_link positions of the detected corners, one array per hypothesis.

    The board lies on the floor with its sides parallel to the car's axes. ``near_edge_x`` is the
    distance forward from the rear-axle centre to the board's near edge (the edge of the squares,
    not of the paper), ``centre_y`` is the lateral offset of the board centre (left positive).
    ``six_square_side`` is ``'across'`` (the 30 cm side lies across the lane, the 35 cm side runs
    away from the car) or ``'along'``. The detector's corner order and direction are not tied to
    the board's printed pattern, so all four sign choices (direction of each corner axis) are
    returned; a mirrored one cannot be seen from above and is rejected by the physical checks in
    ``solve_mount``.
    """
    if six_square_side not in ('across', 'along'):
        raise ValueError(f"six_square_side must be 'across' or 'along', got {six_square_side!r}")
    grid = board_grid(pattern)
    if pattern == BOARD_INNER_CORNERS:        # columns run along the 7-square side
        long_index, short_index = grid[:, 0], grid[:, 1]
    else:                                     # (5, 6): rows run along the 7-square side
        long_index, short_index = grid[:, 1], grid[:, 0]
    long_offset = (long_index + 1) * BOARD_SQUARE_M     # from the board's long-side start
    short_offset = (short_index + 1) * BOARD_SQUARE_M
    hypotheses = []
    for flip_long in (False, True):
        for flip_short in (False, True):
            along_long = BOARD_LENGTH_M - long_offset if flip_long else long_offset
            along_short = BOARD_WIDTH_M - short_offset if flip_short else short_offset
            if six_square_side == 'across':
                x = near_edge_x + along_long
                y = centre_y - BOARD_WIDTH_M / 2 + along_short
            else:
                x = near_edge_x + along_short
                y = centre_y - BOARD_LENGTH_M / 2 + along_long
            hypotheses.append({
                'flip_long': flip_long, 'flip_short': flip_short,
                'points': np.column_stack([x, y, np.full(len(x), -rear_axle_height)])})
    return hypotheses


def rotation_to_rpy(rotation):
    """ZYX roll, pitch, yaw (radians) of a rotation matrix, as a URDF ``rpy`` reads them."""
    pitch = math.asin(max(-1.0, min(1.0, -rotation[2, 0])))
    roll = math.atan2(rotation[2, 1], rotation[2, 2])
    yaw = math.atan2(rotation[1, 0], rotation[0, 0])
    return roll, pitch, yaw


def solve_mount(corners, pattern, k, d, *, near_edge_x, centre_y, six_square_side,
                rear_axle_height, max_rms=1.5, max_yaw_deg=45.0):
    """Camera pose in ``base_link`` from one image of the board lying on the floor.

    ``corners`` are the detected pixel corners in the raw image (``d`` is applied, no
    rectification). For each corner-order hypothesis the planar pose is solved (IPPE gives both
    planar solutions), polished, and kept only if the camera is above the floor and its optical
    axis points within ``max_yaw_deg`` of the car's forward direction; the lowest reprojection error wins. Raises ValueError when nothing is
    physically valid, the error is above ``max_rms`` px, or two hypotheses remain too close to
    call.
    """
    corners = np.asarray(corners, dtype=np.float64).reshape(-1, 2)
    candidates = []
    for hypothesis in board_corner_hypotheses(
            pattern, near_edge_x, centre_y, six_square_side, rear_axle_height):
        points = hypothesis['points']
        count, rvecs, tvecs, _ = cv2.solvePnPGeneric(
            points, corners, k, d, flags=cv2.SOLVEPNP_IPPE)
        for rvec, tvec in zip(rvecs[:count], tvecs[:count]):
            rvec, tvec = cv2.solvePnPRefineLM(points, corners, k, d, rvec, tvec)
            rotation = cv2.Rodrigues(rvec)[0]
            r_base_optical = rotation.T
            position = -rotation.T @ tvec.reshape(3)
            above_floor = position[2] > -rear_axle_height + 1e-3
            axis = r_base_optical[:, 2]
            facing_forward = axis[0] > 0.0 and abs(
                math.degrees(math.atan2(axis[1], axis[0]))) <= max_yaw_deg
            error = view_errors(points, corners, rvec, tvec, k, d)
            if above_floor and facing_forward:
                fitted = cv2.projectPoints(points, rvec, tvec, k, d)[0].reshape(-1, 2)
                candidates.append((error, hypothesis, r_base_optical, position, fitted))
    if not candidates:
        raise ValueError('no physically valid camera pose: every corner-order hypothesis put the '
                         'camera below the floor or looking sideways or backward. Check the board position '
                         'inputs and that the whole board is on the floor ahead of the car.')
    candidates.sort(key=lambda item: item[0])
    best_error, hypothesis, r_base_optical, position, fitted = candidates[0]
    for error, _, _, other_position, _ in candidates[1:]:
        if error < 2.0 * best_error + 0.3 and np.linalg.norm(other_position - position) > 0.01:
            raise ValueError(
                'ambiguous: two corner orders give a valid camera pose with similar error '
                f'({best_error:.2f} and {error:.2f} px); retake the photo with the board '
                'tilted less than square on, or check the six_square_side input')
    if best_error > max_rms:
        raise ValueError(f'reprojection error {best_error:.2f} px is above {max_rms:g} px: '
                         'the board position inputs or the intrinsics do not fit this image')
    r_base_body = r_base_optical @ R_BODY_OPTICAL.T
    roll, pitch, yaw = rotation_to_rpy(r_base_body)
    roll_o, pitch_o, yaw_o = rotation_to_rpy(r_base_optical)
    return {
        'rms_px': best_error,
        'fitted_corners_px': fitted.tolist(),
        'corner_order': {'flip_long_axis': hypothesis['flip_long'],
                         'flip_short_axis': hypothesis['flip_short']},
        'camera_in_base_link': [float(v) for v in position],
        'height_above_floor_m': float(position[2] + rear_axle_height),
        'camera_link': {'xyz': [float(v) for v in position], 'rpy': [roll, pitch, yaw]},
        'camera_optical': {'xyz': [float(v) for v in position], 'rpy': [roll_o, pitch_o, yaw_o]},
        'pitch_down_deg': math.degrees(pitch),
        'roll_deg': math.degrees(roll),
        'yaw_deg': math.degrees(yaw),
    }


HAND_ESTIMATE = {'x_m': 0.235, 'y_m': 0.0, 'height_above_floor_m': 0.205,
                 'pitch_down_deg': (15.0, 30.0)}


def compare_with_hand_estimate(result):
    """Plain-language comparison with the inspection's hand estimates (docs/reference/
    dinoco-vehicle-inspection.md): 235 mm ahead, centred, 205 mm above the floor, pitched 15 to
    30 degrees down. Differences beyond the hand measurement's rough accuracy are flagged, not
    rejected; the floor-board photo is the better measurement."""
    x, y, _ = result['camera_in_base_link']
    height = result['height_above_floor_m']
    pitch = result['pitch_down_deg']
    low, high = HAND_ESTIMATE['pitch_down_deg']
    lines = [
        ('forward of the rear axle', f'{x * 1000:.0f} mm', f'{HAND_ESTIMATE["x_m"] * 1000:.0f} mm',
         abs(x - HAND_ESTIMATE['x_m']) <= 0.04),
        ('lateral (left positive)', f'{y * 1000:.0f} mm', f'{HAND_ESTIMATE["y_m"] * 1000:.0f} mm',
         abs(y - HAND_ESTIMATE['y_m']) <= 0.03),
        ('height above the floor', f'{height * 1000:.0f} mm',
         f'{HAND_ESTIMATE["height_above_floor_m"] * 1000:.0f} mm',
         abs(height - HAND_ESTIMATE['height_above_floor_m']) <= 0.03),
        ('pitch down', f'{pitch:.1f} deg', f'{low:.0f} to {high:.0f} deg',
         low - 5.0 <= pitch <= high + 5.0),
    ]
    return [{'quantity': name, 'measured': measured, 'hand_estimate': estimate,
             'consistent': ok} for name, measured, estimate, ok in lines]


# ---------------------------------------------------------------- annotated output

def draw_detection(image, pattern, corners):
    """A BGR copy of ``image`` with the detected corners drawn on it."""
    drawn = image if image.ndim == 3 else cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    drawn = drawn.copy()[:, :, :3]
    cv2.drawChessboardCorners(
        drawn, pattern, corners.reshape(-1, 1, 2).astype(np.float32), True)
    return drawn


def draw_reprojection(image, corners, projected):
    """Detected corners (green) and their reprojection from the fitted pose (red)."""
    drawn = image if image.ndim == 3 else cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    drawn = drawn.copy()[:, :, :3]
    for detected, fitted in zip(corners, projected):
        cv2.circle(drawn, tuple(int(round(v)) for v in detected), 4, (0, 220, 0), 1)
        cv2.circle(drawn, tuple(int(round(v)) for v in fitted), 2, (0, 0, 255), -1)
    return drawn


# ---------------------------------------------------------------- frame capture

_BGR_FROM = {'bgr8': None, 'rgb8': cv2.COLOR_RGB2BGR, 'rgba8': cv2.COLOR_RGBA2BGR,
             'bgra8': cv2.COLOR_BGRA2BGR, 'mono8': cv2.COLOR_GRAY2BGR}
_CHANNELS = {'bgr8': 3, 'rgb8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}


def image_message_to_bgr(message):
    """BGR numpy image from a sensor_msgs/Image-like object (8-bit colour or grey only)."""
    encoding = message.encoding
    if encoding not in _CHANNELS:
        raise ValueError(f'unsupported image encoding {encoding!r}; supported: '
                         f'{sorted(_CHANNELS)}')
    channels = _CHANNELS[encoding]
    width, height, step = int(message.width), int(message.height), int(message.step)
    if width <= 0 or height <= 0 or step < width * channels or len(message.data) < step * height:
        raise ValueError('inconsistent image message size')
    rows = np.frombuffer(bytes(message.data), dtype=np.uint8, count=step * height)
    rows = rows.reshape(height, step)[:, :width * channels]
    image = rows.reshape(height, width, channels) if channels > 1 else rows.reshape(height, width)
    code = _BGR_FROM[encoding]
    return image.copy() if code is None else cv2.cvtColor(image, code)


def camera_info_summary(message):
    """The fields of a sensor_msgs/CameraInfo-like object that the capture log keeps."""
    return {'frame_id': message.header.frame_id, 'width': int(message.width),
            'height': int(message.height), 'distortion_model': message.distortion_model,
            'd': [float(v) for v in message.d], 'k': [float(v) for v in message.k],
            'r': [float(v) for v in message.r], 'p': [float(v) for v in message.p]}


class FrameSaver:
    """Writes numbered PNG frames into a directory and keeps ``capture.json`` beside them."""

    LOG = 'capture.json'

    def __init__(self, directory, *, image_topic, info_topic, check_board=True):
        import json
        self._json = json
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.check_board = check_board
        log_path = self.directory / self.LOG
        self.log = json.loads(log_path.read_text()) if log_path.exists() else {
            'image_topic': image_topic, 'info_topic': info_topic, 'frames': []}
        existing = [int(path.stem.split('-')[1]) for path in self.directory.glob('frame-*.png')
                    if path.stem.split('-')[1].isdigit()]
        self.next_index = max(existing, default=-1) + 1

    def save(self, image, *, stamp_s, camera_info=None):
        """Save one BGR frame; returns the log entry (with ``board_found`` when checked)."""
        name = f'frame-{self.next_index:04d}.png'
        if not cv2.imwrite(str(self.directory / name), image):
            raise OSError(f'could not write {self.directory / name}')
        self.next_index += 1
        entry = {'file': name, 'stamp_s': stamp_s, 'width': int(image.shape[1]),
                 'height': int(image.shape[0])}
        if self.check_board:
            entry['board_found'] = find_board(image) is not None
        self.log['frames'].append(entry)
        self.log['image_size'] = [int(image.shape[1]), int(image.shape[0])]
        if camera_info is not None:
            self.log['camera_info'] = camera_info
        (self.directory / self.LOG).write_text(self._json.dumps(self.log, indent=2) + '\n')
        return entry
