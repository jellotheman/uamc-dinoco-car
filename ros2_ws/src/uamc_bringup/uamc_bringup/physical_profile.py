"""Strict loader for the physical vehicle sensor profile."""

from math import isfinite
from pathlib import Path
import re

import yaml

from uamc_bringup.camera_calibration import read_camera_info
from uamc_bringup.steering_limits import radius_for_steering_limit, steering_limit_for_radius

# Provenance that only restates that nothing is known is rejected: say what was measured,
# when, and what is still provisional.
_PLACEHOLDER = re.compile(r'\b(todo|tbd|fixme|placeholder|xxx|unknown|n/a)\b', re.IGNORECASE)
_MIN_PROVENANCE = 12
_BY_ID = '/dev/serial/by-id/'
# The camera device is a plain /dev/videoN: usb_cam turns a symlink into "/dev/" + target, so a
# /dev/v4l/by-id link (target ../../video0) becomes /video0 and fails its own device check.
_VIDEO_DEVICE = re.compile(r'/dev/video[0-9]+')
_CAMERA_PIXEL_FORMATS = ('mjpeg2rgb',)
_CAMERA_FRAME_ID = 'camera_optical_frame'
_CAMERA_NAME = re.compile(r'[A-Za-z0-9_]+')
_MAX_IMAGE_SIDE = 8192
_MAX_CAMERA_FRAMERATE = 120.0
# Sanity caps for lane perception's parameters (the car is under a metre long, lane paint is
# well under a metre apart, and the camera sees 8-bit brightness).
_MAX_REAR_AXLE_HEIGHT_M = 0.5
_MAX_PAINT_SPACING_M = 1.0
# Sanity caps for the steering geometry: the car is under a metre long, and the nodes that take
# max_steering refuse values at or above 1.4 rad. The limit and the radius follow from the
# geometry by one rounding rule (uamc_bringup.steering_limits).
_MAX_WHEELBASE_M = 1.0
_MAX_TURN_RADIUS_M = 10.0
_MAX_STEERING_RAD = 1.4
_MAX_SPEED_MPS = 2.0
_STEERING_RULE_TOLERANCE = 1.0e-9   # equality of two three-decimal values
# REP 103 optical frame (x right, y down, z forward) from the body-aligned camera_link
# (x forward, y left, z up). The simulator's URDF has the same joint.
OPTICAL_RPY = (-1.5707963267948966, 0.0, -1.5707963267948966)
# Sanity caps for the bias learner (the same ones the sensor_bridge node enforces): a longer
# dwell or window is a typo, and a larger guard would no longer detect rotation.
_MAX_BIAS_SECONDS = 600.0
_MAX_ROTATION_GUARD = 1.0
# Absolute ROS topic name: tokens start with a letter or underscore, as rcl requires.
_TOPIC = re.compile(r'/[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*')
_STATE_SIZE = 15
_MAX_QUEUE = 1000
# Sanity caps for the standstill tolerance: more counts per frame (10 counts in 10 ms is
# 1.5 cm/s) or per window is the car rolling, not encoder noise.
_MAX_STANDSTILL_DELTA = 10
_MAX_STANDSTILL_NET = 100
_MAX_WHEEL_GAP_S = 1.0
# Longest period of the vehicle_link report that the wheel stream is stale (the node enforces
# the same cap): the authority treats motion feedback as stale after 0.35 s on its own.
_MAX_STALE_REPORT_PERIOD_MS = 10000
# A gyro scale factor outside this range is a typo, not a calibration (the same range the
# sensor_bridge node enforces).
_GYRO_SCALE_RANGE = (0.8, 1.25)
# Sanity caps for the car outline (the car is well under a metre long) and the local costmap
# (a window above 50 m or a cell finer than 1 cm is a typo, not a choice).
_MAX_FOOTPRINT_EXTENT_M = 1.0
_MAX_COSTMAP_WINDOW_M = 50
_MAX_COSTMAP_RESOLUTION_M = 1.0
_MAX_COSTMAP_RATE_HZ = 100.0
_MAX_COSTMAP_SECONDS = 10.0
_MAX_COSTMAP_RANGE_M = 100.0
_MAX_COSTMAP_PADDING_M = 0.5
_MAX_COSTMAP_INFLATION_M = 5.0
_MAX_COSTMAP_SCALING = 100.0

# The topics sensor_bridge publishes. The EKF reads exactly these, so they are constants rather
# than profile fields: a profile edit could otherwise point the filter at a topic nobody
# publishes. test_physical_sensors_launch.py checks them against the bridge source.
WHEEL_TOPIC = '/wheel/twist'
IMU_TOPIC = '/imu/data_raw'


class _StrictLoader(yaml.SafeLoader):
    """SafeLoader that refuses duplicate mapping keys instead of keeping the last."""

    def construct_mapping(self, node, deep=False):
        seen = set()
        for key_node, _ in node.value:
            key = self.construct_object(key_node, deep=True)
            if key in seen:
                raise ValueError(f'duplicate key {key!r} (line {key_node.start_mark.line + 1})')
            seen.add(key)
        return super().construct_mapping(node, deep)


def _keys(data, required, source):
    if not isinstance(data, dict):
        raise ValueError(f'{source}: expected a mapping')
    problems = []
    if missing := required - data.keys():
        problems.append(f'missing keys {sorted(missing)}')
    if unknown := data.keys() - required:
        problems.append(f'unknown keys {sorted(map(repr, unknown))}')
    if problems:
        raise ValueError(f'{source}: {", ".join(problems)}')


def _text(value, field):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f'{field}: expected a nonempty string, got {value!r}')
    return value.strip()


def _provenance(value, field):
    text = _text(value, field) if isinstance(value, str) else ''
    if len(' '.join(text.split())) < _MIN_PROVENANCE or _PLACEHOLDER.search(text):
        raise ValueError(f'{field}: expected a real provenance statement, got {value!r}')
    return ' '.join(text.split())


def _number(value, field, *, positive=False, nonnegative=False):
    if (type(value) not in (int, float) or not isfinite(value) or (positive and value <= 0)
            or (nonnegative and value < 0)):
        kind = 'positive ' if positive else 'non-negative ' if nonnegative else ''
        raise ValueError(f'{field}: expected a {kind}finite number, got {value!r}')
    return float(value)


def _bounded_number(value, field, upper):
    """A finite number in (0, upper]; returns it as a float."""
    number = _number(value, field, positive=True)
    if number > upper:
        raise ValueError(f'{field}: expected a number in (0, {upper:g}], got {value!r}')
    return number


def _vector(values, field, *, positive=False):
    if not isinstance(values, list) or len(values) != 3:
        raise ValueError(f'{field}: expected three numbers, got {values!r}')
    return [_number(item, f'{field}[{index}]', positive=positive)
            for index, item in enumerate(values)]


def _scale_vector(values, field):
    """Three finite scale factors, each within _GYRO_SCALE_RANGE."""
    low, high = _GYRO_SCALE_RANGE
    scale = _vector(values, field)
    for index, item in enumerate(scale):
        if not low <= item <= high:
            raise ValueError(f'{field}[{index}]: expected a number in [{low:g}, {high:g}], '
                             f'got {values[index]!r}')
    return scale


def _flag(value, field):
    if type(value) is not bool:
        raise ValueError(f'{field}: expected true or false, got {value!r}')
    return value


def _count(value, field):
    if type(value) is not int or value <= 0:
        raise ValueError(f'{field}: expected a positive integer, got {value!r}')
    return value


def _small_count(value, field, upper):
    """An integer in [0, upper]: zero is a legal (strict) tolerance."""
    if type(value) is not int or not 0 <= value <= upper:
        raise ValueError(f'{field}: expected an integer in [0, {upper}], got {value!r}')
    return value


def _bounded_count(value, field, upper):
    if type(value) is not int or not 0 < value <= upper:
        raise ValueError(f'{field}: expected an integer in (0, {upper}], got {value!r}')
    return value


def _topic(value, field):
    if not isinstance(value, str) or not _TOPIC.fullmatch(value):
        raise ValueError(f'{field}: expected an absolute topic name like /wheel/twist, '
                         f'got {value!r}')
    return value


def _covariance(values, field):
    """The 15 diagonal entries of an EKF covariance matrix: finite and non-negative."""
    if not isinstance(values, list) or len(values) != _STATE_SIZE:
        raise ValueError(f'{field}: expected {_STATE_SIZE} numbers, got {values!r}')
    return [_number(item, f'{field}[{index}]', nonnegative=True)
            for index, item in enumerate(values)]


def _device(value, field):
    path = _text(value, field)
    name = path[len(_BY_ID):]
    if not path.startswith(_BY_ID) or not name or '/' in name or name in ('.', '..'):
        raise ValueError(f'{field}: expected a {_BY_ID}<name> path, got {value!r}')
    return path


def _vehicle(vehicle):
    """The steering geometry group. The limit must follow from the wheelbase and the wider lock."""
    _keys(vehicle, {'wheelbase_m', 'turning_radius_left_m', 'turning_radius_right_m',
                    'min_turn_radius_m', 'max_steering_rad', 'provenance'}, 'vehicle')
    result = {
        'wheelbase_m': _bounded_number(
            vehicle['wheelbase_m'], 'vehicle.wheelbase_m', _MAX_WHEELBASE_M),
        'turning_radius_left_m': _bounded_number(
            vehicle['turning_radius_left_m'], 'vehicle.turning_radius_left_m',
            _MAX_TURN_RADIUS_M),
        'turning_radius_right_m': _bounded_number(
            vehicle['turning_radius_right_m'], 'vehicle.turning_radius_right_m',
            _MAX_TURN_RADIUS_M),
        'min_turn_radius_m': _bounded_number(
            vehicle['min_turn_radius_m'], 'vehicle.min_turn_radius_m', _MAX_TURN_RADIUS_M),
        'max_steering_rad': _bounded_number(
            vehicle['max_steering_rad'], 'vehicle.max_steering_rad', _MAX_STEERING_RAD),
        'provenance': _provenance(vehicle['provenance'], 'vehicle.provenance'),
    }
    # One rule (uamc_bringup.steering_limits): the limit is atan(wheelbase / the wider lock radius)
    # rounded DOWN, and the minimum radius is what that limit means, rounded UP. Both therefore
    # stay inside the measured lock; the adapter's calibration check has no tolerance.
    widest = max(result['turning_radius_left_m'], result['turning_radius_right_m'])
    limit = steering_limit_for_radius(result['wheelbase_m'], widest)
    if abs(result['max_steering_rad'] - limit) > _STEERING_RULE_TOLERANCE:
        raise ValueError(
            f'vehicle.max_steering_rad: must be atan(wheelbase_m / the wider lock radius {widest:g}) '
            f'rounded down to three decimals = {limit:.3f}, '
            f'got {vehicle["max_steering_rad"]!r}')
    radius = radius_for_steering_limit(result['wheelbase_m'], result['max_steering_rad'])
    if abs(result['min_turn_radius_m'] - radius) > _STEERING_RULE_TOLERANCE:
        raise ValueError(
            f'vehicle.min_turn_radius_m: must be wheelbase_m / tan(max_steering_rad) rounded up '
            f'to three decimals = {radius:.3f}, got {vehicle["min_turn_radius_m"]!r}')
    return result


def _actuator(actuator):
    """The actuator calibration file the physical launch gives the adapter, and the speed cap."""
    _keys(actuator, {'calibration_file', 'max_speed_mps', 'provenance'}, 'actuator')
    calibration_file = actuator['calibration_file']
    if (not isinstance(calibration_file, str) or '://' in calibration_file
            or Path(calibration_file).suffix not in ('.yaml', '.yml')):
        raise ValueError(f'actuator.calibration_file: expected a .yaml or .yml file path, '
                         f'absolute or relative to the profile file, got {calibration_file!r}')
    return {
        'calibration_file': calibration_file,
        'max_speed_mps': _bounded_number(
            actuator['max_speed_mps'], 'actuator.max_speed_mps', _MAX_SPEED_MPS),
        'provenance': _provenance(actuator['provenance'], 'actuator.provenance'),
    }


def validate(data):
    """Return a normalized copy of a parsed profile, or raise ValueError."""
    _keys(data, {'profile_revision', 'mounts', 'camera', 'perception', 'vehicle', 'actuator', 'wheel', 'imu_noise', 'imu_calibration', 'imu_bias', 'localization', 'serial',
                 'bridge', 'motion_feedback', 'lidar', 'scan_stale_timeout_s', 'footprint',
                 'local_costmap'},
          'physical profile')
    result = {'profile_revision': _text(data['profile_revision'], 'profile_revision')}

    mounts = data['mounts']
    _keys(mounts, {'imu_link', 'laser_link', 'camera_link'}, 'mounts')
    result['mounts'] = {}
    for name, mount in mounts.items():
        field = f'mounts.{name}'
        _keys(mount, {'xyz', 'rpy', 'provenance'}, field)
        result['mounts'][name] = {
            'xyz': _vector(mount['xyz'], f'{field}.xyz'),
            'rpy': _vector(mount['rpy'], f'{field}.rpy'),
            'provenance': _provenance(mount['provenance'], f'{field}.provenance'),
        }

    camera = data['camera']
    _keys(camera, {'device', 'width', 'height', 'pixel_format', 'framerate', 'frame_id',
                   'camera_name', 'calibration_file', 'provenance'}, 'camera')
    if (not isinstance(camera['device'], str)
            or not _VIDEO_DEVICE.fullmatch(camera['device'])):
        raise ValueError(f'camera.device: expected a plain /dev/videoN path (usb_cam cannot open '
                         f'a /dev/v4l/by-id link), got {camera["device"]!r}')
    if camera['pixel_format'] not in _CAMERA_PIXEL_FORMATS:
        raise ValueError(f'camera.pixel_format: expected one of {_CAMERA_PIXEL_FORMATS}, '
                         f'got {camera["pixel_format"]!r}')
    if camera['frame_id'] != _CAMERA_FRAME_ID:
        raise ValueError(f'camera.frame_id: must be {_CAMERA_FRAME_ID}, '
                         f'got {camera["frame_id"]!r}')
    if (not isinstance(camera['camera_name'], str)
            or not _CAMERA_NAME.fullmatch(camera['camera_name'])):
        raise ValueError(f'camera.camera_name: expected letters, digits and underscores, '
                         f'got {camera["camera_name"]!r}')
    calibration_file = camera['calibration_file']
    if (not isinstance(calibration_file, str) or '://' in calibration_file
            or Path(calibration_file).suffix not in ('.yaml', '.yml')):
        raise ValueError(f'camera.calibration_file: expected a .yaml or .yml file path, '
                         f'absolute or relative to the profile file, got {calibration_file!r}')
    result['camera'] = {
        'device': camera['device'],
        'width': _bounded_count(camera['width'], 'camera.width', _MAX_IMAGE_SIDE),
        'height': _bounded_count(camera['height'], 'camera.height', _MAX_IMAGE_SIDE),
        'pixel_format': camera['pixel_format'],
        'framerate': _bounded_number(
            camera['framerate'], 'camera.framerate', _MAX_CAMERA_FRAMERATE),
        'frame_id': _CAMERA_FRAME_ID,
        'camera_name': camera['camera_name'],
        'calibration_file': calibration_file,
        'provenance': _provenance(camera['provenance'], 'camera.provenance'),
    }

    perception = data['perception']
    _keys(perception, {'rear_axle_height', 'lane_min_brightness', 'paint_center_spacing_m',
                       'course_mark_paint', 'provenance'}, 'perception')
    # The paint of the real track's stop lines and crosswalks. The lane node has no default for it
    # (T8f-a): the colour detector sees nothing on white paint, so the car says which it means.
    if perception['course_mark_paint'] not in ('white', 'colour'):
        raise ValueError(
            f"perception.course_mark_paint: expected 'white' or 'colour', got {perception['course_mark_paint']!r}")
    result['perception'] = {
        'rear_axle_height': _bounded_number(
            perception['rear_axle_height'], 'perception.rear_axle_height',
            _MAX_REAR_AXLE_HEIGHT_M),
        'lane_min_brightness': _bounded_count(
            perception['lane_min_brightness'], 'perception.lane_min_brightness', 255),
        'paint_center_spacing_m': _bounded_number(
            perception['paint_center_spacing_m'], 'perception.paint_center_spacing_m',
            _MAX_PAINT_SPACING_M),
        'course_mark_paint': perception['course_mark_paint'],
        'provenance': _provenance(perception['provenance'], 'perception.provenance'),
    }

    result['vehicle'] = _vehicle(data['vehicle'])
    result['actuator'] = _actuator(data['actuator'])

    wheel = data['wheel']
    _keys(wheel, {'forward_sign', 'm_per_count', 'speed_sigma_mps', 'speed_relative_sigma',
                  'lateral_sigma_mps', 'provenance'}, 'wheel')
    if type(wheel['forward_sign']) is not int or wheel['forward_sign'] not in (-1, 1):
        raise ValueError(f'wheel.forward_sign: expected 1 or -1, got {wheel["forward_sign"]!r}')
    result['wheel'] = {
        'forward_sign': wheel['forward_sign'],
        'm_per_count': _number(wheel['m_per_count'], 'wheel.m_per_count', positive=True),
        'speed_sigma_mps': _number(
            wheel['speed_sigma_mps'], 'wheel.speed_sigma_mps', positive=True),
        'speed_relative_sigma': _number(
            wheel['speed_relative_sigma'], 'wheel.speed_relative_sigma', nonnegative=True),
        'lateral_sigma_mps': _number(
            wheel['lateral_sigma_mps'], 'wheel.lateral_sigma_mps', positive=True),
        'provenance': _provenance(wheel['provenance'], 'wheel.provenance'),
    }

    noise = data['imu_noise']
    _keys(noise, {'gyro_sigma_rad_s', 'accel_sigma_m_s2', 'provenance'}, 'imu_noise')
    result['imu_noise'] = {
        'gyro_sigma_rad_s': _vector(
            noise['gyro_sigma_rad_s'], 'imu_noise.gyro_sigma_rad_s', positive=True),
        'accel_sigma_m_s2': _vector(
            noise['accel_sigma_m_s2'], 'imu_noise.accel_sigma_m_s2', positive=True),
        'provenance': _provenance(noise['provenance'], 'imu_noise.provenance'),
    }

    calibration = data['imu_calibration']
    _keys(calibration, {'gyro_scale', 'provenance'}, 'imu_calibration')
    result['imu_calibration'] = {
        'gyro_scale': _scale_vector(calibration['gyro_scale'], 'imu_calibration.gyro_scale'),
        'provenance': _provenance(calibration['provenance'], 'imu_calibration.provenance'),
    }

    bias = data['imu_bias']
    _keys(bias, {'enabled', 'dwell_s', 'window_s', 'rotation_guard_rad_s', 'blend',
                 'standstill_max_delta_counts', 'standstill_max_net_counts', 'max_wheel_gap_s',
                 'provenance'}, 'imu_bias')
    result['imu_bias'] = {
        'enabled': _flag(bias['enabled'], 'imu_bias.enabled'),
        'dwell_s': _bounded_number(bias['dwell_s'], 'imu_bias.dwell_s', _MAX_BIAS_SECONDS),
        'window_s': _bounded_number(bias['window_s'], 'imu_bias.window_s', _MAX_BIAS_SECONDS),
        'rotation_guard_rad_s': _bounded_number(
            bias['rotation_guard_rad_s'], 'imu_bias.rotation_guard_rad_s', _MAX_ROTATION_GUARD),
        'blend': _bounded_number(bias['blend'], 'imu_bias.blend', 1.0),
        'standstill_max_delta_counts': _small_count(
            bias['standstill_max_delta_counts'], 'imu_bias.standstill_max_delta_counts',
            _MAX_STANDSTILL_DELTA),
        'standstill_max_net_counts': _small_count(
            bias['standstill_max_net_counts'], 'imu_bias.standstill_max_net_counts',
            _MAX_STANDSTILL_NET),
        'max_wheel_gap_s': _bounded_number(
            bias['max_wheel_gap_s'], 'imu_bias.max_wheel_gap_s', _MAX_WHEEL_GAP_S),
        'provenance': _provenance(bias['provenance'], 'imu_bias.provenance'),
    }

    localization = data['localization']
    _keys(localization, {
        'frequency', 'sensor_timeout', 'two_d_mode', 'predict_to_current_time',
        'dynamic_process_noise_covariance', 'print_diagnostics', 'odometry_topic',
        'wheel_queue_size', 'imu_queue_size', 'process_noise_covariance',
        'initial_estimate_covariance', 'provenance'}, 'localization')
    result['localization'] = {
        'frequency': _number(
            localization['frequency'], 'localization.frequency', positive=True),
        'sensor_timeout': _number(
            localization['sensor_timeout'], 'localization.sensor_timeout', positive=True),
        'two_d_mode': _flag(localization['two_d_mode'], 'localization.two_d_mode'),
        'predict_to_current_time': _flag(
            localization['predict_to_current_time'], 'localization.predict_to_current_time'),
        'dynamic_process_noise_covariance': _flag(
            localization['dynamic_process_noise_covariance'],
            'localization.dynamic_process_noise_covariance'),
        'print_diagnostics': _flag(
            localization['print_diagnostics'], 'localization.print_diagnostics'),
        'odometry_topic': _topic(
            localization['odometry_topic'], 'localization.odometry_topic'),
        'wheel_queue_size': _bounded_count(
            localization['wheel_queue_size'], 'localization.wheel_queue_size', _MAX_QUEUE),
        'imu_queue_size': _bounded_count(
            localization['imu_queue_size'], 'localization.imu_queue_size', _MAX_QUEUE),
        'process_noise_covariance': _covariance(
            localization['process_noise_covariance'], 'localization.process_noise_covariance'),
        'initial_estimate_covariance': _covariance(
            localization['initial_estimate_covariance'],
            'localization.initial_estimate_covariance'),
        'provenance': _provenance(localization['provenance'], 'localization.provenance'),
    }
    if result['localization']['odometry_topic'] in (WHEEL_TOPIC, IMU_TOPIC):
        raise ValueError(
            f'localization.odometry_topic: must not be an input topic ({WHEEL_TOPIC}, {IMU_TOPIC})')

    serial = data['serial']
    _keys(serial, {'esp32', 'esp32_baud', 'lidar', 'provenance'}, 'serial')
    result['serial'] = {
        'esp32': _device(serial['esp32'], 'serial.esp32'),
        'esp32_baud': _count(serial['esp32_baud'], 'serial.esp32_baud'),
        'lidar': _device(serial['lidar'], 'serial.lidar'),
        'provenance': _provenance(serial['provenance'], 'serial.provenance'),
    }
    if result['serial']['esp32'] == result['serial']['lidar']:
        raise ValueError('serial: esp32 and lidar need distinct devices')

    bridge = data['bridge']
    _keys(bridge, {'stale_timeout_ms', 'max_line_bytes', 'reopen_interval_ms', 'settle_ms',
           'provenance'},
          'bridge')
    max_line = bridge['max_line_bytes']
    if type(max_line) is not int or not 32 <= max_line <= 4096:
        raise ValueError(f'bridge.max_line_bytes: expected an integer in [32, 4096], got {max_line!r}')
    result['bridge'] = {
        'stale_timeout_ms': _bounded_count(
            bridge['stale_timeout_ms'], 'bridge.stale_timeout_ms', 60000),
        'max_line_bytes': max_line,
        'reopen_interval_ms': _bounded_count(
            bridge['reopen_interval_ms'], 'bridge.reopen_interval_ms', 60000),
        'settle_ms': _bounded_count(bridge['settle_ms'], 'bridge.settle_ms', 10000),
        'provenance': _provenance(bridge['provenance'], 'bridge.provenance'),
    }

    feedback = data['motion_feedback']
    _keys(feedback, {'stale_report_period_ms', 'provenance'}, 'motion_feedback')
    result['motion_feedback'] = {
        'stale_report_period_ms': _bounded_count(
            feedback['stale_report_period_ms'], 'motion_feedback.stale_report_period_ms',
            _MAX_STALE_REPORT_PERIOD_MS),
        'provenance': _provenance(feedback['provenance'], 'motion_feedback.provenance'),
    }

    lidar = data['lidar']
    _keys(lidar, {'enabled', 'baud', 'scan_mode', 'angle_compensate', 'frame_id', 'provenance'},
          'lidar')
    if lidar['frame_id'] != 'laser_link':
        raise ValueError(f'lidar.frame_id: must be laser_link, got {lidar["frame_id"]!r}')
    result['lidar'] = {
        'enabled': _flag(lidar['enabled'], 'lidar.enabled'),
        'baud': _count(lidar['baud'], 'lidar.baud'),
        'scan_mode': _text(lidar['scan_mode'], 'lidar.scan_mode'),
        'angle_compensate': _flag(lidar['angle_compensate'], 'lidar.angle_compensate'),
        'frame_id': 'laser_link',
        'provenance': _provenance(lidar['provenance'], 'lidar.provenance'),
    }

    footprint = data['footprint']
    _keys(footprint, {'front', 'rear', 'left', 'right', 'provenance'}, 'footprint')
    # Distances from base_link (the rear-axle centre) to each side of the outline, all positive,
    # so the rectangle always encloses base_link.
    result['footprint'] = {
        side: _bounded_number(footprint[side], f'footprint.{side}', _MAX_FOOTPRINT_EXTENT_M)
        for side in ('front', 'rear', 'left', 'right')}
    result['footprint']['provenance'] = _provenance(
        footprint['provenance'], 'footprint.provenance')

    costmap = data['local_costmap']
    _keys(costmap, {
        'width_m', 'height_m', 'resolution_m', 'update_frequency_hz', 'publish_frequency_hz',
        'transform_tolerance_s', 'footprint_padding_m', 'obstacle_max_range_m',
        'raytrace_max_range_m', 'obstacle_min_range_m', 'raytrace_min_range_m',
        'expected_update_rate_s', 'inflation_radius_m', 'cost_scaling_factor', 'provenance'},
        'local_costmap')
    result['local_costmap'] = {
        # The node declares the window size as an integer number of metres.
        'width_m': _bounded_count(
            costmap['width_m'], 'local_costmap.width_m', _MAX_COSTMAP_WINDOW_M),
        'height_m': _bounded_count(
            costmap['height_m'], 'local_costmap.height_m', _MAX_COSTMAP_WINDOW_M),
        'resolution_m': _bounded_number(
            costmap['resolution_m'], 'local_costmap.resolution_m', _MAX_COSTMAP_RESOLUTION_M),
        'update_frequency_hz': _bounded_number(
            costmap['update_frequency_hz'], 'local_costmap.update_frequency_hz',
            _MAX_COSTMAP_RATE_HZ),
        'publish_frequency_hz': _bounded_number(
            costmap['publish_frequency_hz'], 'local_costmap.publish_frequency_hz',
            _MAX_COSTMAP_RATE_HZ),
        'transform_tolerance_s': _bounded_number(
            costmap['transform_tolerance_s'], 'local_costmap.transform_tolerance_s',
            _MAX_COSTMAP_SECONDS),
        'footprint_padding_m': _number(
            costmap['footprint_padding_m'], 'local_costmap.footprint_padding_m', nonnegative=True),
        'obstacle_max_range_m': _bounded_number(
            costmap['obstacle_max_range_m'], 'local_costmap.obstacle_max_range_m',
            _MAX_COSTMAP_RANGE_M),
        'raytrace_max_range_m': _bounded_number(
            costmap['raytrace_max_range_m'], 'local_costmap.raytrace_max_range_m',
            _MAX_COSTMAP_RANGE_M),
        'obstacle_min_range_m': _number(
            costmap['obstacle_min_range_m'], 'local_costmap.obstacle_min_range_m',
            nonnegative=True),
        'raytrace_min_range_m': _number(
            costmap['raytrace_min_range_m'], 'local_costmap.raytrace_min_range_m',
            nonnegative=True),
        'expected_update_rate_s': _bounded_number(
            costmap['expected_update_rate_s'], 'local_costmap.expected_update_rate_s',
            _MAX_COSTMAP_SECONDS),
        'inflation_radius_m': _bounded_number(
            costmap['inflation_radius_m'], 'local_costmap.inflation_radius_m',
            _MAX_COSTMAP_INFLATION_M),
        'cost_scaling_factor': _bounded_number(
            costmap['cost_scaling_factor'], 'local_costmap.cost_scaling_factor',
            _MAX_COSTMAP_SCALING),
        'provenance': _provenance(costmap['provenance'], 'local_costmap.provenance'),
    }
    if result['local_costmap']['footprint_padding_m'] > _MAX_COSTMAP_PADDING_M:
        raise ValueError(
            'local_costmap.footprint_padding_m: expected a number in '
            f'[0, {_MAX_COSTMAP_PADDING_M:g}], got {costmap["footprint_padding_m"]!r}')
    for kind in ('obstacle', 'raytrace'):
        low, high = (result['local_costmap'][f'{kind}_{end}_range_m'] for end in ('min', 'max'))
        if low >= high:
            raise ValueError(f'local_costmap.{kind}_min_range_m: must be below '
                             f'{kind}_max_range_m ({high:g}), got {low:g}')

    result['scan_stale_timeout_s'] = _number(
        data['scan_stale_timeout_s'], 'scan_stale_timeout_s', positive=True)
    return result


def load_text(text):
    try:
        return validate(yaml.load(text, Loader=_StrictLoader))
    except yaml.YAMLError as error:
        raise ValueError(f'invalid YAML: {error}') from error


def load_path(path):
    path = Path(path)
    try:
        return load_text(path.read_text())
    except (OSError, ValueError) as error:
        raise ValueError(f'{path}: {error}') from error


def camera_calibration_path(profile, profile_path):
    """The camera calibration file the profile names: absolute, or next to the profile file."""
    name = Path(profile['camera']['calibration_file'])
    return name if name.is_absolute() else Path(profile_path).parent / name


def actuator_calibration_path(profile, profile_path):
    """The actuator calibration file the profile names: absolute, or next to the profile file."""
    name = Path(profile['actuator']['calibration_file'])
    return name if name.is_absolute() else Path(profile_path).parent / name


def load_camera_calibration(profile, profile_path):
    """Read the calibration the profile names and check it describes this camera.

    The profile loader does not need the file (the sensors-only launch has no camera), so a
    launch that starts the camera calls this first. Raises ValueError if the file is missing,
    malformed, for another image size, or for another camera name.
    """
    camera = profile['camera']
    info = read_camera_info(camera_calibration_path(profile, profile_path))
    if (info['width'], info['height']) != (camera['width'], camera['height']):
        raise ValueError(
            f'camera calibration image size {info["width"]}x{info["height"]} does not match '
            f'camera.width x camera.height {camera["width"]}x{camera["height"]}')
    if info['camera_name'] != camera['camera_name']:
        raise ValueError(
            f'camera calibration camera_name {info["camera_name"]!r} does not match '
            f'camera.camera_name {camera["camera_name"]!r}')
    return info


def static_tf_urdf(profile):
    """URDF whose fixed joints are the profile's base_link mounts (one static TF owner)."""
    lines = ['<?xml version="1.0"?>', '<robot name="uamc_physical">', '  <link name="base_link"/>']
    for name, mount in profile['mounts'].items():
        xyz = ' '.join(repr(value) for value in mount['xyz'])
        rpy = ' '.join(repr(value) for value in mount['rpy'])
        lines += [
            f'  <link name="{name}"/>',
            f'  <joint name="base_link_to_{name}" type="fixed">',
            '    <parent link="base_link"/>',
            f'    <child link="{name}"/>',
            f'    <origin xyz="{xyz}" rpy="{rpy}"/>',
            '  </joint>',
        ]
    if 'camera_link' in profile['mounts']:
        # The optical frame is the camera frame lane_perception looks up (REP 103).
        optical = profile['camera']['frame_id']
        rpy = ' '.join(repr(value) for value in OPTICAL_RPY)
        lines += [
            f'  <link name="{optical}"/>',
            f'  <joint name="camera_link_to_{optical}" type="fixed">',
            '    <parent link="camera_link"/>',
            f'    <child link="{optical}"/>',
            f'    <origin xyz="0 0 0" rpy="{rpy}"/>',
            '  </joint>',
        ]
    lines.append('</robot>')
    return '\n'.join(lines) + '\n'
