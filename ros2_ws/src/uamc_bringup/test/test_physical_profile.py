"""Strict loading of the physical vehicle profile."""

from copy import deepcopy
import math
from pathlib import Path

import pytest
import yaml

from uamc_bringup.physical_profile import IMU_TOPIC, WHEEL_TOPIC, load_path, load_text, validate


PROFILE = Path(__file__).resolve().parents[1] / 'config/physical_vehicle.yaml'


@pytest.fixture
def raw():
    return yaml.safe_load(PROFILE.read_text())


def test_shipped_profile_carries_measured_values(raw):
    profile = load_path(PROFILE)
    # Literals come from the commissioning and inspection records, not the YAML.
    assert profile['mounts']['imu_link']['rpy'] == [0.0, 0.0, -1.5707963267948966]
    assert profile['mounts']['laser_link']['xyz'] == [0.210, 0.0, 0.133]
    assert profile['profile_revision'] == 'physical-2026-12-10-10'
    camera_mount = profile['mounts']['camera_link']
    assert camera_mount['xyz'] == [0.235, 0.0, 0.163]
    # Pitch is the simulator's assumed 0.30 rad until the T9 floor-board measurement replaces it.
    assert camera_mount['rpy'] == [0.0, 0.30, 0.0]
    assert 'PROVISIONAL' in camera_mount['provenance']
    camera = profile['camera']
    assert {key: value for key, value in camera.items() if key != 'provenance'} == {
        'device': '/dev/video0', 'width': 640, 'height': 480, 'pixel_format': 'mjpeg2rgb',
        'framerate': 30.0, 'frame_id': 'camera_optical_frame', 'camera_name': 'uamc_camera',
        'calibration_file': 'camera_calibration.yaml'}
    assert 'by-id' in camera['provenance']
    perception = profile['perception']
    assert {key: value for key, value in perception.items() if key != 'provenance'} == {
        'rear_axle_height': 0.042, 'lane_min_brightness': 145, 'paint_center_spacing_m': 0.37,
        'course_mark_paint': 'white'}
    assert type(perception['lane_min_brightness']) is int
    # A6-phys D9: literals from the A4 hand measurements (0.341 m left, 0.410 m right lock radius
    # of the rear-axle middle), not copied from the YAML. The limit is atan(0.232 / 0.410) =
    # 0.51493 rad rounded DOWN to 0.514 (0.515 would be tighter than the measured lock), and the
    # radius that limit means, 0.232 / tan(0.514) = 0.41089 m, rounded UP to 0.411.
    vehicle = profile['vehicle']
    assert {key: value for key, value in vehicle.items() if key != 'provenance'} == {
        'wheelbase_m': 0.232, 'turning_radius_left_m': 0.341, 'turning_radius_right_m': 0.410,
        'min_turn_radius_m': 0.411, 'max_steering_rad': 0.514}
    assert vehicle['max_steering_rad'] <= math.atan(0.232 / 0.410)
    assert vehicle['min_turn_radius_m'] >= 0.232 / math.tan(vehicle['max_steering_rad'])
    assert 'MEASURED' in vehicle['provenance']
    # A6-phys T6: the calibration file the physical launch hands to vehicle_link, and the speed cap
    # (the simulator's and the adapter's 0.24 m/s, chosen, until T10 measures the ESC).
    actuator = profile['actuator']
    assert {key: value for key, value in actuator.items() if key != 'provenance'} == {
        'calibration_file': 'actuator_calibration.yaml', 'max_speed_mps': 0.24}
    assert 'CHOSEN' in actuator['provenance']
    assert profile['wheel']['forward_sign'] == -1
    assert profile['wheel']['m_per_count'] == 1.4551e-5
    assert profile['wheel']['speed_sigma_mps'] == 0.01
    assert profile['wheel']['speed_relative_sigma'] == 0.03
    assert profile['wheel']['lateral_sigma_mps'] == 0.05
    assert 'CHOSEN' in profile['wheel']['provenance']
    assert profile['bridge'] == {
        'stale_timeout_ms': 500, 'max_line_bytes': 128, 'reopen_interval_ms': 1000,
        'settle_ms': 200,
        'provenance': profile['bridge']['provenance']}
    assert profile['motion_feedback'] == {
        'stale_report_period_ms': 50,
        'provenance': profile['motion_feedback']['provenance']}
    assert 'CHOSEN' in profile['motion_feedback']['provenance']
    assert profile['imu_bias'] == {
        'enabled': True, 'dwell_s': 1.0, 'window_s': 2.0, 'rotation_guard_rad_s': 0.02,
        'blend': 0.2, 'standstill_max_delta_counts': 1, 'standstill_max_net_counts': 2,
        'max_wheel_gap_s': 0.05, 'provenance': profile['imu_bias']['provenance']}
    assert 'CHOSEN' in profile['imu_bias']['provenance']
    assert profile['imu_calibration']['gyro_scale'] == [1.0, 1.0, 1.07]
    assert 'MEASURED' in profile['imu_calibration']['provenance']
    ekf = profile['localization']
    assert (ekf['frequency'], ekf['sensor_timeout'], ekf['two_d_mode']) == (50.0, 0.1, True)
    assert ekf['odometry_topic'] == '/odometry/filtered'
    # The input topics are the bridge's, fixed in code and not profile fields.
    assert 'wheel_topic' not in ekf and 'imu_topic' not in ekf
    assert (WHEEL_TOPIC, IMU_TOPIC) == ('/wheel/twist', '/imu/data_raw')
    # Wheel noise (tuned from T4 data) and process noise: the unmeasured accelerations are
    # pinned at zero so nothing unmeasured can diffuse.
    assert ekf['process_noise_covariance'][12:] == [0.0, 0.0, 0.0]
    assert len(ekf['process_noise_covariance']) == len(ekf['initial_estimate_covariance']) == 15
    assert 'CHOSEN' in ekf['provenance']
    assert profile['imu_noise']['gyro_sigma_rad_s'] == [0.0013, 0.0015, 0.0011]
    assert profile['imu_noise']['accel_sigma_m_s2'] == [0.014, 0.020, 0.023]
    assert profile['serial']['esp32'].startswith('/dev/serial/by-id/usb-1a86_')
    assert profile['serial']['lidar'].startswith('/dev/serial/by-id/usb-Silicon_Labs_')
    assert profile['lidar'] == {
        'enabled': True, 'baud': 460800, 'scan_mode': 'Standard',
        'angle_compensate': True, 'frame_id': 'laser_link',
        'provenance': profile['lidar']['provenance'],
    }
    assert profile['footprint'] == {
        'front': 0.281, 'rear': 0.049, 'left': 0.1025, 'right': 0.1025,
        'provenance': profile['footprint']['provenance']}
    assert 'MEASURED' in profile['footprint']['provenance']
    costmap = profile['local_costmap']
    assert {key: value for key, value in costmap.items() if key != 'provenance'} == {
        'width_m': 3, 'height_m': 3, 'resolution_m': 0.05, 'update_frequency_hz': 5.0,
        'publish_frequency_hz': 2.0, 'transform_tolerance_s': 0.3, 'footprint_padding_m': 0.02,
        'obstacle_max_range_m': 2.5, 'raytrace_max_range_m': 3.0, 'obstacle_min_range_m': 0.15,
        'raytrace_min_range_m': 0.15, 'expected_update_rate_s': 0.3,
        'inflation_radius_m': 0.25, 'cost_scaling_factor': 8.0}
    assert type(costmap['width_m']) is int and type(costmap['height_m']) is int
    assert 'CHOSEN' in costmap['provenance']
    assert profile == validate(raw)


def test_bias_numbers_become_doubles_and_blend_of_one_is_allowed(raw):
    raw['imu_bias'].update(dwell_s=1, window_s=2, rotation_guard_rad_s=1, blend=1, max_wheel_gap_s=1)
    bias = validate(raw)['imu_bias']
    assert bias['blend'] == 1.0
    assert all(type(bias[key]) is float for key in
               ('dwell_s', 'window_s', 'rotation_guard_rad_s', 'blend', 'max_wheel_gap_s'))


def test_gyro_scale_bounds_are_inclusive_and_integers_become_doubles(raw):
    raw['imu_calibration']['gyro_scale'] = [1, 0.8, 1.25]
    scale = validate(raw)['imu_calibration']['gyro_scale']
    assert scale == [1.0, 0.8, 1.25] and all(type(v) is float for v in scale)


def test_strict_standstill_tolerance_of_zero_counts_is_allowed(raw):
    raw['imu_bias'].update(standstill_max_delta_counts=0, standstill_max_net_counts=0)
    bias = validate(raw)['imu_bias']
    assert (bias['standstill_max_delta_counts'], bias['standstill_max_net_counts']) == (0, 0)


def test_covariance_zeros_and_integers_are_accepted_as_doubles(raw):
    raw['localization']['process_noise_covariance'] = [0] * 15
    raw['localization']['initial_estimate_covariance'] = [1] * 15
    ekf = validate(raw)['localization']
    assert ekf['process_noise_covariance'] == [0.0] * 15
    assert all(type(item) is float for item in ekf['initial_estimate_covariance'])


def test_rejects_duplicate_localization_key():
    text = PROFILE.read_text().replace(
        '  frequency: 50.0\n', '  frequency: 50.0\n  frequency: 25.0\n')
    assert text != PROFILE.read_text()
    with pytest.raises(ValueError, match='duplicate key'):
        load_text(text)


def test_integers_become_doubles(raw):
    raw['mounts']['imu_link']['xyz'] = [0, 0, 0]
    value = validate(raw)['mounts']['imu_link']['xyz']
    assert value == [0.0, 0.0, 0.0] and all(type(item) is float for item in value)


def test_rejects_unknown_key(raw):
    raw['wheel']['extra'] = 1
    with pytest.raises(ValueError, match="wheel.*unknown keys"):
        validate(raw)


def test_rejects_unknown_top_level_key(raw):
    raw['sim_override'] = {}
    with pytest.raises(ValueError, match='unknown keys'):
        validate(raw)


@pytest.mark.parametrize('path', [
    ('profile_revision',), ('mounts',), ('mounts', 'laser_link'),
    ('mounts', 'laser_link', 'xyz'), ('actuator',), ('actuator', 'calibration_file'),
    ('actuator', 'max_speed_mps'), ('actuator', 'provenance'), ('vehicle',), ('vehicle', 'wheelbase_m'),
    ('vehicle', 'turning_radius_left_m'), ('vehicle', 'turning_radius_right_m'),
    ('vehicle', 'min_turn_radius_m'), ('vehicle', 'max_steering_rad'), ('vehicle', 'provenance'),
    ('wheel', 'm_per_count'), ('wheel', 'speed_sigma_mps'),
    ('wheel', 'speed_relative_sigma'), ('wheel', 'lateral_sigma_mps'), ('bridge',), ('bridge', 'stale_timeout_ms'),
    ('bridge', 'max_line_bytes'), ('bridge', 'reopen_interval_ms'), ('bridge', 'settle_ms'),
    ('imu_calibration',), ('imu_calibration', 'gyro_scale'), ('imu_calibration', 'provenance'),
    ('imu_bias',), ('imu_bias', 'enabled'), ('imu_bias', 'dwell_s'), ('imu_bias', 'window_s'),
    ('imu_bias', 'rotation_guard_rad_s'), ('imu_bias', 'blend'), ('imu_bias', 'provenance'),
    ('imu_bias', 'standstill_max_delta_counts'), ('imu_bias', 'standstill_max_net_counts'),
    ('imu_bias', 'max_wheel_gap_s'), ('localization', 'odometry_topic'),
    ('motion_feedback',), ('motion_feedback', 'stale_report_period_ms'),
    ('motion_feedback', 'provenance'),
    ('serial', 'lidar'),
    ('serial', 'esp32_baud'),
    ('footprint',), ('footprint', 'front'), ('footprint', 'rear'), ('footprint', 'left'),
    ('footprint', 'right'), ('footprint', 'provenance'),
    ('local_costmap',), ('local_costmap', 'width_m'), ('local_costmap', 'height_m'),
    ('local_costmap', 'resolution_m'), ('local_costmap', 'update_frequency_hz'),
    ('local_costmap', 'publish_frequency_hz'), ('local_costmap', 'transform_tolerance_s'),
    ('local_costmap', 'footprint_padding_m'), ('local_costmap', 'obstacle_max_range_m'),
    ('local_costmap', 'raytrace_max_range_m'), ('local_costmap', 'obstacle_min_range_m'),
    ('local_costmap', 'raytrace_min_range_m'), ('local_costmap', 'expected_update_rate_s'),
    ('local_costmap', 'inflation_radius_m'), ('local_costmap', 'cost_scaling_factor'),
    ('local_costmap', 'provenance'),
    ('lidar', 'enabled'), ('scan_stale_timeout_s',), ('imu_noise', 'provenance'),
])
def test_rejects_missing_key(raw, path):
    node = raw
    for key in path[:-1]:
        node = node[key]
    del node[path[-1]]
    with pytest.raises(ValueError, match='missing keys'):
        validate(raw)


def test_rejects_duplicate_key():
    text = PROFILE.read_text() + '\nscan_stale_timeout_s: 2.0\n'
    with pytest.raises(ValueError, match='duplicate key'):
        load_text(text)


def test_rejects_duplicate_nested_key():
    text = PROFILE.read_text().replace(
        '  forward_sign: -1\n', '  forward_sign: -1\n  forward_sign: 1\n')
    assert text != PROFILE.read_text()
    with pytest.raises(ValueError, match='duplicate key'):
        load_text(text)


@pytest.mark.parametrize('group', [
    ('mounts', 'imu_link'), ('mounts', 'laser_link'), ('mounts', 'camera_link'), ('camera',),
    ('perception',), ('wheel',), ('imu_noise',),
    ('imu_calibration',), ('serial',), ('lidar',), ('bridge',), ('imu_bias',),
    ('motion_feedback',),
    ('localization',), ('footprint',), ('local_costmap',),
])
@pytest.mark.parametrize('text', [
    '', '   ', 'TODO', 'tbd', 'Placeholder value', 'FIXME later', 'n/a', 'unknown', 'xxx', 7,
])
def test_rejects_empty_or_placeholder_provenance(raw, group, text):
    node = raw
    for key in group:
        node = node[key]
    node['provenance'] = text
    with pytest.raises(ValueError, match='provenance'):
        validate(raw)


@pytest.mark.parametrize('value', [float('nan'), float('inf'), -float('inf'), True, '0.2', None])
def test_rejects_non_finite_or_mistyped_numbers(raw, value):
    raw['mounts']['laser_link']['xyz'][0] = value
    with pytest.raises(ValueError, match='xyz'):
        validate(raw)


def test_rejects_non_finite_in_yaml_text():
    text = PROFILE.read_text().replace('m_per_count: 1.4551e-5', 'm_per_count: .nan')
    with pytest.raises(ValueError, match='m_per_count'):
        load_text(text)


@pytest.mark.parametrize('edit,match', [
    (lambda r: r['actuator'].update(extra=1), 'actuator.*unknown keys'),
    (lambda r: r['actuator'].update(max_speed_mps=0.0), 'actuator.max_speed_mps'),
    (lambda r: r['actuator'].update(max_speed_mps=-0.2), 'actuator.max_speed_mps'),
    (lambda r: r['actuator'].update(max_speed_mps=5.0), 'actuator.max_speed_mps'),
    (lambda r: r['actuator'].update(max_speed_mps=float('nan')), 'actuator.max_speed_mps'),
    (lambda r: r['actuator'].update(max_speed_mps='0.24'), 'actuator.max_speed_mps'),
    (lambda r: r['actuator'].update(calibration_file='actuator.txt'), 'actuator.calibration_file'),
    (lambda r: r['actuator'].update(calibration_file='file:///x.yaml'), 'actuator.calibration_file'),
    (lambda r: r['actuator'].update(calibration_file=3), 'actuator.calibration_file'),
    (lambda r: r['actuator'].update(provenance='TODO'), 'actuator.provenance'),
    (lambda r: r['vehicle'].update(extra=1), 'unknown keys'),
    (lambda r: r['vehicle'].update(wheelbase_m=0.0), 'vehicle.wheelbase_m'),
    (lambda r: r['vehicle'].update(wheelbase_m=-0.232), 'vehicle.wheelbase_m'),
    (lambda r: r['vehicle'].update(wheelbase_m=2.0), 'vehicle.wheelbase_m'),
    (lambda r: r['vehicle'].update(wheelbase_m=float('nan')), 'vehicle.wheelbase_m'),
    (lambda r: r['vehicle'].update(wheelbase_m='0.232'), 'vehicle.wheelbase_m'),
    (lambda r: r['vehicle'].update(turning_radius_left_m=0.0), 'turning_radius_left_m'),
    (lambda r: r['vehicle'].update(turning_radius_right_m=-0.41), 'turning_radius_right_m'),
    (lambda r: r['vehicle'].update(turning_radius_right_m=float('inf')), 'turning_radius_right_m'),
    (lambda r: r['vehicle'].update(turning_radius_left_m=50.0), 'turning_radius_left_m'),
    # The minimum radius is what the limit means, rounded up: not the tighter lock, not rounded
    # down (0.410 is shorter than the 0.514 rad limit allows), not any other number.
    (lambda r: r['vehicle'].update(min_turn_radius_m=0.341), 'min_turn_radius_m'),
    (lambda r: r['vehicle'].update(min_turn_radius_m=0.410), 'min_turn_radius_m'),
    (lambda r: r['vehicle'].update(min_turn_radius_m=0.412), 'min_turn_radius_m'),
    (lambda r: r['vehicle'].update(min_turn_radius_m=0.5), 'min_turn_radius_m'),
    (lambda r: r['vehicle'].update(min_turn_radius_m=0.0), 'min_turn_radius_m'),
    # The steering limit must follow from the wheelbase and the wider lock, rounded down.
    (lambda r: r['vehicle'].update(max_steering_rad=0.515), 'max_steering_rad'),
    (lambda r: r['vehicle'].update(max_steering_rad=0.513), 'max_steering_rad'),
    (lambda r: r['vehicle'].update(max_steering_rad=0.60), 'max_steering_rad'),
    (lambda r: r['vehicle'].update(max_steering_rad=0.50), 'max_steering_rad'),
    (lambda r: r['vehicle'].update(max_steering_rad=0.0), 'max_steering_rad'),
    (lambda r: r['vehicle'].update(max_steering_rad=-0.514), 'max_steering_rad'),
    (lambda r: r['vehicle'].update(max_steering_rad=1.5), 'max_steering_rad'),
    (lambda r: r['vehicle'].update(max_steering_rad=float('nan')), 'max_steering_rad'),
    (lambda r: r['vehicle'].update(wheelbase_m=0.30), 'max_steering_rad'),
    (lambda r: r['vehicle'].update(provenance='TODO'), 'vehicle.provenance'),
    (lambda r: r['wheel'].update(forward_sign=2), 'forward_sign'),
    (lambda r: r['wheel'].update(forward_sign=1.0), 'forward_sign'),
    (lambda r: r['wheel'].update(m_per_count=0.0), 'm_per_count'),
    (lambda r: r['wheel'].update(m_per_count=-1e-5), 'm_per_count'),
    (lambda r: r['wheel'].update(speed_sigma_mps=0.0), 'speed_sigma_mps'),
    (lambda r: r['wheel'].update(speed_relative_sigma=-0.1), 'speed_relative_sigma'),
    (lambda r: r['wheel'].update(speed_relative_sigma=float('nan')), 'speed_relative_sigma'),
    (lambda r: r['wheel'].update(lateral_sigma_mps=0.0), 'lateral_sigma_mps'),
    (lambda r: r['wheel'].update(lateral_sigma_mps=-0.05), 'lateral_sigma_mps'),
    (lambda r: r['wheel'].update(lateral_sigma_mps=float('inf')), 'lateral_sigma_mps'),
    (lambda r: r['wheel'].update(lateral_sigma_mps='0.05'), 'lateral_sigma_mps'),
    (lambda r: r['motion_feedback'].update(stale_report_period_ms=0), 'stale_report_period_ms'),
    (lambda r: r['motion_feedback'].update(stale_report_period_ms=10001), 'stale_report_period_ms'),
    (lambda r: r['motion_feedback'].update(stale_report_period_ms=0.05), 'stale_report_period_ms'),
    (lambda r: r['motion_feedback'].update(stale_report_period_ms=True), 'stale_report_period_ms'),
    (lambda r: r['bridge'].update(stale_timeout_ms=0), 'stale_timeout_ms'),
    (lambda r: r['bridge'].update(stale_timeout_ms=60001), 'stale_timeout_ms'),
    (lambda r: r['bridge'].update(max_line_bytes=16), 'max_line_bytes'),
    (lambda r: r['bridge'].update(settle_ms=0), 'settle_ms'),
    (lambda r: r['bridge'].update(settle_ms=10001), 'settle_ms'),
    (lambda r: r['bridge'].update(reopen_interval_ms=0), 'reopen_interval_ms'),
    (lambda r: r['bridge'].update(reopen_interval_ms=60001), 'reopen_interval_ms'),
    (lambda r: r['bridge'].update(reopen_interval_ms=1.5), 'reopen_interval_ms'),
    (lambda r: r['imu_noise'].update(gyro_sigma_rad_s=[0.001, 0.001]), 'gyro_sigma_rad_s'),
    (lambda r: r['imu_noise'].update(accel_sigma_m_s2=[0.0, 0.1, 0.1]), 'accel_sigma_m_s2'),
    (lambda r: r['imu_calibration'].update(gyro_scale=[1.0, 1.07]), 'gyro_scale'),
    (lambda r: r['imu_calibration'].update(gyro_scale=[1.0, 1.0, 1.0, 1.0]), 'gyro_scale'),
    (lambda r: r['imu_calibration'].update(gyro_scale=[1.0, 1.0, 0.79]), 'gyro_scale'),
    (lambda r: r['imu_calibration'].update(gyro_scale=[1.0, 1.26, 1.0]), 'gyro_scale'),
    (lambda r: r['imu_calibration'].update(gyro_scale=[0.0, 1.0, 1.0]), 'gyro_scale'),
    (lambda r: r['imu_calibration'].update(gyro_scale=[1.0, 1.0, float('nan')]), 'gyro_scale'),
    (lambda r: r['imu_calibration'].update(gyro_scale=[1.0, float('inf'), 1.0]), 'gyro_scale'),
    (lambda r: r['imu_calibration'].update(gyro_scale=[1.0, 1.0, '1.07']), 'gyro_scale'),
    (lambda r: r['imu_calibration'].update(gyro_scale=[1.0, 1.0, True]), 'gyro_scale'),
    (lambda r: r['imu_bias'].update(enabled='yes'), 'imu_bias.enabled'),
    (lambda r: r['imu_bias'].update(enabled=1), 'imu_bias.enabled'),
    (lambda r: r['imu_bias'].update(dwell_s=0.0), 'dwell_s'),
    (lambda r: r['imu_bias'].update(dwell_s=-1.0), 'dwell_s'),
    (lambda r: r['imu_bias'].update(dwell_s=601.0), 'dwell_s'),
    (lambda r: r['imu_bias'].update(dwell_s=float('nan')), 'dwell_s'),
    (lambda r: r['imu_bias'].update(window_s=0.0), 'window_s'),
    (lambda r: r['imu_bias'].update(window_s=float('inf')), 'window_s'),
    (lambda r: r['imu_bias'].update(window_s='2'), 'window_s'),
    (lambda r: r['imu_bias'].update(rotation_guard_rad_s=0.0), 'rotation_guard_rad_s'),
    (lambda r: r['imu_bias'].update(rotation_guard_rad_s=-0.02), 'rotation_guard_rad_s'),
    (lambda r: r['imu_bias'].update(rotation_guard_rad_s=1.5), 'rotation_guard_rad_s'),
    (lambda r: r['imu_bias'].update(blend=0.0), 'blend'),
    (lambda r: r['imu_bias'].update(blend=1.5), 'blend'),
    (lambda r: r['imu_bias'].update(blend=True), 'blend'),
    (lambda r: r['imu_bias'].update(standstill_max_delta_counts=-1),
     'standstill_max_delta_counts'),
    (lambda r: r['imu_bias'].update(standstill_max_delta_counts=11),
     'standstill_max_delta_counts'),
    (lambda r: r['imu_bias'].update(standstill_max_delta_counts=1.0),
     'standstill_max_delta_counts'),
    (lambda r: r['imu_bias'].update(standstill_max_delta_counts=True),
     'standstill_max_delta_counts'),
    (lambda r: r['imu_bias'].update(standstill_max_net_counts=-1), 'standstill_max_net_counts'),
    (lambda r: r['imu_bias'].update(standstill_max_net_counts=101), 'standstill_max_net_counts'),
    (lambda r: r['imu_bias'].update(standstill_max_net_counts='2'), 'standstill_max_net_counts'),
    (lambda r: r['imu_bias'].update(max_wheel_gap_s=0.0), 'max_wheel_gap_s'),
    (lambda r: r['imu_bias'].update(max_wheel_gap_s=1.5), 'max_wheel_gap_s'),
    (lambda r: r['imu_bias'].update(max_wheel_gap_s=float('nan')), 'max_wheel_gap_s'),
    (lambda r: r['imu_bias'].update(extra=1), 'unknown keys'),
    # The input topics are fixed in code, so a profile may not name them.
    (lambda r: r['localization'].update(wheel_topic='/wheel/twist'), 'unknown keys'),
    (lambda r: r['localization'].update(imu_topic='/imu/data_raw'), 'unknown keys'),
    (lambda r: r['localization'].update(extra=1), 'unknown keys'),
    (lambda r: r['localization'].update(frequency=0.0), 'localization.frequency'),
    (lambda r: r['localization'].update(frequency=-50.0), 'localization.frequency'),
    (lambda r: r['localization'].update(frequency=float('nan')), 'localization.frequency'),
    (lambda r: r['localization'].update(frequency='50'), 'localization.frequency'),
    (lambda r: r['localization'].update(sensor_timeout=0.0), 'sensor_timeout'),
    (lambda r: r['localization'].update(sensor_timeout=float('inf')), 'sensor_timeout'),
    (lambda r: r['localization'].update(two_d_mode=1), 'two_d_mode'),
    (lambda r: r['localization'].update(predict_to_current_time='yes'), 'predict_to_current_time'),
    (lambda r: r['localization'].update(dynamic_process_noise_covariance=None),
     'dynamic_process_noise_covariance'),
    (lambda r: r['localization'].update(print_diagnostics='true'), 'print_diagnostics'),
    (lambda r: r['localization'].update(odometry_topic='odometry/filtered'), 'odometry_topic'),
    (lambda r: r['localization'].update(odometry_topic='/odometry/'), 'odometry_topic'),
    (lambda r: r['localization'].update(odometry_topic='/odom twist'), 'odometry_topic'),
    (lambda r: r['localization'].update(odometry_topic=7), 'odometry_topic'),
    # rcl rejects a token that starts with a digit; the loader says so at load time.
    (lambda r: r['localization'].update(odometry_topic='/1odom'), 'odometry_topic'),
    (lambda r: r['localization'].update(odometry_topic='/odom/2d'), 'odometry_topic'),
    (lambda r: r['localization'].update(odometry_topic='/wheel/twist'), 'input topic'),
    (lambda r: r['localization'].update(odometry_topic='/imu/data_raw'), 'input topic'),
    (lambda r: r['localization'].update(wheel_queue_size=0), 'wheel_queue_size'),
    (lambda r: r['localization'].update(imu_queue_size=-1), 'imu_queue_size'),
    (lambda r: r['localization'].update(imu_queue_size=10.0), 'imu_queue_size'),
    (lambda r: r['localization'].update(process_noise_covariance=[0.1] * 14),
     'process_noise_covariance'),
    (lambda r: r['localization'].update(process_noise_covariance=[0.1] * 16),
     'process_noise_covariance'),
    (lambda r: r['localization'].update(process_noise_covariance=[0.1] * 14 + [-1e-6]),
     'process_noise_covariance'),
    (lambda r: r['localization'].update(process_noise_covariance=[0.1] * 14 + [float('nan')]),
     'process_noise_covariance'),
    (lambda r: r['localization'].update(process_noise_covariance=[0.1] * 14 + ['1e-3']),
     'process_noise_covariance'),
    (lambda r: r['localization'].update(process_noise_covariance=0.1),
     'process_noise_covariance'),
    (lambda r: r['localization'].update(initial_estimate_covariance=[0.0] * 3),
     'initial_estimate_covariance'),
    (lambda r: r['localization'].update(initial_estimate_covariance=[float('inf')] * 15),
     'initial_estimate_covariance'),
    (lambda r: r['localization'].update(initial_estimate_covariance=[-1.0] * 15),
     'initial_estimate_covariance'),
    (lambda r: r['serial'].update(esp32='/dev/ttyUSB0'), 'esp32'),
    (lambda r: r['serial'].update(lidar='/dev/serial/by-id/../../ttyUSB0'), 'lidar'),
    (lambda r: r['serial'].update(esp32=r['serial']['lidar']), 'distinct'),
    (lambda r: r['lidar'].update(enabled='yes'), 'enabled'),
    (lambda r: r['lidar'].update(baud=0), 'baud'),
    (lambda r: r['lidar'].update(baud=460800.0), 'baud'),
    (lambda r: r['lidar'].update(scan_mode=''), 'scan_mode'),
    (lambda r: r['lidar'].update(angle_compensate=1), 'angle_compensate'),
    (lambda r: r['lidar'].update(frame_id='base_link'), 'frame_id'),
    (lambda r: r.update(scan_stale_timeout_s=0.0), 'scan_stale_timeout_s'),
    (lambda r: r['footprint'].update(extra=1), 'unknown keys'),
    (lambda r: r['footprint'].update(front=0.0), 'footprint.front'),
    # A side at or behind base_link would leave the rear-axle centre outside the outline.
    (lambda r: r['footprint'].update(rear=-0.01), 'footprint.rear'),
    (lambda r: r['footprint'].update(rear=0), 'footprint.rear'),
    (lambda r: r['footprint'].update(left=-0.1), 'footprint.left'),
    (lambda r: r['footprint'].update(right=0.0), 'footprint.right'),
    (lambda r: r['footprint'].update(front=float('nan')), 'footprint.front'),
    (lambda r: r['footprint'].update(left=float('inf')), 'footprint.left'),
    (lambda r: r['footprint'].update(front='0.281'), 'footprint.front'),
    (lambda r: r['footprint'].update(front=3.3), 'footprint.front'),
    (lambda r: r['local_costmap'].update(extra=1), 'unknown keys'),
    (lambda r: r['local_costmap'].update(width_m=3.0), 'width_m'),
    (lambda r: r['local_costmap'].update(height_m=2.5), 'height_m'),
    (lambda r: r['local_costmap'].update(width_m=0), 'width_m'),
    (lambda r: r['local_costmap'].update(width_m=True), 'width_m'),
    (lambda r: r['local_costmap'].update(height_m=500), 'height_m'),
    (lambda r: r['local_costmap'].update(resolution_m=0.0), 'resolution_m'),
    (lambda r: r['local_costmap'].update(resolution_m='0.05'), 'resolution_m'),
    (lambda r: r['local_costmap'].update(update_frequency_hz=-5.0), 'update_frequency_hz'),
    (lambda r: r['local_costmap'].update(publish_frequency_hz=float('nan')),
     'publish_frequency_hz'),
    (lambda r: r['local_costmap'].update(transform_tolerance_s=0), 'transform_tolerance_s'),
    (lambda r: r['local_costmap'].update(footprint_padding_m=-0.01), 'footprint_padding_m'),
    (lambda r: r['local_costmap'].update(footprint_padding_m=2.0), 'footprint_padding_m'),
    (lambda r: r['local_costmap'].update(obstacle_max_range_m=0.0), 'obstacle_max_range_m'),
    (lambda r: r['local_costmap'].update(raytrace_max_range_m=float('inf')),
     'raytrace_max_range_m'),
    (lambda r: r['local_costmap'].update(obstacle_min_range_m=-0.1), 'obstacle_min_range_m'),
    (lambda r: r['local_costmap'].update(obstacle_min_range_m=2.5), 'obstacle_min_range_m'),
    (lambda r: r['local_costmap'].update(raytrace_min_range_m=3.5), 'raytrace_min_range_m'),
    (lambda r: r['local_costmap'].update(expected_update_rate_s=0.0), 'expected_update_rate_s'),
    (lambda r: r['local_costmap'].update(inflation_radius_m=0.0), 'inflation_radius_m'),
    (lambda r: r['local_costmap'].update(cost_scaling_factor=-1.0), 'cost_scaling_factor'),
    (lambda r: r.update(profile_revision=' '), 'profile_revision'),
    # The camera driver cannot open a by-id link (usb_cam resolves it to /video0).
    (lambda r: r['camera'].update(device='/dev/v4l/by-id/usb-Lenovo-video-index0'), 'camera.device'),
    (lambda r: r['camera'].update(device='/dev/video'), 'camera.device'),
    (lambda r: r['camera'].update(device='/dev/video0 '), 'camera.device'),
    (lambda r: r['camera'].update(device='video0'), 'camera.device'),
    (lambda r: r['camera'].update(device=0), 'camera.device'),
    (lambda r: r['camera'].update(width=0), 'camera.width'),
    (lambda r: r['camera'].update(width=640.0), 'camera.width'),
    (lambda r: r['camera'].update(width=100000), 'camera.width'),
    (lambda r: r['camera'].update(height=-480), 'camera.height'),
    (lambda r: r['camera'].update(height=True), 'camera.height'),
    (lambda r: r['camera'].update(pixel_format='yuyv'), 'camera.pixel_format'),
    (lambda r: r['camera'].update(pixel_format='mjpeg'), 'camera.pixel_format'),
    (lambda r: r['camera'].update(framerate=0), 'camera.framerate'),
    (lambda r: r['camera'].update(framerate=1000.0), 'camera.framerate'),
    (lambda r: r['camera'].update(framerate=float('nan')), 'camera.framerate'),
    (lambda r: r['camera'].update(frame_id='camera_link'), 'camera.frame_id'),
    (lambda r: r['camera'].update(camera_name=''), 'camera.camera_name'),
    (lambda r: r['camera'].update(camera_name='my camera'), 'camera.camera_name'),
    (lambda r: r['camera'].update(calibration_file=''), 'camera.calibration_file'),
    (lambda r: r['camera'].update(calibration_file='calibration.txt'), 'camera.calibration_file'),
    (lambda r: r['camera'].update(calibration_file='file:///x/camera.yaml'),
     'camera.calibration_file'),
    (lambda r: r['camera'].update(calibration_file=3), 'camera.calibration_file'),
    (lambda r: r['perception'].update(rear_axle_height=0.0), 'perception.rear_axle_height'),
    (lambda r: r['perception'].update(rear_axle_height=0.6), 'perception.rear_axle_height'),
    (lambda r: r['perception'].update(lane_min_brightness=0), 'perception.lane_min_brightness'),
    (lambda r: r['perception'].update(lane_min_brightness=256), 'perception.lane_min_brightness'),
    (lambda r: r['perception'].update(lane_min_brightness=145.5), 'perception.lane_min_brightness'),
    (lambda r: r['perception'].update(paint_center_spacing_m=0.0), 'paint_center_spacing_m'),
    (lambda r: r['perception'].update(course_mark_paint='magenta'), 'course_mark_paint'),
    (lambda r: r['perception'].pop('course_mark_paint'), 'course_mark_paint'),
    (lambda r: r['perception'].update(paint_center_spacing_m=2.0), 'paint_center_spacing_m'),
    (lambda r: r['mounts']['camera_link'].update(xyz=[0.235, 0.0]), 'camera_link.xyz'),
    (lambda r: r['mounts']['camera_link'].update(rpy=[0.0, float('nan'), 0.0]),
     'camera_link.rpy'),
    (lambda r: r['mounts'].pop('camera_link'), 'missing keys'),
])
def test_rejects_invalid_values(raw, edit, match):
    edit(raw)
    with pytest.raises(ValueError, match=match):
        validate(raw)


def test_costmap_zero_min_ranges_and_padding_and_integer_numbers_are_accepted(raw):
    raw['local_costmap'].update(
        obstacle_min_range_m=0, raytrace_min_range_m=0, footprint_padding_m=0, inflation_radius_m=1)
    costmap = validate(raw)['local_costmap']
    assert costmap['obstacle_min_range_m'] == 0.0 and type(costmap['obstacle_min_range_m']) is float
    assert costmap['inflation_radius_m'] == 1.0 and type(costmap['inflation_radius_m']) is float


def test_rejects_duplicate_footprint_and_costmap_keys():
    for old, new in (('  front: 0.281\n', '  front: 0.281\n  front: 0.3\n'),
                     ('  width_m: 3\n', '  width_m: 3\n  width_m: 4\n')):
        text = PROFILE.read_text().replace(old, new)
        assert text != PROFILE.read_text()
        with pytest.raises(ValueError, match='duplicate key'):
            load_text(text)


def test_validate_does_not_mutate_input(raw):
    before = deepcopy(raw)
    validate(raw)
    assert raw == before


def test_camera_integers_and_the_optical_frame_in_the_static_tf(raw):
    raw['camera'].update(framerate=30)
    assert validate(raw)['camera']['framerate'] == 30.0
    assert type(validate(raw)['camera']['framerate']) is float


def test_static_tf_publishes_camera_link_and_its_optical_frame():
    import xml.etree.ElementTree as ET
    from uamc_bringup.physical_profile import static_tf_urdf
    robot = ET.fromstring(static_tf_urdf(load_path(PROFILE)))
    joints = {j.find('child').get('link'): j for j in robot.findall('joint')}
    assert set(joints) == {'imu_link', 'laser_link', 'camera_link', 'camera_optical_frame'}
    mount = joints['camera_link'].find('origin')
    assert joints['camera_link'].find('parent').get('link') == 'base_link'
    assert [float(v) for v in mount.get('xyz').split()] == [0.235, 0.0, 0.163]
    assert [float(v) for v in mount.get('rpy').split()] == [0.0, 0.30, 0.0]
    # The REP 103 optical rotation, the same joint the simulator's URDF has.
    optical = joints['camera_optical_frame']
    assert optical.find('parent').get('link') == 'camera_link'
    assert [float(v) for v in optical.find('origin').get('rpy').split()] == [
        -1.5707963267948966, 0.0, -1.5707963267948966]
    assert [float(v) for v in optical.find('origin').get('xyz').split()] == [0.0, 0.0, 0.0]


def test_the_steering_limit_is_the_wider_locks_and_symmetric(raw):
    vehicle = validate(raw)['vehicle']
    widest = max(vehicle['turning_radius_left_m'], vehicle['turning_radius_right_m'])
    wheelbase = vehicle['wheelbase_m']
    # Never tighter than the wider lock lets the car steer, and by no more than the rounding.
    assert vehicle['max_steering_rad'] <= math.atan(wheelbase / widest)
    assert math.atan(wheelbase / widest) - vehicle['max_steering_rad'] < 1e-3
    assert widest <= vehicle['min_turn_radius_m'] <= widest + 1e-3 + 1e-9
    # The tighter (left) lock would allow more, but the limit is what both sides can do.
    assert vehicle['max_steering_rad'] < math.atan(wheelbase / vehicle['turning_radius_left_m'])
    # The radius is the limit seen through the wheelbase, and never shorter than it allows.
    assert vehicle['min_turn_radius_m'] >= wheelbase / math.tan(vehicle['max_steering_rad'])


def test_a_different_wheelbase_needs_a_matching_limit_and_radius(raw):
    limit = math.floor(math.atan(0.30 / 0.410) * 1000) / 1000
    radius = math.ceil(0.30 / math.tan(limit) * 1000) / 1000
    raw['vehicle'].update(wheelbase_m=0.30, max_steering_rad=limit, min_turn_radius_m=radius)
    assert validate(raw)['vehicle']['wheelbase_m'] == 0.30
    # The old limit with only the wheelbase changed is refused (the existing case above), and so
    # is the right limit with a radius that is not rounded up from it.
    raw['vehicle'].update(min_turn_radius_m=round(0.30 / math.tan(limit), 3) - 0.001)
    with pytest.raises(ValueError, match='min_turn_radius_m'):
        validate(raw)
