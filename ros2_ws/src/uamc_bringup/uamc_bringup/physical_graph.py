"""Parameter builders shared by the physical launches (sensors only, and physical practice).

Everything here turns a validated, snapshotted physical profile into the ROS parameters of one
node, so `physical_sensors.launch.py` and the physical practice graph give the bridge, the EKF and
the LiDAR driver the same values. No ROS is needed to import it.
"""

from uamc_bringup.physical_profile import IMU_TOPIC, WHEEL_TOPIC


# EKF design decisions, fixed here rather than in the profile because changing one changes what
# the filter means. State order: x y z roll pitch yaw vx vy vz vroll vpitch vyaw ax ay az.
# The wheel twist fuses forward speed and the sideways speed of 0 that the bridge adds (the
# non-holonomic constraint of a car: nothing else measures vy, and without it the sideways
# state and pose y diffuse without bound). The IMU fuses yaw rate only: no accelerometer (not
# calibrated, gravity leaks into ax), no orientation (the BNO055 runs in raw mode).
EKF_STATE = ('x', 'y', 'z', 'roll', 'pitch', 'yaw', 'vx', 'vy', 'vz', 'vroll', 'vpitch', 'vyaw',
             'ax', 'ay', 'az')


def fuse(*names):
    return [name in names for name in EKF_STATE]


EKF_WHEEL_CONFIG = fuse('vx', 'vy')
EKF_IMU_CONFIG = fuse('vyaw')


def ekf_parameters(localization):
    """ekf_node parameters from the snapshot's localization group plus the fixed decisions."""
    return {
        'frequency': localization['frequency'],
        'sensor_timeout': localization['sensor_timeout'],
        'two_d_mode': localization['two_d_mode'],
        'predict_to_current_time': localization['predict_to_current_time'],
        'dynamic_process_noise_covariance': localization['dynamic_process_noise_covariance'],
        'print_diagnostics': localization['print_diagnostics'],
        'process_noise_covariance': localization['process_noise_covariance'],
        'initial_estimate_covariance': localization['initial_estimate_covariance'],
        'publish_tf': True,
        'smooth_lagged_data': False,
        'map_frame': 'map',
        'odom_frame': 'odom',
        'base_link_frame': 'base_link',
        'world_frame': 'odom',
        'twist0': WHEEL_TOPIC,
        'twist0_config': EKF_WHEEL_CONFIG,
        'twist0_queue_size': localization['wheel_queue_size'],
        'imu0': IMU_TOPIC,
        'imu0_config': EKF_IMU_CONFIG,
        'imu0_differential': False,
        'imu0_relative': False,
        'imu0_queue_size': localization['imu_queue_size'],
        'imu0_remove_gravitational_acceleration': False,
        'use_sim_time': False,
    }


def bridge_parameters(settings, *, reopen_interval):
    """The A3 bridge parameters from a profile snapshot.

    `sensor_bridge` declares `reopen_interval_ms`; `vehicle_link` never reconnects, so it does not.
    """
    noise, calibration, bias, wheel, serial, bridge = (
        settings['imu_noise'], settings['imu_calibration'], settings['imu_bias'],
        settings['wheel'], settings['serial'], settings['bridge'])
    parameters = {
        'serial_device': serial['esp32'], 'serial_baud': serial['esp32_baud'],
        'imu_frame_id': 'imu_link', 'base_frame_id': 'base_link',
        'wheel_forward_sign': wheel['forward_sign'],
        'wheel_m_per_count': wheel['m_per_count'],
        'wheel_speed_sigma_mps': wheel['speed_sigma_mps'],
        'wheel_speed_relative_sigma': wheel['speed_relative_sigma'],
        'wheel_lateral_sigma_mps': wheel['lateral_sigma_mps'],
        'gyro_noise_sigma_rad_s': noise['gyro_sigma_rad_s'],
        'gyro_scale': calibration['gyro_scale'],
        'accel_noise_sigma_m_s2': noise['accel_sigma_m_s2'],
        'stale_timeout_ms': bridge['stale_timeout_ms'],
        'max_line_bytes': bridge['max_line_bytes'],
        'settle_ms': bridge['settle_ms'],
        'gyro_bias_enabled': bias['enabled'],
        'gyro_bias_dwell_s': bias['dwell_s'],
        'gyro_bias_window_s': bias['window_s'],
        'gyro_bias_rotation_guard_rad_s': bias['rotation_guard_rad_s'],
        'gyro_bias_blend': bias['blend'],
        'gyro_bias_standstill_max_delta_counts': bias['standstill_max_delta_counts'],
        'gyro_bias_standstill_max_net_counts': bias['standstill_max_net_counts'],
        'gyro_bias_max_wheel_gap_s': bias['max_wheel_gap_s'],
    }
    if reopen_interval:
        parameters['reopen_interval_ms'] = bridge['reopen_interval_ms']
    return parameters


def lidar_parameters(settings):
    """rplidar_node parameters from a profile snapshot."""
    serial, lidar = settings['serial'], settings['lidar']
    return {
        'serial_port': serial['lidar'], 'serial_baudrate': lidar['baud'],
        'scan_mode': lidar['scan_mode'], 'angle_compensate': lidar['angle_compensate'],
        'inverted': False, 'frame_id': lidar['frame_id'],
    }
