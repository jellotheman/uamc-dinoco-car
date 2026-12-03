"""Resolve the simulation configuration used by bringup and recorded replay."""

from dataclasses import dataclass
from sys import float_info


# Live ROS double parameters declared by the adapter and practice nodes.
_PROFILE_DOUBLES = {
    'wheelbase', 'rear_axle_height', 'footprint_front', 'footprint_rear',
    'footprint_half_width', 'max_speed', 'max_steering', 'max_acceleration',
    'max_deceleration',
}
_LIMIT_DOUBLES = {
    'sensor_timeout_s', 'command_timeout_s', 'clock_timeout_s', 'stop_margin_m',
    'stop_target_m', 'stop_near_m', 'stop_far_m', 'standstill_speed_mps',
    'standstill_dwell_s', 'assessment_horizon_m', 'lookahead_m', 'cruise_speed_mps',
}
# These profile fields are consumed by the simulator's vehicle Xacro.
_PROFILE_DIMENSIONS = {
    'body_length', 'body_width', 'body_height', 'wheel_track', 'tire_width',
    'camera_horizontal_fov',
}
_PROFILE_MOUNTS_AND_ANGLES = {
    'camera_x', 'camera_y', 'camera_z', 'camera_pitch', 'laser_x', 'laser_y',
    'laser_z', 'laser_min_angle', 'laser_max_angle',
}
# SDFormat 14's camera.sdf uses signed int dimensions and lidar.sdf uses
# unsigned int samples. These are 32-bit fields on the Harmonic target.
_PROFILE_INTEGER_MAX = {
    'camera_width': 2**31 - 1,
    'camera_height': 2**31 - 1,
    'laser_samples': 2**32 - 1,
}


def _keys(data, required, source, *, allow_extra=False):
    if not isinstance(data, dict):
        raise ValueError(f'{source}: expected a mapping')
    problems = []
    if missing := required - data.keys():
        problems.append(f'missing keys {sorted(missing)}')
    if not allow_extra and (unknown := data.keys() - required):
        problems.append(f'unknown keys {sorted(map(repr, unknown))}')
    if problems:
        raise ValueError(f'{source}: {", ".join(problems)}')


def _number(value, field, *, types=(int, float), positive=False):
    # ROS distinguishes integer and double overrides, and booleans are not numbers.
    if type(value) in types and abs(value) <= float_info.max and (not positive or value > 0):
        return
    kind = {(float,): 'double (use a decimal point)', (int,): 'integer'}.get(types, 'number')
    qualifier = 'positive finite' if positive else 'finite'
    raise ValueError(f'{field}: expected a {qualifier} {kind}, got {value!r}')


def _text(value, field):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f'{field}: expected a nonempty string, got {value!r}')


def _pose(values, field, *, positive=False):
    if not isinstance(values, list) or len(values) != 3:
        raise ValueError(f'{field}: expected three numbers')
    for index, value in enumerate(values):
        _number(value, f'{field}[{index}]', positive=positive)


def _validate_scene(scene, obstacle):
    source = 'practice.json'
    _keys(scene, {
        'scene_revision', 'world', 'spawn', 'clear_lane_width_m', 'paint_width_m',
        'segments', 'obstacles',
    }, source, allow_extra=True)
    for name in ('scene_revision', 'world'):
        _text(scene[name], f'{source}.{name}')
    for name in ('clear_lane_width_m', 'paint_width_m'):
        _number(scene[name], f'{source}.{name}', positive=True)
    _number(scene['clear_lane_width_m'] + scene['paint_width_m'],
            f'{source}.clear_lane_width_m + paint_width_m')
    _keys(scene['spawn'], {'x', 'y', 'z', 'yaw'}, f'{source}.spawn', allow_extra=True)
    for name in ('x', 'y', 'z', 'yaw'):
        _number(scene['spawn'][name], f'{source}.spawn.{name}')
    if not isinstance(scene['segments'], list) or not scene['segments']:
        raise ValueError(f'{source}.segments: expected at least one lane segment')
    for index, segment in enumerate(scene['segments']):
        field = f'{source}.segments[{index}]'
        _keys(segment, {'kind', 'start', 'end', 'length_m'}, field, allow_extra=True)
        _pose(segment['start'], f'{field}.start')
        _pose(segment['end'], f'{field}.end')
        _number(segment['length_m'], f'{field}.length_m', positive=True)
        if segment['kind'] == 'arc':
            _keys(segment, {'radius_m', 'turn_rad'}, field, allow_extra=True)
            _number(segment['radius_m'], f'{field}.radius_m', positive=True)
            _number(segment['turn_rad'], f'{field}.turn_rad')
            if segment['turn_rad'] == 0:
                raise ValueError(f'{field}.turn_rad: expected a nonzero arc turn')
        elif segment['kind'] != 'straight':
            raise ValueError(f'{field}.kind: expected straight or arc, got {segment["kind"]!r}')
    if not isinstance(scene['obstacles'], dict) or obstacle not in scene['obstacles']:
        raise ValueError(f'{source}.obstacles: unknown practice obstacle variant {obstacle!r}')
    placement = scene['obstacles'][obstacle]
    if placement is not None:
        field = f'{source}.obstacles.{obstacle}'
        _keys(placement, {'name', 'pose', 'size_m'}, field, allow_extra=True)
        _text(placement['name'], f'{field}.name')
        _pose(placement['pose'], f'{field}.pose')
        _pose(placement['size_m'], f'{field}.size_m', positive=True)


def _paint_spacing(scene):
    return float(scene['clear_lane_width_m'] + scene['paint_width_m'])


def _parameters(profile, scene, limits):
    return {
        'use_sim_time': True, 'paint_center_spacing_m': _paint_spacing(scene),
        **{key: value for key, value in profile.items() if key != 'profile_revision'},
        **limits,
    }


@dataclass(frozen=True)
class EffectiveSession:
    profile: dict
    scene: dict
    limits: dict
    obstacle: str
    camera: bool
    lidar: bool

    def parameters(self, *, session_id):
        return {**_parameters(self.profile, self.scene, self.limits), 'session_id': session_id}


def load(profile, scene, limits, overrides):
    """Validate the live inputs before the launch creates a session or starts children."""
    _keys(profile, (
        {'profile_revision'} | _PROFILE_DOUBLES | _PROFILE_DIMENSIONS |
        _PROFILE_MOUNTS_AND_ANGLES | _PROFILE_INTEGER_MAX.keys()
    ), 'profile.yaml')
    _keys(limits, _LIMIT_DOUBLES, 'practice_limits.yaml')
    _keys(overrides, {'obstacle', 'camera', 'lidar'}, 'practice launch selections')
    _text(profile['profile_revision'], 'profile.yaml.profile_revision')
    _text(overrides['obstacle'], 'practice launch obstacle')
    for name in ('camera', 'lidar'):
        if type(overrides[name]) is not bool:
            raise ValueError(f'practice launch {name}: expected true or false')
    for name in sorted(_PROFILE_DOUBLES):
        _number(profile[name], f'profile.yaml.{name}', types=(float,), positive=True)
    for name, maximum in _PROFILE_INTEGER_MAX.items():
        field = f'profile.yaml.{name}'
        _number(profile[name], field, types=(int,), positive=True)
        if profile[name] > maximum:
            raise ValueError(f'{field}: must be at most {maximum} for SDFormat')
    for name in sorted(_PROFILE_DIMENSIONS):
        _number(profile[name], f'profile.yaml.{name}', positive=True)
    for name in sorted(_PROFILE_MOUNTS_AND_ANGLES):
        _number(profile[name], f'profile.yaml.{name}')
    for name in sorted(_LIMIT_DOUBLES):
        _number(limits[name], f'practice_limits.yaml.{name}', types=(float,), positive=True)
    # Inclusive horizontal_fov range in SDFormat 14 camera.sdf.
    if not 0.1 <= profile['camera_horizontal_fov'] <= 6.283186:
        raise ValueError('profile.yaml.camera_horizontal_fov: must be between 0.1 and 6.283186 rad')
    if profile['laser_min_angle'] >= profile['laser_max_angle']:
        raise ValueError('profile.yaml: laser_min_angle must be less than laser_max_angle')
    if profile['max_steering'] >= 1.4:
        raise ValueError('profile.yaml.max_steering: must be below 1.4 rad')
    if limits['assessment_horizon_m'] > 3.0:
        raise ValueError('practice_limits.yaml.assessment_horizon_m: must be at most 3.0 m')
    if not limits['stop_near_m'] < limits['stop_target_m'] < limits['stop_far_m']:
        raise ValueError('practice_limits.yaml: require stop_near_m < stop_target_m < stop_far_m')
    if limits['cruise_speed_mps'] > profile['max_speed']:
        raise ValueError('practice_limits.yaml.cruise_speed_mps: must not exceed profile.yaml.max_speed')
    _validate_scene(scene, overrides['obstacle'])
    return EffectiveSession(profile, scene, limits, **overrides)


def recorded_lane_parameters(manifest):
    """Reconstruct historical lane settings without applying today's live profile rules."""
    parameters = _parameters(manifest['profile'], manifest['scene'], manifest['limits'])
    # Playback owns the clock and its own node, even if archived parameters include
    # live identities or settings for the rest of the driving graph.
    return {
        **{name: parameters[name] for name in (
            'paint_center_spacing_m', 'rear_axle_height', 'sensor_timeout_s',
            'lane_min_brightness',
        ) if name in parameters},
        'use_sim_time': True,
    }
