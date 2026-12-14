"""Resolve the simulation configuration used by bringup and recorded replay."""

from copy import deepcopy
from dataclasses import dataclass, field
from sys import float_info

from uamc_task import tasks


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
# The route tasks' mission rules (config/route_rules.yaml), named as the mission parameters they become.
_ROUTE_RULE_DOUBLES = {
    'crosswalk_release_window_m', 'route_bypass_hold_distance_m', 'route_bypass_offset_m',
    'route_bypass_length_m', 'route_bypass_shift_out_end_m', 'route_bypass_return_start_m',
    'route_bypass_aligned_lateral_m', 'route_margin_m', 'route_lane_max_age_s',
    'route_lane_entry_margin_m', 'route_lane_exit_margin_m',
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


# Pluginlib classes of the trackers and the shape of an entry for each (config/trackers.yaml).
# A Nav2 controller is a new entry for the host class, not a new class.
PURE_PURSUIT_CLASS = 'uamc_tracking/PurePursuitTracker'
NAV2_HOST_CLASS = 'uamc_tracking_nav2/Nav2ControllerTracker'
_TRACKER_SHAPES = {
    PURE_PURSUIT_CLASS: {'class'},
    NAV2_HOST_CLASS: {'class', 'host', 'controller', 'costmap'},
}
_HOST_TEXT = {'controller_class', 'controller_name'}
_HOST_DOUBLES = {'controller_frequency', 'min_tracking_speed'}
DEFAULT_TRACKER = 'lane_steering'
# The Basic bypass is a selection of its own (mission gives it a 0.35 m lookahead), pure pursuit
# unless `bypass_tracker` says otherwise, whatever the lane tracker is.
DEFAULT_BYPASS_TRACKER = 'lane_steering'

# Sim-only odometry error for sim_odom_relay (A6-sim D6a). `none` leaves the relay rebasing the
# measured pose. `car_like` is fitted to the A4 hand measurements, not a model: the encoder read
# 13 % short in tight turns (full effect at curvature 1/0.410 per metre) and exact on straights;
# the BNO055 read 6.5 % low about z before the EKF's gyro_scale; 0.002 rad/s is the order of the
# learned bias. The keys are the relay's ROS parameter names.
DEFAULT_ODOM_ERROR = 'none'
ODOM_ERROR_PRESETS = {
    'none': {},
    'car_like': {
        'curvature_speed_shortfall': 0.13, 'shortfall_curvature_gain': 0.410,
        'yaw_rate_scale': 0.935, 'yaw_rate_bias_rps': 0.002,
    },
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


def _tracker_parameters(group, field, *, forbidden=()):
    """A ROS parameter group of a tracker entry: a nonempty mapping of scalars.

    `forbidden` is a collection of keys, or a mapping of key to the reason it is not allowed.
    """
    if not isinstance(group, dict) or not group:
        raise ValueError(f'{field}: expected a nonempty mapping of parameters')
    for key, value in group.items():
        if not isinstance(key, str) or not key.strip():
            raise ValueError(f'{field}: parameter names must be nonempty strings, got {key!r}')
        if key in forbidden:
            why = forbidden[key] if isinstance(forbidden, dict) else 'not allowed here'
            raise ValueError(f'{field}.{key}: {why}')
        if isinstance(value, (list, dict)) or value is None:
            raise ValueError(f'{field}.{key}: expected a scalar parameter, got {value!r}')
        if type(value) is str:
            _text(value, f'{field}.{key}')
        elif type(value) is not bool:
            _number(value, f'{field}.{key}')


def validate_trackers(trackers):
    _keys(trackers, {DEFAULT_TRACKER}, 'trackers.yaml', allow_extra=True)
    for name, entry in trackers.items():
        source = f'trackers.yaml.{name}'
        _keys(entry, {'class'}, source, allow_extra=True)
        shape = _TRACKER_SHAPES.get(entry['class'])
        if shape is None:
            raise ValueError(
                f'{source}.class: unknown class {entry["class"]!r}; known {sorted(_TRACKER_SHAPES)}')
        _keys(entry, shape, source)
        if entry['class'] != NAV2_HOST_CLASS:
            continue
        host = entry['host']
        _keys(host, _HOST_TEXT | _HOST_DOUBLES, f'{source}.host')
        for key in sorted(_HOST_TEXT):
            _text(host[key], f'{source}.host.{key}')
        for key in sorted(_HOST_DOUBLES):
            _number(host[key], f'{source}.host.{key}', types=(float,), positive=True)
        # The host overwrites the controller's lookahead with the session's, whatever is set here.
        _tracker_parameters(
            entry['controller'], f'{source}.controller',
            forbidden={'lookahead_dist': 'not allowed here: the lookahead comes from the session '
                                         '(lookahead_m in practice_limits.yaml)'})
        # The host always starts its costmap with no layers, and a parameters file can't hold [].
        _tracker_parameters(entry['costmap'], f'{source}.costmap', forbidden=('plugins',))


def _pose(values, field, *, positive=False):
    if not isinstance(values, list) or len(values) != 3:
        raise ValueError(f'{field}: expected three numbers')
    for index, value in enumerate(values):
        _number(value, f'{field}[{index}]', positive=positive)


def _validate_scene(scene, obstacle, *, source='qualification scene'):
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
        _validate_box(placement, f'{source}.obstacles.{obstacle}')


def _validate_box(box, field):
    _keys(box, {'name', 'pose', 'size_m'}, field, allow_extra=True)
    _text(box['name'], f'{field}.name')
    _pose(box['pose'], f'{field}.pose')
    _pose(box['size_m'], f'{field}.size_m', positive=True)


def _validate_course_scene(scene, obstacle):
    """A course scene (Increment 3): the simulator draws it from the course snapshot, so there are no
    lane segments or obstacle placements of the older scenes. The Qualification task runs on it with
    no obstacle; the scorers and the operator's course view do not read it yet (T6c)."""
    source = 'course scene'
    _keys(scene, {'scene_revision', 'world', 'spawn', 'clear_lane_width_m', 'paint_width_m',
                  'segments', 'obstacles', 'course'}, source)
    for name in ('scene_revision', 'world'):
        _text(scene[name], f'{source}.{name}')
    for name in ('clear_lane_width_m', 'paint_width_m'):
        _number(scene[name], f'{source}.{name}', positive=True)
    _keys(scene['spawn'], {'x', 'y', 'z', 'yaw'}, f'{source}.spawn')
    for name in ('x', 'y', 'z', 'yaw'):
        _number(scene['spawn'][name], f'{source}.spawn.{name}')
    if scene['segments'] != [] or scene['obstacles'] != {'absent': None}:
        raise ValueError(f'{source}: a course scene has no lane segments and no obstacle placements')
    if obstacle != 'absent':
        raise ValueError(f'{source}: the obstacle must be absent, got {obstacle!r}')
    _keys(scene['course'], {'name', 'course_id', 'revision', 'traffic_side', 'graph_sha256',
                            'overlay_sha256', 'start', 'route'}, f'{source}.course')
    _text(scene['course']['name'], f'{source}.course.name')


_BASIC_MISSION_DOUBLES = {
    'stop_marker_distance_m', 'finish_marker_distance_min_m', 'finish_marker_distance_max_m',
    'bypass_hold_distance_m', 'bypass_offset_m', 'bypass_length_m', 'bypass_shift_out_end_m',
    'bypass_return_start_m', 'corridor_half_width_m', 'stop_search_limit_m',
    'crosswalk_search_limit_m', 'obstruction_search_limit_m', 'finish_search_limit_m',
}
_BASIC_PERMISSIONS = {'intersection_allowed', 'bypass_allowed'}


def _select_basic_scene(scene, profile, limits, overrides):
    source = 'basic scene'
    _validate_scene(scene, overrides['obstacle'], source=source)
    result = deepcopy(scene)
    basic = result.get('basic')
    coordinates = (
        'stop_line_x_m', 'intersection_exit_x_m', 'crosswalk_x_m', 'crosswalk_exit_x_m',
        'bypass_departure_x_m', 'finish_x_m',
    )
    dimensions = _BASIC_MISSION_DOUBLES | {
        'conflict_region_width_m', 'mark_width_m', 'mark_length_m', 'pair_max_skew_s',
    }
    _keys(basic, set(coordinates) | dimensions | _BASIC_PERMISSIONS |
          {'crossing', 'crossing_occupant', 'crossing_occluder', 'marks', 'white_crosswalk',
           'conflict_zones', 'events'},
          f'{source}.basic')
    for key in coordinates:
        _number(basic[key], f'{source}.basic.{key}')
    for key in sorted(dimensions):
        _number(basic[key], f'{source}.basic.{key}', types=(float,), positive=True)
    for key in sorted(_BASIC_PERMISSIONS):
        basic[key] = overrides.get(f'basic_{key}', basic[key])
        if type(basic[key]) is not bool:
            raise ValueError(f'{source}.basic.{key}: expected true or false')
    basic['crossing'] = overrides.get('crossing', basic['crossing'])
    if basic['crossing'] not in ('occupied', 'occluded', 'clear'):
        raise ValueError(f'{source}.basic.crossing: expected occupied, occluded or clear')
    # The paint of the stop line and the crosswalk: the rehearsal colours or white (D6). Same
    # scene and event geometry either way.
    basic['marks'] = overrides.get('marks', basic['marks'])
    if basic['marks'] not in ('colour', 'white'):
        raise ValueError(f'{source}.basic.marks: expected colour or white')
    _validate_white_crosswalk(basic, source)
    _validate_conflict_zones(basic, source)
    _validate_events(basic, source)
    occupant = basic['crossing_occupant']
    _validate_box(occupant, f'{source}.basic.crossing_occupant')
    _validate_crossing_occluder(basic, profile, source)
    obstacles = result['obstacles']
    _keys(obstacles, {'in_path', 'blocked', 'absent'}, f'{source}.obstacles')
    if obstacles['absent'] is not None:
        raise ValueError(f'{source}.obstacles.absent: expected an empty placement')
    for key in ('in_path', 'blocked'):
        _validate_box(obstacles[key], f'{source}.obstacles.{key}')
        if obstacles[key]['name'] == occupant['name'] or obstacles[key]['pose'][2] != 0.0:
            raise ValueError(f'{source}.obstacles.{key}: expected a separate axis-aligned model')

    segments = result['segments']
    spawn = result['spawn']
    if (len(segments) != 1 or segments[0]['kind'] != 'straight' or
            segments[0]['start'][1:] != [0, 0] or segments[0]['end'][1:] != [0, 0] or
            spawn['y'] != 0 or spawn['yaw'] != 0 or
            not segments[0]['start'][0] <= spawn['x'] < basic['stop_line_x_m']):
        raise ValueError(f'{source}.segments: Basic requires one straight +x lane through spawn')
    # The snapshot guarantees the finish lies after the stop line and the crosswalk
    # (overlay.item_order); the remaining order is the manifest's own task geometry.
    for earlier, later in zip(coordinates, coordinates[1:]):
        if (earlier, later) == ('crosswalk_x_m', 'crosswalk_exit_x_m'):
            continue  # the crossing depth check below covers it
        if basic[earlier] >= basic[later]:
            raise ValueError(f'{source}.basic.{later}: must follow {earlier}')
    if not (0.24 <= basic['mark_width_m'] <= min(0.32, result['clear_lane_width_m']) and
            0.04 <= basic['mark_length_m'] <= 0.08):
        raise ValueError(f'{source}.basic.mark_width_m / mark_length_m: outside camera mark limits')
    if not result['clear_lane_width_m'] <= basic['conflict_region_width_m'] <= 1.0:
        raise ValueError(f'{source}.basic.conflict_region_width_m: must cover the traveled lane')
    for start, end in (('stop_line_x_m', 'intersection_exit_x_m'), ('crosswalk_x_m', 'crosswalk_exit_x_m')):
        if not basic['mark_length_m'] < basic[end] - basic[start] <= 1.0:
            raise ValueError(f'{source}.basic.{end}: invalid region depth')
    if not 0 < basic['pair_max_skew_s'] <= min(0.10, limits['sensor_timeout_s']):
        raise ValueError(f'{source}.basic.pair_max_skew_s: must fit the Basic sensor timing bounds')
    if not (0 < basic['bypass_shift_out_end_m'] < basic['bypass_return_start_m'] <
            basic['bypass_length_m'] <= 3.0):
        raise ValueError(f'{source}.basic.bypass_length_m: invalid shift/return interval')
    if basic['bypass_offset_m'] + profile['footprint_half_width'] >= basic['corridor_half_width_m']:
        raise ValueError(f'{source}.basic.corridor_half_width_m: does not contain offset footprint')
    if not (profile['footprint_front'] < basic['finish_marker_distance_min_m'] <
            basic['stop_marker_distance_m'] < basic['finish_marker_distance_max_m'] <= 0.65):
        raise ValueError(f'{source}.basic.finish_marker_distance_min_m/max_m: invalid standstill band')
    if not (basic['bypass_departure_x_m'] + basic['bypass_length_m'] <
            basic['finish_x_m'] - basic['finish_marker_distance_max_m'] and
            basic['finish_x_m'] + basic['mark_length_m'] < segments[0]['end'][0]):
        raise ValueError(f'{source}.basic.finish_x_m: must leave room for return and finish on the lane')
    actor_x, actor_y, actor_yaw = occupant['pose']
    actor_length, actor_width, _ = occupant['size_m']
    if (actor_yaw != 0.0 or actor_x - actor_length / 2 < basic['crosswalk_x_m'] or
            actor_x + actor_length / 2 > basic['crosswalk_exit_x_m'] or
            abs(actor_y) + actor_width / 2 > basic['conflict_region_width_m'] / 2):
        raise ValueError(f'{source}.basic.crossing_occupant: expected a box inside the crossing')
    _validate_basic_seeks(basic, obstacles, spawn, profile, source)
    return result


def _validate_white_crosswalk(basic, source):
    field = f'{source}.basic.white_crosswalk'
    stripes = basic['white_crosswalk']
    _keys(stripes, {'count', 'stripe_depth_m', 'pitch_m'}, field)
    _number(stripes['count'], f'{field}.count', types=(int,), positive=True)
    for key in ('stripe_depth_m', 'pitch_m'):
        _number(stripes[key], f'{field}.{key}', types=(float,), positive=True)
    if basic['marks'] != 'white':
        return  # drawn only in the white variant
    length = basic['crosswalk_exit_x_m'] - basic['crosswalk_x_m']
    extent = (stripes['count'] - 1) * stripes['pitch_m'] + stripes['stripe_depth_m']
    # Three or more stripes are a crosswalk to the detector; they must not touch each other and
    # must end inside the crossing's region.
    if stripes['count'] < 3 or stripes['stripe_depth_m'] >= stripes['pitch_m'] or extent > length + 1e-9:
        raise ValueError(
            f'{field}: expected at least 3 separate stripes inside the {length:.2f} m crossing')


def _validate_conflict_zones(basic, source):
    # The IDs the LiDAR region check publishes the two conflict areas under in /perception/zones
    # (ZoneObservation), and the mission and the scorer read them by.
    field = f'{source}.basic.conflict_zones'
    zones = basic['conflict_zones']
    _keys(zones, {'intersection', 'crosswalk'}, field)
    for key in ('intersection', 'crosswalk'):
        _text(zones[key], f'{field}.{key}')
    if zones['intersection'] == zones['crosswalk']:
        raise ValueError(f'{field}: the two conflict areas need different IDs')


def _validate_events(basic, source):
    # The overlay items the Basic events are about (scene.basic.events): the scorers key the stop
    # line, crossing and finish events by these IDs. The crossing is the conflict area's crosswalk.
    field = f'{source}.basic.events'
    events = basic['events']
    _keys(events, {'stop_line', 'crosswalk', 'finish'}, field)
    for key in ('stop_line', 'crosswalk', 'finish'):
        _text(events[key], f'{field}.{key}')
    if len(set(events.values())) != 3:
        raise ValueError(f'{field}: the three overlay items need different IDs')
    if events['crosswalk'] != basic['conflict_zones']['crosswalk']:
        raise ValueError(f'{field}.crosswalk: must be the crosswalk of conflict_zones')


def _validate_crossing_occluder(basic, profile, source):
    field = f'{source}.basic.crossing_occluder'
    box = basic['crossing_occluder']
    _keys(box, {'name', 'pose', 'size_m', 'base_z_m'}, field)
    _validate_box(box, field)
    base = box['base_z_m']
    _number(base, f'{field}.base_z_m', positive=True)
    x, y, yaw = box['pose']
    length, width, height = box['size_m']
    ground_lens = profile['rear_axle_height'] + profile['camera_z']
    scan_plane = profile['rear_axle_height'] + profile['laser_z']
    if box['name'] != basic['crossing_occupant']['name']:
        raise ValueError(f'{field}.name: must match the removable crossing model')
    if (yaw != 0.0 or x - length / 2 <= basic['intersection_exit_x_m'] or
            x + length / 2 >= basic['crosswalk_x_m'] or
            abs(y) - width / 2 <= profile['footprint_half_width']):
        raise ValueError(f'{field}: expected an axis-aligned panel beside the lane before the crossing')
    if not ground_lens < base < scan_plane < base + height:
        raise ValueError(f'{field}: panel must intersect the scan plane above the camera lens')


def _validate_basic_seeks(basic, obstacles, spawn, profile, source):
    front = profile['footprint_front']
    target = basic['stop_marker_distance_m']
    stop_x = basic['stop_line_x_m'] - target
    crosswalk_hold_x = basic['crosswalk_x_m'] - target
    return_x = basic['bypass_departure_x_m'] + basic['bypass_length_m']
    obstacle_front = min(
        post['pose'][0] - post['size_m'][0] / 2
        for post in (obstacles['in_path'], obstacles['blocked'])
    )
    for key, start, goal, boundary in (
        ('stop_search_limit_m', spawn['x'], stop_x, basic['stop_line_x_m']),
        ('crosswalk_search_limit_m', stop_x, crosswalk_hold_x, basic['crosswalk_x_m']),
        ('obstruction_search_limit_m', crosswalk_hold_x,
         obstacle_front - front - basic['bypass_hold_distance_m'], obstacle_front),
        ('finish_search_limit_m', return_x, basic['finish_x_m'] - target, basic['finish_x_m']),
    ):
        if not start < goal <= start + basic[key] < boundary - front:
            raise ValueError(f'{source}.basic.{key}: must reach the target and stop before the boundary')


def _basic_parameters(basic):
    return {
        'observe_course_marks': True,
        'course_mark_paint': basic['marks'],
        # A white-marked session records the camera's landmark events (no course, so no IDs); the
        # colour sessions and every course session leave the topic to its other publisher.
        'publish_landmarks': basic['marks'] == 'white',
        'course_pair_max_skew_s': basic['pair_max_skew_s'],
        'course_intersection_length_m': float(basic['intersection_exit_x_m'] - basic['stop_line_x_m']),
        'course_crosswalk_length_m': float(basic['crosswalk_exit_x_m'] - basic['crosswalk_x_m']),
        'course_conflict_region_width_m': basic['conflict_region_width_m'],
        'course_intersection_zone_id': basic['conflict_zones']['intersection'],
        'course_crosswalk_zone_id': basic['conflict_zones']['crosswalk'],
        **{f'basic_{key}': basic[key] for key in sorted(_BASIC_MISSION_DOUBLES | _BASIC_PERMISSIONS)},
    }


def _parameters(profile, scene, limits):
    return {
        'use_sim_time': True,
        'paint_center_spacing_m': float(scene['clear_lane_width_m'] + scene['paint_width_m']),
        **{key: value for key, value in profile.items() if key != 'profile_revision'},
        **limits,
    }


def validate_limits(limits, max_speed):
    """Check the practice limits the simulator and the physical launch share (practice_limits.yaml).

    `max_speed` is the speed cap of the vehicle that will run them, in m/s.
    """
    _keys(limits, _LIMIT_DOUBLES, 'practice_limits.yaml')
    for name in sorted(_LIMIT_DOUBLES):
        _number(limits[name], f'practice_limits.yaml.{name}', types=(float,), positive=True)
    if limits['assessment_horizon_m'] > 3.0:
        raise ValueError('practice_limits.yaml.assessment_horizon_m: must be at most 3.0 m')
    if not limits['stop_near_m'] < limits['stop_target_m'] < limits['stop_far_m']:
        raise ValueError('practice_limits.yaml: require stop_near_m < stop_target_m < stop_far_m')
    if limits['cruise_speed_mps'] > max_speed:
        raise ValueError('practice_limits.yaml.cruise_speed_mps: must not exceed profile.yaml.max_speed')


_ROUTE_RULE_BOOLS = {'crosswalk_full_stop'}


def validate_route_rules(rules):
    """Check the route tasks' mission rules (route_rules.yaml); the launch records and passes them on."""
    _keys(rules, _ROUTE_RULE_DOUBLES | _ROUTE_RULE_BOOLS, 'route_rules.yaml')
    for name in sorted(_ROUTE_RULE_BOOLS):
        if type(rules[name]) is not bool:
            raise ValueError(f'route_rules.yaml.{name}: must be true or false')
    for name in sorted(_ROUTE_RULE_DOUBLES):
        _number(rules[name], f'route_rules.yaml.{name}', types=(float,), positive=True)
    if not (rules['route_bypass_shift_out_end_m'] < rules['route_bypass_return_start_m']
            < rules['route_bypass_length_m'] <= 3.0):
        raise ValueError(
            'route_rules.yaml: require route_bypass_shift_out_end_m < route_bypass_return_start_m '
            '< route_bypass_length_m <= 3.0')
    return dict(rules)


@dataclass(frozen=True)
class EffectiveSession:
    profile: dict
    scene: dict
    limits: dict
    obstacle: str
    camera: bool
    lidar: bool
    task: str = 'obstacle_stop'
    tracker: str = DEFAULT_TRACKER
    bypass_tracker: str = DEFAULT_BYPASS_TRACKER
    trackers: dict = field(default_factory=dict)
    odom_error: str = DEFAULT_ODOM_ERROR

    def odom_error_snapshot(self):
        """The error preset that ran and the relay parameters it sets (none: the relay's defaults)."""
        return {'selection': self.odom_error, 'parameters': dict(ODOM_ERROR_PRESETS[self.odom_error])}

    def parameters(self, *, session_id):
        parameters = _parameters(self.profile, self.scene, self.limits)
        if tasks.course_marks(self.task):
            parameters.update(_basic_parameters(self.scene['basic']))
        return {**parameters, 'session_id': session_id}

    @property
    def camera_landmarks(self):
        """Whether the lane node publishes camera landmark events (`publish_landmarks`)."""
        return bool(self.parameters(session_id='').get('publish_landmarks', False))

    def tracker_snapshot(self):
        """What drives the lane and the Basic bypass: the selection and the entry that was run."""
        return {
            role: {'selection': name, 'entry': deepcopy(self.trackers[name])}
            for role, name in (('lane', self.tracker), ('bypass', self.bypass_tracker))
        }


def load(profile, scene, limits, overrides, *, trackers, basic_scene=None, course_scene=None):
    """Validate the live inputs before the launch creates a session or starts children."""
    _keys(profile, (
        {'profile_revision'} | _PROFILE_DOUBLES | _PROFILE_DIMENSIONS |
        _PROFILE_MOUNTS_AND_ANGLES | _PROFILE_INTEGER_MAX.keys()
    ), 'profile.yaml')
    _keys(limits, _LIMIT_DOUBLES, 'practice_limits.yaml')
    selections = {'obstacle', 'camera', 'lidar'}
    _keys(overrides, selections, 'practice launch selections', allow_extra=True)
    task = overrides.get('task', 'obstacle_stop')
    if task not in tasks.known_ids():
        raise ValueError(f'practice launch task: unknown task {task!r}')
    allowed = selections | {'task', 'tracker', 'bypass_tracker', 'odom_error'}
    if tasks.course_marks(task):
        allowed |= {'crossing', 'marks'} | {f'basic_{key}' for key in _BASIC_PERMISSIONS}
    if unknown := overrides.keys() - allowed:
        raise ValueError(f'practice launch selections: unknown keys {sorted(map(repr, unknown))}')
    _text(profile['profile_revision'], 'profile.yaml.profile_revision')
    validate_trackers(trackers)
    tracker = overrides.get('tracker', DEFAULT_TRACKER)
    if tracker not in trackers:
        raise ValueError(f'practice launch tracker: unknown tracker {tracker!r}; known {sorted(trackers)}')
    bypass_tracker = overrides.get('bypass_tracker', DEFAULT_BYPASS_TRACKER)
    if bypass_tracker not in trackers:
        raise ValueError(
            f'practice launch bypass tracker: unknown bypass tracker {bypass_tracker!r}; '
            f'known {sorted(trackers)}')
    odom_error = overrides.get('odom_error', DEFAULT_ODOM_ERROR)
    if odom_error not in ODOM_ERROR_PRESETS:
        raise ValueError(
            f'practice launch odom_error: unknown preset {odom_error!r}; known {sorted(ODOM_ERROR_PRESETS)}')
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
    # Inclusive horizontal_fov range in SDFormat 14 camera.sdf.
    if not 0.1 <= profile['camera_horizontal_fov'] <= 6.283186:
        raise ValueError('profile.yaml.camera_horizontal_fov: must be between 0.1 and 6.283186 rad')
    if profile['laser_min_angle'] >= profile['laser_max_angle']:
        raise ValueError('profile.yaml: laser_min_angle must be less than laser_max_angle')
    if profile['max_steering'] >= 1.4:
        raise ValueError('profile.yaml.max_steering: must be below 1.4 rad')
    validate_limits(limits, profile['max_speed'])
    if course_scene is not None:
        if tasks.course_marks(task):
            raise ValueError('A course scene runs the Qualification task; the Basic task has its own scene')
        _validate_course_scene(course_scene, overrides['obstacle'])
        scene = deepcopy(course_scene)
    elif tasks.course_marks(task):
        if profile['max_speed'] > 0.24:
            raise ValueError('profile.yaml.max_speed: Basic observation bounds require at most 0.24 m/s')
        scene = _select_basic_scene(basic_scene, profile, limits, overrides)
    else:
        _validate_scene(scene, overrides['obstacle'])
        if 'basic' in scene:
            raise ValueError('qualification scene.basic: select the Basic task for a Basic scene')
    return EffectiveSession(
        profile, scene, limits, task=task, tracker=tracker, bypass_tracker=bypass_tracker, trackers=deepcopy(trackers),
        odom_error=odom_error,
        **{name: overrides[name] for name in selections},
    )


def recorded_lane_parameters(manifest):
    """Reconstruct historical lane settings without applying today's live profile rules."""
    if manifest.get('environment') == 'Physical':
        # A physical session has no simulator scene; the launch recorded the exact parameters the
        # lane node ran with.
        parameters = manifest['parameters']
    else:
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
