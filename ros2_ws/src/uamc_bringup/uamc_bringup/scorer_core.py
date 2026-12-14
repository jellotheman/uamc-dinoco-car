"""Shared scorer core: recording reader, truth geometry, per-event verdicts and one result format.

`score_practice` (Qualification), `score_basic` (Basic Heat) and `score_course` (a course
session) are thin task configurations over this module. Each one reads a recording with
`open_recording`, measures it with the geometry here, and writes what it finds into a `Ledger`
under stable event IDs. An event is one thing the run is judged on: a stop line, a crosswalk, a
bypass zone, a finish band, a signal, a bay. In a course session the event ID is the overlay ID
of that item; so it is in a Qualification or Basic session since T8f-d step 5 (the Basic stop line,
crosswalk and finish line; `basic_events`, `practice_events`). The events that are no overlay item
(`run`, `bypass_zone`, `course_containment`, `lane_containment`, ...) and an archived recording's
marks (`legacy_scene`) keep fixed names (`stop_line`, `crosswalk`, ...). The ledger gives every event a verdict and the run a verdict (`Ledger.verdict`),
the one result format every scorer shares.

To score a new kind of event, write an evaluator with `@evaluator("kind")` and list events of
that kind for the course; see the uamc_bringup README ("Scorer core").
"""
import bisect
from collections import Counter
from itertools import pairwise
import json
import math
from pathlib import Path
import warnings

from ament_index_python.packages import get_package_prefix, get_package_share_path
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message
from uamc_bringup import topics as topic_groups
from uamc_bringup.archive import decoded_fields, validate_topics
from uamc_interfaces.msg import RouteProgress


# --- Time and planar geometry -------------------------------------------------------------

def stamp(header):
    return header.stamp.sec + header.stamp.nanosec / 1e9


def yaw(quaternion):
    x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def point(pose, x, y):
    px, py, angle = pose
    return px + x * math.cos(angle) - y * math.sin(angle), py + x * math.sin(angle) + y * math.cos(angle)


def footprint(pose, front, rear, half_width):
    return [point(pose, x, y) for x, y in (
        (-rear, -half_width), (front, -half_width), (front, half_width), (-rear, half_width)
    )]


def truth_samples(recording, begin=-math.inf, end=math.inf):
    """(time, x, y, yaw) of the recorded truth between `begin` and `end`, in time order."""
    return sorted((stamp(m.header), m.pose.position.x, m.pose.position.y, yaw(m.pose.orientation))
                  for m in recording.messages('/sim/truth') if begin <= stamp(m.header) <= end)


def car_corners(recording, sample):
    """The recorded profile's footprint corners at a `truth_samples` sample."""
    profile = recording.settings['profile']
    return footprint(sample[1:], profile['footprint_front'], profile['footprint_rear'],
                     profile['footprint_half_width'])


def rectangle(x, y, angle, length, width):
    """Corners of a rectangle centred at (x, y) with `length` along `angle`."""
    c, s = math.cos(angle), math.sin(angle)
    return [(x + u * c - v * s, y + u * s + v * c)
            for u, v in ((-length / 2, -width / 2), (length / 2, -width / 2),
                         (length / 2, width / 2), (-length / 2, width / 2))]


def overlap(first, second):
    """Whether two convex polygons (corner lists) overlap (separating axis test)."""
    for polygon in (first, second):
        for (ax, ay), (bx, by) in zip(polygon, polygon[1:] + polygon[:1]):
            axis = (ay - by, bx - ax)
            spans = [[x * axis[0] + y * axis[1] for x, y in other] for other in (first, second)]
            if max(spans[0]) <= min(spans[1]) or max(spans[1]) <= min(spans[0]):
                return False
    return True


def edges(polygon):
    return zip(polygon, polygon[1:] + polygon[:1])


def projection_distance(point_xy, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    fraction = ((point_xy[0] - start[0]) * dx + (point_xy[1] - start[1]) * dy) / (dx*dx + dy*dy)
    fraction = max(0.0, min(fraction, 1.0))
    return math.dist(point_xy, (start[0] + fraction * dx, start[1] + fraction * dy)), fraction


def course_position(point_xy, segments):
    offset = 0.0
    best = (math.inf, 0.0)
    for segment in segments:
        sx, sy, heading = segment['start']
        length = segment['length_m']
        if segment['kind'] == 'arc':
            radius, turn = segment['radius_m'], segment['turn_rad']
            center_x, center_y = point(segment['start'], 0, math.copysign(radius, turn))
            start = math.atan2(sy - center_y, sx - center_x)
            target = math.atan2(point_xy[1] - center_y, point_xy[0] - center_x)
            delta = math.remainder(target - start, math.tau)
            fraction = max(0.0, min(delta / turn, 1.0))
            angle = start + turn * fraction
            distance = math.dist(point_xy, (center_x + radius*math.cos(angle), center_y + radius*math.sin(angle)))
        else:
            distance, fraction = projection_distance(point_xy, segment['start'][:2], segment['end'][:2])
        best = min(best, (distance, offset + fraction * length))
        offset += length
    return best


def min_separation(first, second):
    # Separating axes from both convex polygons detect overlap and touching.
    separate = False
    for a, b in list(edges(first)) + list(edges(second)):
        nx, ny = b[1] - a[1], a[0] - b[0]
        left = [nx*x + ny*y for x, y in first]
        right = [nx*x + ny*y for x, y in second]
        if max(left) < min(right) or max(right) < min(left):
            separate = True
            break
    if not separate:
        return 0.0
    return min(
        projection_distance(vertex, a, b)[0]
        for vertices, polygon in [(first, second), (second, first)]
        for vertex in vertices
        for a, b in edges(polygon)
    )


def samples_on_rectangle(polygon, spacing):
    for a, b in edges(polygon):
        steps = max(1, math.ceil(math.dist(a, b) / spacing))
        for index in range(steps):
            fraction = index / steps
            yield a[0] + fraction*(b[0] - a[0]), a[1] + fraction*(b[1] - a[1])


def corner_envelope(profile):
    radius = math.hypot(
        max(profile['footprint_front'], profile['footprint_rear']), profile['footprint_half_width']
    )
    speed = profile['max_speed'] * (1 + radius * math.tan(profile['max_steering']) / profile['wheelbase'])
    return radius, speed


def lane_margin_at(pose, profile, scene, spacing):
    """Clear-lane half width minus the footprint's worst distance from the centreline."""
    polygon = footprint(pose, profile['footprint_front'], profile['footprint_rear'], profile['footprint_half_width'])
    worst = max(course_position(vertex, scene['segments'])[0]
                for vertex in samples_on_rectangle(polygon, spacing))
    return scene['clear_lane_width_m'] / 2 - worst


def timing_margin(profile, max_gap):
    """Between-pose bound on corner motion: the worst corner speed over half the largest time gap."""
    _, max_corner_speed = corner_envelope(profile)
    return max_corner_speed * max_gap / 2


# --- Sampled-truth intervals --------------------------------------------------------------

def bracket(samples, begin, end):
    """Keep both endpoints of intervals intersecting the requested time span."""
    if not (samples[0][0] <= begin < end <= samples[-1][0]):
        raise ValueError(f"Truth does not cover [{begin}, {end}]")
    return [(a, b) for a, b in pairwise(samples) if a[0] < end and b[0] > begin]


def lower_margin(intervals, margin, corner_speed, position_uncertainty):
    # Distance to a boundary or static obstacle is 1-Lipschitz in corner motion.
    return min(
        min(margin(a), margin(b)) - corner_speed * (b[0] - a[0]) / 2
        for a, b in intervals
    ) - position_uncertainty


def one(values, description):
    if len(values) != 1:
        raise ValueError(f'Expected one {description}, found {len(values)}')
    return values[0]


def first(values, description):
    value = next(iter(values), None)
    if value is None:
        raise ValueError(f'Missing {description}')
    return value


# --- Recording reader ---------------------------------------------------------------------

class NotScorable(ValueError):
    """The recording cannot be scored by these scorers (they need the simulator's ground truth)."""


# The mission's route rules for a recording made before B3b, which does not hold them (the values the
# mission ran with then; config/route_rules.yaml is their source since).
def standstill_runs(truth, speed_limit):
    """[(first, last)] sample indexes of each stretch where the truth speed, from each sample to the
    next, stays at or below `speed_limit`: the run starts at the first sample of a still step and ends
    at the last sample of the last one, so its duration is the true standstill (a window-averaged
    speed would shorten it, or stretch it over the braking and pulling away)."""
    runs, begin = [], None
    for index in range(len(truth) - 1):
        sample, following = truth[index], truth[index + 1]
        still = math.dist(sample[1:3], following[1:3]) <= speed_limit * (following[0] - sample[0])
        if still and begin is None:
            begin = index
        elif not still and begin is not None:
            runs.append((begin, index))
            begin = None
    if begin is not None:
        runs.append((begin, len(truth) - 1))
    return runs


def front_margin(recording, sample, line):
    """How far the footprint's front is short of the line pose (negative once any corner is past)."""
    direction = math.cos(line['yaw']), math.sin(line['yaw'])
    return min((line['x'] - x) * direction[0] + (line['y'] - y) * direction[1]
               for x, y in car_corners(recording, sample))


# B9: crosswalks stop first; older recordings did not.
LEGACY_ROUTE_RULES = {'crosswalk_full_stop': False, 'crosswalk_release_window_m': 1.5, 'route_bypass_hold_distance_m': 0.5,
                      'route_bypass_offset_m': 0.10, 'route_bypass_length_m': 2.55,
                      'route_bypass_shift_out_end_m': 0.83, 'route_bypass_return_start_m': 1.52,
                      'route_bypass_aligned_lateral_m': 0.06, 'route_margin_m': 0.15}


def route_rules(settings):
    """The route rules the mission ran with: the recording's `route_rules`, any number it lacks
    being the legacy value."""
    return {**LEGACY_ROUTE_RULES, **settings.get('route_rules', {})}


def visit_key(feature_id, visit):
    """The ledger key of one visit (1-based pass along the planned route) of a course feature: its
    overlay ID for the first visit, so a route that passes each feature once keeps its keys, and
    `<id>@<visit>` for each later one."""
    return feature_id if visit == 1 else f'{feature_id}@{visit}'


# Topics read when the session is a course session (`scene.course`): the signal truth, the
# truth observer's observations, and the mission's task state and per-tick decision record.
COURSE_TOPICS = topic_groups.SCORER_COURSE_TOPICS
RUN_TOPICS = ('/sim/truth', '/mission/result', '/mission/status', '/drive/authorized', '/feedback/motion')


def installed_course_scene(name):
    """The course scene as the installed packages build it now (the manifest and the snapshot with
    its planned route), in the shape of a recorded `course_view.json`. Only for a recording made
    before the scene was recorded with it."""
    from uamc_sim.course_world import load_course_scene
    manifest, snapshot, _ = load_course_scene(
        name, get_package_share_path('uamc_sim'), get_package_share_path('uamc_course'),
        Path(get_package_prefix('uamc_course'), 'lib/uamc_course/course_export'), with_route=True)
    return {'scene_manifest': manifest, 'snapshot': snapshot}


def recorded_course_scene(directory, settings):
    """The course scene a course session was recorded with: its scene manifest (what to score)
    and the snapshot with the planned route (where each landmark is on it), both from the
    `course_view.json` beside `session.json`, so a recording scores the same later whatever is
    installed. A recording made before that file existed falls back to the installed scene, with
    a warning."""
    name = settings['scene']['course']['name']
    recorded = directory / settings['course_view'] if settings.get('course_view') else None
    if recorded is not None and recorded.is_file():
        document = json.loads(recorded.read_text())
        if 'scene_manifest' in document:
            return document
    warnings.warn(
        f'{directory}: the recording has no course scene of its own; scoring against the '
        f"installed '{name}' scene, which may differ from the one it was recorded with",
        stacklevel=2)
    return installed_course_scene(name)


class Recording:
    """One closed recording: the session settings, topic counts and decoded messages by topic.
    A course session also carries the `scene` it was recorded with (see `recorded_course_scene`)."""

    def __init__(self, directory, settings, counts, decoded, scene=None):
        self.directory, self.settings, self.counts, self.decoded = directory, settings, counts, decoded
        self.scene = scene

    @property
    def course(self):
        """The course block of a course session (`scene.course`), or None for an older scene."""
        return self.settings.get('scene', {}).get('course')

    @property
    def scene_manifest(self):
        """The scene manifest the course was recorded with: the events to score and their bounds."""
        return self.scene['scene_manifest']

    @property
    def landmark_passes(self):
        """`{overlay id: [route position of each pass]}` of the landmarks on the planned route."""
        route = self.scene['snapshot'].get('planned_route', {})
        return {item['id']: item['s'] for item in route.get('landmarks', [])}

    def messages(self, topic):
        return self.decoded.get(topic, [])


def open_recording(directory, *, extra_topics=(), receipt_times=None, topic_types=None):
    directory = Path(directory)
    settings = json.loads((directory / 'session.json').read_text())
    environment = settings.get('environment', 'Simulation')
    if environment != 'Simulation':
        raise NotScorable(
            f'{directory}: a {environment} session is not scored. The scorers measure against '
            "the simulator's /sim/truth ground truth, which a physical recording does not have; "
            'judge a physical run from the recorded topics and the tape measurements, and replay '
            'it with replay.launch.py to inspect it.')
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(directory / 'bag')), ConverterOptions('', ''))
    types = validate_topics(reader.get_all_topics_and_types())
    if topic_types is not None:
        topic_types.update(types)
    wanted = set(RUN_TOPICS)
    wanted.update(extra_topics)
    if settings.get('scene', {}).get('course'):
        wanted.update(COURSE_TOPICS)
    classes = {name: get_message(types[name]) for name in wanted & types.keys()}
    counts, decoded = Counter(), {name: [] for name in wanted}
    while reader.has_next():
        name, data, received = reader.read_next()
        counts[name] += 1
        if name in classes:
            decoded[name].append(decoded_fields(deserialize_message(data, classes[name])))
            if receipt_times is not None:
                receipt_times.setdefault(name, []).append(received)
    scene = recorded_course_scene(directory, settings) if settings.get('scene', {}).get('course') else None
    return Recording(directory, settings, counts, decoded, scene)


def open_record(directory, **options):
    """`open_recording` as the (settings, counts, decoded) triple the older scorers read."""
    recording = open_recording(directory, **options)
    return recording.settings, recording.counts, recording.decoded


# --- Per-event verdicts and the one result format -----------------------------------------

class Ledger:
    """Checks and metrics grouped by event ID: the one result a scorer produces.

    `check(event, name, value)` records a boolean outcome and `metric(event, name, value)` a
    measurement under the event. `verdict()` is the result format: the run passes when every
    check of every event passes, and each event reports its own pass, checks and metrics.

    With `flat=True` (the older scorers) check and metric names are also unique across the run
    and read back as `checks` and `metrics`, the flat dictionaries their reports have always
    carried. A course ledger (`flat=False`) reuses names across events.
    """

    def __init__(self, flat=False):
        self._flat = flat
        self._events = {}
        self._kinds = {}
        self._checks = {}
        self._metrics = {}

    def declare(self, event, kind):
        """Name the evaluator kind of an event, so a result says what the event was."""
        self._events.setdefault(event, {'checks': {}, 'metrics': {}})
        self._kinds[event] = kind

    def _slot(self, event, section, name, value, flat):
        slot = self._events.setdefault(event, {'checks': {}, 'metrics': {}})[section]
        if name in slot:
            raise ValueError(f'{section[:-1].capitalize()} {name!r} recorded twice for event {event!r}')
        if self._flat:
            if name in flat:
                raise ValueError(f'{section[:-1].capitalize()} {name!r} is used by two events')
            flat[name] = value
        slot[name] = value
        return value

    def check(self, event, name, value):
        return self._slot(event, 'checks', name, value, self._checks)

    def metric(self, event, name, value):
        return self._slot(event, 'metrics', name, value, self._metrics)

    @property
    def checks(self):
        if not self._flat:
            raise ValueError('Flat checks need Ledger(flat=True)')
        return self._checks

    @property
    def metrics(self):
        if not self._flat:
            raise ValueError('Flat metrics need Ledger(flat=True)')
        return self._metrics

    @property
    def passed(self):
        return all(all(slot['checks'].values()) for slot in self._events.values())

    def verdict(self):
        events = {}
        for event, slot in self._events.items():
            entry = {'pass': all(slot['checks'].values()),
                     'checks': dict(slot['checks']), 'metrics': dict(slot['metrics'])}
            if event in self._kinds:
                entry = {'kind': self._kinds[event], **entry}
            events[event] = entry
        return {'pass': self.passed, 'events': events}


def run_verdict(ledger, **header):
    """A scorer's result in the shared format: identifying fields, the run verdict, the events."""
    return {**header, **ledger.verdict()}


# --- Event evaluators ---------------------------------------------------------------------

EVALUATORS = {}


def evaluator(kind):
    """Register `function(event, recording, ledger)` as the evaluator of events of this kind.

    The function records its checks and metrics with `ledger.check(event['id'], ...)`.
    """
    def register(function):
        if kind in EVALUATORS:
            raise ValueError(f'Event kind {kind!r} already has an evaluator')
        EVALUATORS[kind] = function
        return function
    return register


def evaluate_events(events, recording, ledger=None):
    """Evaluate each event (`{'id', 'kind', ...}`) of a recording into a ledger by its ID."""
    ledger = Ledger() if ledger is None else ledger
    for event in events:
        kind = event['kind']
        if kind not in EVALUATORS:
            raise ValueError(f"No evaluator for event kind {kind!r} (event {event['id']!r})")
        ledger.declare(event['id'], kind)
        EVALUATORS[kind](event, recording, ledger)
    return ledger


KIND_LANDMARK_PASSED = 'landmark_passed'


def landmark_crossings(recording):
    """When the car first reached each overlay landmark on the planned route: `{id: (time, s)}`.

    From the simulator's truth, not from a detector: `/sim/route_truth` is `/sim/truth` projected
    onto the route path by the one arc-length path (`route_s_m`), and each landmark's route position
    is the course library's (`planned_route.landmarks` of the recorded scene). A landmark is
    reached at the first truth sample at or beyond its first pass. A detector that misses or
    invents a crossing therefore cannot change a driving verdict.
    """
    truth = sorted(recording.messages(ROUTE_TRUTH_TOPIC), key=lambda m: stamp(m.header))
    crossed = {}
    for landmark, passes in recording.landmark_passes.items():
        if not passes:
            continue
        reached = next((m for m in truth if m.route_s_m >= passes[0]), None)
        if reached is not None:
            crossed[landmark] = (stamp(reached.header), passes[0])
    return crossed


@evaluator(KIND_LANDMARK_PASSED)
def landmark_passed(event, recording, ledger):
    """The car passed the overlay landmark `event['id']`, after `event['after']` if one is named.

    The checks are that the landmark is on the planned route, that the car's true route position
    reached it, and that this came later than the previous landmark of the route (see
    `landmark_crossings`).
    """
    event_id, after = event['id'], event.get('after')
    crossings = landmark_crossings(recording)
    crossing = crossings.get(event_id)
    ledger.check(event_id, 'on_route', bool(recording.landmark_passes.get(event_id)))
    ledger.check(event_id, 'crossed', crossing is not None)
    if after is not None:
        earlier = crossings.get(after)
        ledger.check(event_id, 'after_' + after, crossing is not None and earlier is not None
                     and crossing[0] > earlier[0])
    ledger.metric(event_id, 'crossed_s', crossing[0] if crossing else None)
    ledger.metric(event_id, 's_m', crossing[1] if crossing else None)


def landmark_events(landmark_ids):
    """Events for landmarks passed in this order (a course's route order): each follows the last."""
    return [
        {'id': landmark, 'kind': KIND_LANDMARK_PASSED, **({'after': before} if before else {})}
        for before, landmark in zip([None, *landmark_ids], landmark_ids)
    ]


KIND_LOCALIZATION_ERROR = 'localization_error'
ROUTE_TRUTH_TOPIC = '/sim/route_truth'
ROUTE_PROGRESS_TOPIC = '/localization/route_progress'


def _route_truth_at(times, values, t):
    """Linear interpolation of the simulator's route position at time `t` (None outside)."""
    if not times or t < times[0] or t > times[-1]:
        return None
    index = bisect.bisect_left(times, t)
    if index == 0:
        return values[0]
    t0, t1 = times[index - 1], times[index]
    f = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
    return values[index - 1] + f * (values[index] - values[index - 1])


@evaluator(KIND_LOCALIZATION_ERROR)
def localization_error(event, recording, ledger):
    """The course matcher's along-route position against the simulator's truth (T5).

    `/localization/route_progress` (the matcher) against `/sim/route_truth` (the truth observer's
    projection of `/sim/truth` onto the same route path), both `route_s_m`, compared at the
    matcher's stamps. Bounds (provisional until C4) come from the event: `after_snap_m` for the
    `window_s` after each applied snap, `between_m` for the rest of the run.

    A run whose declared start is not the start the car was placed at (`scene.course.localization`)
    must instead be rejected at its first snap: a snap rejected before any was applied, status LOST
    with a reason, and no correction ever applied.
    """
    event_id = event['id']
    progress = sorted(recording.messages(ROUTE_PROGRESS_TOPIC), key=lambda m: stamp(m.header))
    truth = sorted(recording.messages(ROUTE_TRUTH_TOPIC), key=lambda m: stamp(m.header))
    ledger.check(event_id, 'progress_recorded', bool(progress))
    ledger.check(event_id, 'truth_recorded', bool(truth))
    if not progress or not truth:
        return
    block = (recording.course or {}).get('localization', {})
    declared, placed = block.get('declared_start'), block.get('placed_start')
    wrong_start = bool(declared and placed and declared != placed)
    ledger.metric(event_id, 'declared_start', declared)
    ledger.metric(event_id, 'placed_start', placed)
    ledger.metric(event_id, 'final_status', int(progress[-1].status))
    ledger.metric(event_id, 'snaps_accepted', int(progress[-1].snaps_accepted))
    ledger.metric(event_id, 'snaps_rejected', int(progress[-1].snaps_rejected))

    if wrong_start:
        first = next((m for m in progress if m.snaps_rejected > 0), None)
        ledger.check(event_id, 'first_snap_rejected', first is not None and first.snaps_accepted == 0)
        ledger.check(event_id, 'status_lost_reported',
                     first is not None and first.status == RouteProgress.LOST and 'rejected' in first.reason)
        ledger.check(event_id, 'no_correction_applied',
                     all(m.snaps_accepted == 0 and m.correction_landmark_id == '' for m in progress))
        ledger.metric(event_id, 'first_rejection_s', stamp(first.header) if first else None)
        ledger.metric(event_id, 'reason', first.reason if first else None)
        return

    truth_t = [stamp(m.header) for m in truth]
    truth_s = [m.route_s_m for m in truth]
    window_s = event.get('window_s', 0.5)
    apply_times, seen = [], 0
    for message in progress:
        if message.snaps_accepted > seen:
            apply_times.append(stamp(message.header))
            seen = message.snaps_accepted
    after, between = [], []
    for message in progress:
        t = stamp(message.header)
        if message.status == RouteProgress.UNINITIALISED:
            continue
        reference = _route_truth_at(truth_t, truth_s, t)
        if reference is None:
            continue
        error = abs(message.route_s_m - reference)
        windowed = any(0.0 <= t - applied <= window_s for applied in apply_times)
        (after if windowed else between).append(error)

    def p95(values):
        ordered = sorted(values)
        return ordered[int(0.95 * (len(ordered) - 1))] if ordered else None

    ledger.check(event_id, 'snaps_applied', bool(apply_times))
    ledger.check(event_id, 'no_snap_rejected', progress[-1].snaps_rejected == 0)
    ledger.check(event_id, 'not_lost', all(m.status != RouteProgress.LOST for m in progress))
    ledger.check(event_id, 'error_after_snap_within_bound',
                 bool(after) and max(after) <= event['after_snap_m'])
    ledger.check(event_id, 'error_between_snaps_within_bound',
                 bool(between) and max(between) <= event['between_m'])
    ledger.metric(event_id, 'after_snap_bound_m', event['after_snap_m'])
    ledger.metric(event_id, 'between_bound_m', event['between_m'])
    ledger.metric(event_id, 'after_snap_max_m', max(after) if after else None)
    ledger.metric(event_id, 'after_snap_p95_m', p95(after))
    ledger.metric(event_id, 'between_max_m', max(between) if between else None)
    ledger.metric(event_id, 'between_p95_m', p95(between))
    ledger.metric(event_id, 'samples', len(after) + len(between))
    ledger.metric(event_id, 'apply_times_s', apply_times)


def course_events(recording):
    """The events a course session is scored on: `scored_landmarks` and `scored_localization` of
    the scene manifest the session was recorded with (`Recording.scene_manifest`).

    The manifest (`uamc_sim/config/course_<name>.json`) lists overlay IDs by evaluator kind; the
    kinds are the keys of `EVALUATORS`. Landmarks are listed in route order.
    """
    if recording.course is None:
        raise NotScorable(f'{recording.directory}: not a course session (no scene.course)')
    manifest = recording.scene_manifest
    listed = manifest.get('scored_landmarks', {})
    unknown = sorted(set(listed) - {'comment', *EVALUATORS})
    if unknown:
        raise ValueError(f"{recording.course['name']} manifest: no evaluator for event kinds {unknown}")
    events = landmark_events(listed.get(KIND_LANDMARK_PASSED, []))
    # A recording with the course matcher's progress is also scored on its localization (T5).
    if getattr(recording, 'counts', {}).get(ROUTE_PROGRESS_TOPIC):
        bounds = manifest.get('scored_localization')
        if bounds is None:
            raise ValueError(
                f"{recording.course['name']} manifest: the recording has route progress but no "
                'scored_localization bounds')
        events.append({'id': 'localization', 'kind': KIND_LOCALIZATION_ERROR,
                       **{k: v for k, v in bounds.items() if k != 'comment'}})
    return events
