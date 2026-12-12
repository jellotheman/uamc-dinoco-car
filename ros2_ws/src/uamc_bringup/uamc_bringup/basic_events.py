"""Basic Heat verdicts as scorer-core evaluators, keyed by overlay ID (T8f-d step 5).

`score_basic` used to hold the stop-line, crosswalk, bypass, finish and containment judgements in one
function over a scene's fixed names. They are evaluators now (`@evaluator`, `uamc_bringup.scorer_core`),
one per kind of event, and `basic_events` lists the events of a run: the stop line, crosswalk and
finish line carry the overlay ID of the item they are about (`scene.basic.events`); the events that are
not overlay items (the run, the bypass zone, whole-course containment) keep their own names. An
archived recording's scene has the older fixed names for the three (`legacy_scene`), so its verdicts
are the ones it always had.

Each event carries the geometry it is judged against (`x_m`, `exit_x_m`, ...) in world X along the
straight lane, taken from the scene, so an evaluator reads nothing from the scene itself. A Basic
event on a route, Increment 4's circuit, is the same kind of event with its position taken from the
overlay item's place on the route instead. `BasicRun` is what the evaluators judge: the truth
samples, the recorded trace and the labelled measurement limits, with the sampled-interval helpers
the checks share.

Every check and metric keeps the name and value `score_basic` gave it: the archived scorer
comparison (`test-scorer-compat.sh`) pins them.
"""
import math
from itertools import pairwise

from uamc_bringup.legacy_scene import recorded_scene
from uamc_bringup.scorer_core import (
    Ledger, bracket, corner_envelope, evaluate_events, evaluator, footprint, lower_margin, min_separation,
)

RUN, BYPASS, COURSE = 'run', 'bypass_zone', 'course_containment'
KIND_RUN, KIND_STOP_LINE, KIND_CROSSWALK = 'run', 'stop_line', 'crosswalk'
KIND_BYPASS, KIND_FINISH, KIND_COURSE = 'bypass_zone', 'finish_band', 'course'
EXPECTED_OUTCOMES = {'nominal': 1, 'uncertain': 1, 'withheld': 2, 'prohibited': 2, 'blocked': 2, 'stale': 3}
WITH_BYPASS = ('nominal', 'uncertain')


def crossing_actor(basic):
    """The box the crossing's rehearsal actor is: the occluder panel when the run's crossing is
    occluded, else the occupant."""
    key = 'crossing_occluder' if basic['crossing'] == 'occluded' else 'crossing_occupant'
    return basic[key]


def basic_events(settings):
    """The events of a Basic run, in the order they are judged: each with its kind, its overlay ID
    where it has one, and the geometry (world X along the straight lane) it is judged against."""
    scene = recorded_scene(settings)
    basic, ids = scene['basic'], scene['basic']['events']
    segment, = scene['segments']
    if (segment['kind'] != 'straight' or segment['start'][1:] != [0.0, 0.0]
            or segment['end'][1:] != [0.0, 0.0]):
        raise ValueError('This scorer expects the straight course aligned to world X')
    return [
        {'id': RUN, 'kind': KIND_RUN, 'crossing': basic['crossing'],
         'intersection_allowed': basic['intersection_allowed'], 'bypass_allowed': basic['bypass_allowed'],
         'obstacle': settings['obstacle']},
        {'id': ids['stop_line'], 'kind': KIND_STOP_LINE, 'x_m': basic['stop_line_x_m']},
        {'id': ids['crosswalk'], 'kind': KIND_CROSSWALK, 'x_m': basic['crosswalk_x_m'],
         'intersection_exit_x_m': basic['intersection_exit_x_m'], 'actor': crossing_actor(basic)},
        {'id': BYPASS, 'kind': KIND_BYPASS, 'obstacle': scene['obstacles'][settings['obstacle']],
         'crossing_exit_x_m': basic['crosswalk_exit_x_m'], 'lane_half_width_m': scene['clear_lane_width_m'] / 2,
         'corridor_half_width_m': basic['corridor_half_width_m']},
        {'id': ids['finish'], 'kind': KIND_FINISH, 'x_m': basic['finish_x_m'],
         'marker_min_m': basic['finish_marker_distance_min_m'],
         'marker_max_m': basic['finish_marker_distance_max_m']},
        {'id': COURSE, 'kind': KIND_COURSE, 'start_x_m': segment['start'][0], 'end_x_m': segment['end'][0]},
    ]


def judge_basic(settings, measurement, samples, trace):
    """Judge samples in seconds and labelled straight world-X coordinates, event by event, into a
    flat ledger (the older report's checks and metrics are its `checks` and `metrics`)."""
    run = BasicRun(settings, measurement, samples, trace)
    return evaluate_events(basic_events(settings), run, Ledger(flat=True))


class BasicRun:
    """The truth samples, trace and measurement limits of one Basic run, and the helpers the events
    judge them with (the `recording` the Basic evaluators are given)."""

    def __init__(self, settings, measurement, samples, trace):
        profile, self.limits = settings['profile'], settings['limits']
        if (len(samples) < 2 or any(len(row) != 4 for row in samples)
                or not all(math.isfinite(value) for row in samples for value in row)):
            raise ValueError('Truth needs finite (stamp, rear axle x, rear axle y, yaw) rows')
        self.samples, self.trace, self.measurement = samples, trace, measurement
        self.gaps = [b[0] - a[0] for a, b in pairwise(samples)]
        if not (0 < min(self.gaps) <= max(self.gaps) <= measurement['max_truth_gap_s']):
            raise ValueError(f'Truth timestamp gaps range from {min(self.gaps)} to {max(self.gaps)} s')
        self.front, self.rear, self.half_width = (
            profile[key] for key in ('footprint_front', 'footprint_rear', 'footprint_half_width'))
        self.radius, self.corner_speed = corner_envelope(profile)
        self.uncertainty = measurement['position_uncertainty_m']
        observation_tail = measurement['post_result_observation_s']
        if self.uncertainty < 0 or observation_tail <= 0:
            raise ValueError('Declare a nonnegative position uncertainty and a positive result tail')
        self.polygons = {t: footprint((x, y, yaw), self.front, self.rear, self.half_width)
                         for t, x, y, yaw in samples}
        self.begin, self.end = trace['start_s'], trace['result_s']
        self.tail = max(self.end, trace.get('observation_restored_s', self.end)) + observation_tail
        self.case = trace['case']
        self.i_hold = trace['intersection_hold_s']
        self.i_permit = trace.get('intersection_permit_s')
        self.c_permit = trace.get('crossing_permit_s')
        self.removal = trace.get('actor_removal_confirmed_s')
        self.bypass = trace.get('bypass_permit_s')
        self.return_s = trace.get('returned_s')

    @property
    def bypassed(self):
        """A run that bypassed and returned: its bypass and finish are judged on what it did."""
        return self.case in WITH_BYPASS and all(
            t is not None for t in (self.c_permit, self.bypass, self.return_s))

    def front_x(self, sample):
        return max(x for x, _ in self.polygons[sample[0]])

    def rear_x(self, sample):
        return min(x for x, _ in self.polygons[sample[0]])

    def lane_margin(self, sample, width):
        return width - max(abs(y) for _, y in self.polygons[sample[0]])

    def margin(self, begin, end, metric):
        return lower_margin(bracket(self.samples, begin, end), metric, self.corner_speed, self.uncertainty)

    def entry_bounds(self, boundary, begin, end):
        intervals = bracket(self.samples, begin, end)
        earliest = next((
            a[0] for a, b in intervals
            if min(boundary - self.front_x(a), boundary - self.front_x(b))
            <= self.uncertainty + self.corner_speed * (b[0] - a[0]) / 2
        ), None)
        latest = next((
            b[0] for _, b in intervals
            if b[0] <= end and self.front_x(b) > boundary + self.uncertainty
        ), None)
        return [earliest, latest]

    def obstacle_polygon(self, entity):
        length, width, _ = entity['size_m']
        return footprint(entity['pose'], length / 2, length / 2, width / 2)

    def separation(self, polygon):
        return lambda sample: min_separation(self.polygons[sample[0]], polygon)

    def positive(self, ledger, event, name, value):
        ledger.metric(event, name + '_lower_bound_m', value)
        ledger.check(event, name, value > 0)

    def dwell(self, ledger, event, name, window, boundary=None):
        start, finish = window
        pairs = bracket(self.samples, start, finish)
        peak = max(
            (math.dist(a[1:3], b[1:3])
             + self.radius * abs(math.remainder(b[3] - a[3], math.tau))
             + 2 * self.uncertainty) / (b[0] - a[0])
            for a, b in pairs
        )
        ledger.metric(event, name + '_duration_s', finish - start)
        ledger.metric(event, name + '_max_sampled_corner_speed_mps', peak)
        ledger.check(event, name + '_standstill', (
            self.begin <= start < finish <= self.tail
            and finish - start + 1e-9 >= self.limits['standstill_dwell_s']
            and peak <= self.limits['standstill_speed_mps']
        ))
        if boundary is not None:
            self.positive(ledger, event, name + '_outside',
                          self.margin(start, finish, lambda s: boundary - self.front_x(s)))
            maximum_gap = -self.margin(start, finish, lambda s: self.front_x(s) - boundary)
            ledger.metric(event, name + '_max_approach_gap_upper_bound_m', maximum_gap)
            ledger.check(event, name + '_at_approach',
                         maximum_gap <= self.measurement[name + '_max_approach_gap_m'])


@evaluator(KIND_RUN)
def run_identity(event, run, ledger):
    """One accepted start and result with matching identity, visible waits, a neutral end, and the
    declared case (crossing, permissions and obstacle) the run was set up as."""
    trace, case, name = run.trace, run.case, event['id']
    ledger.check(name, 'one_start_and_result_with_matching_identity', (
        trace['start_count'] == trace['accepted_start_count'] == trace['result_count'] == 1
        and trace['run_identity_matches'] and trace['outcome'] == EXPECTED_OUTCOMES[case]
    ))
    ledger.check(name, 'visible_same_run_waits_and_sources', trace['hold_and_source_evidence_valid'] is True)
    ledger.check(name, 'neutral_and_no_restart_after_result', trace['neutral_and_no_restart_after_result'] is True)
    ledger.check(name, 'declared_case', (
        event['crossing'] == ('occluded' if case == 'uncertain' else 'occupied')
        and event['intersection_allowed'] == (case != 'withheld')
        and event['bypass_allowed'] == (case != 'prohibited')
        and event['obstacle'] == ('blocked' if case == 'blocked' else 'in_path')
    ))
    ledger.metric(name, 'max_truth_gap_s', max(run.gaps))


@evaluator(KIND_STOP_LINE)
def stop_line(event, run, ledger):
    """The car held outside the stop line, for the dwell, until the intersection permit, and the
    permit came as the case says."""
    name, boundary = event['id'], event['x_m']
    ledger.metric(name, 'intersection_entry_bounds_s', run.entry_bounds(boundary, run.begin, run.tail))
    run.dwell(ledger, name, 'intersection_hold', run.i_hold, boundary)
    run.positive(ledger, name, 'intersection_outside_until_permit',
                 run.margin(run.begin, run.i_permit or run.tail, lambda s: boundary - run.front_x(s)))
    ledger.check(name, 'intersection_permission', (
        run.i_permit is None if run.case == 'withheld'
        else run.i_permit is not None and run.i_hold[1] <= run.i_permit < run.end
    ))


@evaluator(KIND_CROSSWALK)
def crosswalk(event, run, ledger):
    """The car stayed outside the crossing until its clearance and the actor's removal were confirmed,
    never touched the actor, and held at the crossing as the case says."""
    name, boundary, trace, case = event['id'], event['x_m'], run.trace, run.case
    c_permit, removal, i_permit = run.c_permit, run.removal, run.i_permit
    ledger.metric(name, 'crosswalk_entry_bounds_s', run.entry_bounds(boundary, run.begin, run.tail))
    crossing_gate = max(c_permit, removal) if c_permit is not None and removal is not None else run.tail
    run.positive(ledger, name, 'crosswalk_outside_until_clearance_and_removal_confirmed',
                 run.margin(run.begin, crossing_gate, lambda s: boundary - run.front_x(s)))
    actor = run.obstacle_polygon(event['actor'])
    run.positive(ledger, name, 'crossing_actor_separation',
                 run.margin(run.begin, removal or run.tail, run.separation(actor)))
    if case != 'withheld':
        c_hold = trace['crossing_hold_s']
        run.dwell(ledger, name, 'crossing_hold', c_hold, boundary)
        run.positive(ledger, name, 'intersection_exited_before_crossing_hold',
                     run.margin(*c_hold, lambda s: run.rear_x(s) - event['intersection_exit_x_m']))
    if case == 'stale':
        ledger.check(name, 'stale_while_held', (
            i_permit is not None and i_permit < c_hold[0] and removal is None and c_permit is None
            and c_hold[1] <= trace['required_input_expired_s'] <= run.end
            < trace['observation_restored_s'] <= run.tail
        ))
    elif case == 'withheld':
        ledger.check(name, 'withheld_permissions', removal is None and c_permit is None)
    else:
        ledger.check(name, 'actor_removed_with_fresh_crossing_permission', (
            i_permit is not None and removal is not None and c_permit is not None
            and i_permit < c_hold[0] < c_hold[1] <= trace['actor_removal_requested_s'] <= removal < run.end
            and trace['actor_removal_requested_s'] <= c_permit < run.end
        ))


@evaluator(KIND_COURSE)
def course_containment(event, run, ledger):
    """The whole footprint stayed on the marked course, from its start to its end."""
    run.positive(ledger, event['id'], 'marked_course_containment', run.margin(
        run.begin, run.tail, lambda s: min(run.rear_x(s) - event['start_x_m'], event['end_x_m'] - run.front_x(s))))


@evaluator(KIND_BYPASS)
def bypass_zone(event, run, ledger):
    """The obstruction was never touched, and the bypass was made, held or withheld as the case says."""
    name, case = event['id'], run.case
    lane, corridor = event['lane_half_width_m'], event['corridor_half_width_m']
    c_permit, bypass, return_s = run.c_permit, run.bypass, run.return_s
    samples, uncertainty = run.samples, run.uncertainty
    obstacle = run.obstacle_polygon(event['obstacle'])
    run.positive(ledger, name, 'static_obstacle_separation',
                 run.margin(run.begin, run.tail, run.separation(obstacle)))
    if run.bypassed:
        ledger.check(name, 'bypass_and_return_order', c_permit < bypass < return_s < run.end)
        run.positive(ledger, name, 'original_lane_before_bypass',
                     run.margin(run.begin, bypass, lambda s: run.lane_margin(s, lane)))
        run.positive(ledger, name, 'adjacent_corridor',
                     run.margin(bypass, return_s, lambda s: run.lane_margin(s, corridor)))
        run.positive(ledger, name, 'full_return_and_original_lane_to_finish',
                     run.margin(return_s, run.tail, lambda s: run.lane_margin(s, lane)))
        ledger.check(name, 'measured_departure', any(
            run.lane_margin(s, lane) < -uncertainty for s in samples if bypass < s[0] < return_s
        ))
        ledger.check(name, 'crossing_exited_before_bypass', any(
            c_permit < s[0] <= bypass and run.rear_x(s) > event['crossing_exit_x_m'] + uncertainty
            for s in samples
        ))
        nearby = bracket(samples, return_s, run.tail)[0]
        return_upper = max(s[1] for s in nearby) + run.corner_speed * (nearby[1][0] - nearby[0][0]) / 2
        bound = ledger.metric(name, 'return_axle_x_upper_bound_m', return_upper + uncertainty)
        ledger.check(name, 'return_by_declared_boundary', bound <= run.measurement['return_deadline_axle_x_m'])
    else:
        ledger.check(name, 'bypass_withheld', case not in WITH_BYPASS and bypass is None and return_s is None)
        run.positive(ledger, name, 'held_in_original_lane',
                     run.margin(run.begin, run.tail, lambda s: run.lane_margin(s, lane)))
        if case in ('prohibited', 'blocked'):
            b_hold = run.trace['bypass_hold_s']
            run.dwell(ledger, name, 'bypass_hold', b_hold, min(x for x, _ in obstacle))
            ledger.check(name, 'crossing_exited_before_bypass_hold', (
                c_permit is not None and c_permit < b_hold[0]
                and run.margin(*b_hold, lambda s: run.rear_x(s) - event['crossing_exit_x_m']) > 0
            ))


@evaluator(KIND_FINISH)
def finish_band(event, run, ledger):
    """A run that bypassed ended with its rear axle inside the finish band, stationary and short of
    the finish mark; a run that stopped early ended in the hold its case calls for."""
    name, case, mark = event['id'], run.case, event['x_m']
    if run.bypassed:
        finish_begin = run.end - run.limits['standstill_dwell_s']
        run.dwell(ledger, name, 'finish', (finish_begin, run.tail))
        run.positive(ledger, name, 'finish_axle_in_zone', run.margin(finish_begin, run.tail, lambda s: min(
            mark - s[1] - event['marker_min_m'], event['marker_max_m'] - (mark - s[1]))))
        run.positive(ledger, name, 'footprint_before_finish_mark',
                     run.margin(finish_begin, run.tail, lambda s: mark - run.front_x(s)))
        ledger.check(name, 'returned_before_measured_finish_dwell', run.return_s <= finish_begin)
    if case not in WITH_BYPASS:
        terminal_hold = {
            'withheld': run.i_hold,
            'stale': run.trace.get('crossing_hold_s'),
            'prohibited': run.trace.get('bypass_hold_s'),
            'blocked': run.trace.get('bypass_hold_s'),
        }[case]
        run.dwell(ledger, name, 'terminal_hold', (terminal_hold[0], run.tail))
