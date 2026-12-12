"""Qualification verdicts as scorer-core evaluators (T8f-d step 5).

`score_practice` measures a finished run against the independent truth poses (lane margin, obstacle
clearance, course progress, the independent standstill); the four things it judges are evaluators
here, one per kind of event, like Basic's (`uamc_bringup.basic_events`). The Qualification course has
no overlay item to key them by, so its events keep their own names: the run, lane containment,
obstacle clearance and the finish stop. The numbers they are judged against are carried by the event
(the obstacle's place, the lane's last segment) or by the limits; what was measured is a
`PracticeMeasurement`.

Every check keeps the name and value `score_practice` gave it: the archived scorer comparison pins
them.
"""
from dataclasses import dataclass

from uamc_bringup.scorer_core import Ledger, evaluate_events, evaluator

RUN, LANE, OBSTACLE, FINISH = 'run', 'lane_containment', 'obstacle_clearance', 'finish_stop'
KIND_RUN, KIND_LANE, KIND_OBSTACLE, KIND_FINISH = (
    'practice_run', 'practice_lane', 'practice_obstacle', 'practice_finish')


@dataclass
class PracticeMeasurement:
    """What `score_practice` measured of a completed run, as the lower bounds its checks judge."""
    gaps: list                    # seconds between truth samples
    final_gap: float              # result stamp minus the last truth sample
    lane_margin: float            # lower bound on the clear-lane margin, metres
    course_progress_m: float
    min_clearance: float          # lower bound on the obstacle clearance, metres
    finish_clearance: float
    final_uncertainty: float
    independent_dwell: list       # truth pairs inside the final standstill window
    dwell_start_stamp: float | None   # stamp of the first pair of that window, or None
    dwell_start: float            # result stamp minus the required dwell
    independent_max: float        # fastest speed in that window, m/s
    authorized_neutral: bool


def practice_events(scene, settings):
    """The four events of a Qualification run, in the order they are judged."""
    lengths = [segment['length_m'] for segment in scene['segments']]
    return [
        {'id': RUN, 'kind': KIND_RUN},
        {'id': LANE, 'kind': KIND_LANE, 'last_segment_start_m': sum(lengths[:-1])},
        {'id': OBSTACLE, 'kind': KIND_OBSTACLE},
        {'id': FINISH, 'kind': KIND_FINISH, 'near_m': settings['limits']['stop_near_m'],
         'far_m': settings['limits']['stop_far_m'],
         'standstill_speed_mps': settings['limits']['standstill_speed_mps']},
    ]


def judge_practice(scene, settings, measurement):
    """Judge a measured Qualification run into a flat ledger."""
    return evaluate_events(practice_events(scene, settings), measurement, Ledger(flat=True))


@evaluator(KIND_RUN)
def truth_sampled_densely(event, measured, ledger):
    ledger.check(event['id'], 'truth_sampled_densely', (
        all(gap > 0 for gap in measured.gaps) and max(measured.gaps) <= 0.10 and measured.final_gap <= 0.10))


@evaluator(KIND_LANE)
def lane_containment(event, measured, ledger):
    """The whole footprint stayed in the clear lane, and the run got past the last segment's start."""
    ledger.check(event['id'], 'lane_margin_positive', measured.lane_margin > 0)
    ledger.check(event['id'], 'course_progress_past_last_segment',
                 measured.course_progress_m > event['last_segment_start_m'])


@evaluator(KIND_OBSTACLE)
def obstacle_clearance(event, measured, ledger):
    ledger.check(event['id'], 'obstacle_clearance_positive', measured.min_clearance > 0)


@evaluator(KIND_FINISH)
def finish_stop(event, measured, ledger):
    """The run ended in the stop band in front of the obstacle, stationary by the independent
    measure, and the authority held neutral after the result."""
    name = event['id']
    ledger.check(name, 'finish_not_nearer_than_band',
                 event['near_m'] <= measured.finish_clearance - measured.final_uncertainty)
    ledger.check(name, 'finish_not_farther_than_band',
                 measured.finish_clearance + measured.final_uncertainty <= event['far_m'])
    ledger.check(name, 'independent_standstill', (
        bool(measured.independent_dwell) and measured.dwell_start_stamp <= measured.dwell_start
        and measured.independent_max <= event['standstill_speed_mps']))
    ledger.check(name, 'authorized_neutral_after_result', measured.authorized_neutral)
