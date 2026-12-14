#!/usr/bin/env python3
"""Drive one Intermediate simulation run (T12) through the normal mission and authority."""
import json
import os
import signal

from uamc_interfaces.msg import DecisionRecord, RouteProgress

from practice_smoke import child_pid, stop_from_other_client
from signal_smoke import SignalProbe, run_smoke, seconds

CASES = ('nominal', 'crosswalk', 'red_green', 'bypass_blocked', 'lane_dropout', 'kerb_pedestrian')
# The hold each case shows, by the mission phase it holds in (none for nominal).
HOLD_PHASE = {'kerb_pedestrian': 'waiting_crosswalk', 'crosswalk': 'waiting_crosswalk', 'red_green': 'waiting_signal', 'bypass_blocked': 'wait_bypass'}
# How long the hold may take to begin: the obstruction lies about two thirds along the route.
HOLD_WAIT_S = {'bypass_blocked': 400}


class IntermediateProbe(SignalProbe):
    task = 'intermediate'

    def __init__(self):
        super().__init__()
        # (sim seconds, reference_source, reason) of every decision record (B8).
        self.records = []
        self.create_subscription(DecisionRecord, '/mission/decision_record', self.on_record, 50)

    def on_record(self, message):
        if self.clock is not None:
            self.records.append((self.now_s(), message.reference_source, message.reason))


def trial(probe, case, destination, trace):
    probe.await_condition(lambda: probe.authority and probe.clock and probe.control.service_is_ready()
                          and probe.drive.server_is_ready(), 45, 'controls and clock')
    probe.await_condition(lambda: probe.authority.ready, 60, 'intermediate Ready')
    settings_path, = destination.glob('*/session.json')
    settings = json.loads(settings_path.read_text())
    if settings['task'] != 'intermediate' or settings['intermediate_case'] != case:
        raise RuntimeError('Observed session does not match intermediate scenario')
    probe.standstill_speed = settings['limits']['standstill_speed_mps']
    trace.update(session_id=settings['session_id'], record=str(settings_path.parent))
    arm = probe.apply('arm')
    if not arm.accepted:
        raise RuntimeError(f'Arm rejected: {arm.reason}')
    probe.await_condition(lambda: probe.authority.armed and probe.progress is not None
                          and probe.progress.status == RouteProgress.LOCALISED, 15, 'localised route after Arm')
    trace.update(arm_id=arm.arm_id, start_s=probe.now_s())
    goal = probe.start(arm.arm_id)
    if not goal.accepted:
        raise RuntimeError('Intermediate Start rejected')
    if case == 'lane_dropout':
        # B8: freeze the lane camera's node on the road to the ring, then resume it.
        log = destination / 'launch.log'
        probe.await_condition(lambda: probe.progress.route_s_m >= 4.5, 120, 'route position 4.5 m')
        before = [r for r in probe.records if r[1] == 'lane_tracker']
        pid = child_pid(log, 'lane_perception')
        os.kill(pid, signal.SIGSTOP)
        stopped = probe.now_s()
        try:
            probe.wait_sim(3.0)
        finally:
            os.kill(pid, signal.SIGCONT)
        resumed = probe.now_s()
        probe.await_condition(
            lambda: any(r[0] > resumed and r[1] == 'lane_tracker' for r in probe.records),
            60, 'lane steering after the resume')
        during = [r for r in probe.records if stopped < r[0] < resumed]
        trace.update(lane_dropout_s=[stopped, resumed],
                     lane_before=bool(before),
                     fallback_reason=next((r[2] for r in during if r[1] == 'course_reference'), ''))
        if not before:
            raise RuntimeError('No lane steering before the dropout')
        if 'Lane observation stale' not in trace['fallback_reason']:
            raise RuntimeError(f"No stale-lane fallback during the dropout: {trace['fallback_reason']!r}")
    if case in HOLD_PHASE:
        probe.hold_phase = HOLD_PHASE[case]
        probe.await_condition(probe.held, HOLD_WAIT_S.get(case, 60), f'{probe.hold_phase} hold')
        trace['hold_start_s'] = probe.now_s()
        trace['run_id'] = probe.mission.identity.run_id
        if case in ('crosswalk', 'kerb_pedestrian'):
            clear = settings['truth_observer']['parameters']['occupied_until_s']
            if trace['hold_start_s'] > clear - 2.0:
                raise RuntimeError('Crosswalk hold began too late for the scheduled crossing')
        probe.wait_sim(1.0)
        if not probe.held():
            raise RuntimeError('Hold did not remain at measured standstill')
        trace['hold_end_s'] = probe.now_s()
    expected = 1
    if case == 'bypass_blocked':
        # The refusal holds in front of the post with its reason; nothing passes it. Stop ends the run.
        trace['refusal_reason'] = probe.mission.reason
        probe.wait_sim(5.0)
        if not probe.held():
            raise RuntimeError('Refused bypass did not remain at measured standstill')
        trace['hold_end_s'] = probe.now_s()
        stop_from_other_client(probe)
        expected = 2
    probe.await_condition(lambda: probe.result is not None, 600, 'terminal intermediate result',
                          stall_s=90)
    result = probe.result
    trace.update(run_id=result.identity.run_id, outcome=result.outcome,
                 result_s=seconds(result.header.stamp), reason=result.reason)
    if result.outcome != expected or result.identity.session_id != settings['session_id']:
        raise RuntimeError(f'Unexpected intermediate result {result.outcome}: {result.reason}')
    result_future = goal.get_result_async()
    probe.await_condition(result_future.done, 10, 'intermediate action result')
    action_result = result_future.result().result
    if action_result.outcome != expected or action_result.run_id != result.identity.run_id:
        raise RuntimeError('Action result differs from recorded result')
    probe.wait_sim(1.0)
    if probe.authority.armed or probe.authority.permitted or abs(probe.motion.speed_mps) > probe.standstill_speed:
        raise RuntimeError('Terminal run did not remain neutral')


def main():
    return run_smoke(__doc__, CASES, 'intermediate', 'intermediate_case', trial, IntermediateProbe)


if __name__ == '__main__':
    raise SystemExit(main())
