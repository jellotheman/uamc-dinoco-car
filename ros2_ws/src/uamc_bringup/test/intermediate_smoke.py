#!/usr/bin/env python3
"""Drive one Intermediate simulation run (T12) through the normal mission and authority."""
import json

from uamc_interfaces.msg import RouteProgress

from practice_smoke import stop_from_other_client
from signal_smoke import SignalProbe, run_smoke, seconds

CASES = ('nominal', 'crosswalk', 'red_green', 'bypass_blocked')
# The hold each case shows, by the mission phase it holds in (none for nominal).
HOLD_PHASE = {'crosswalk': 'waiting_crosswalk', 'red_green': 'waiting_signal', 'bypass_blocked': 'wait_bypass'}
# How long the hold may take to begin: the obstruction lies about two thirds along the route.
HOLD_WAIT_S = {'bypass_blocked': 400}


class IntermediateProbe(SignalProbe):
    task = 'intermediate'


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
    if case in HOLD_PHASE:
        probe.hold_phase = HOLD_PHASE[case]
        probe.await_condition(probe.held, HOLD_WAIT_S.get(case, 60), f'{probe.hold_phase} hold')
        trace['hold_start_s'] = probe.now_s()
        trace['run_id'] = probe.mission.identity.run_id
        if case == 'crosswalk':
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
    probe.await_condition(lambda: probe.result is not None, 600, 'terminal intermediate result')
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
