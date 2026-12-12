#!/usr/bin/env python3
"""Drive one roundabout simulation through the normal mission and authority."""
import json

from uamc_interfaces.msg import RouteProgress

from signal_smoke import SignalProbe, run_smoke, seconds

CASES = ('empty', 'wait', 'exit1', 'exit2', 'exit3')


class RoundaboutProbe(SignalProbe):
    task = 'roundabout'
    hold_phase = 'waiting_ring'


def trial(probe, case, destination, trace):
    probe.await_condition(lambda: probe.authority and probe.clock and probe.control.service_is_ready()
                          and probe.drive.server_is_ready(), 45, 'controls and clock')
    probe.await_condition(lambda: probe.authority.ready, 60, 'roundabout Ready')
    settings_path, = destination.glob('*/session.json')
    settings = json.loads(settings_path.read_text())
    if settings['task'] != 'roundabout' or settings['roundabout_case'] != case:
        raise RuntimeError('Observed session does not match roundabout scenario')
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
        raise RuntimeError('Roundabout Start rejected')
    if case == 'wait':
        wait_until = json.loads((settings_path.parent / settings['course_view']).read_text())[
            'scene_manifest']['roundabout']['wait_until_s']
        probe.await_condition(probe.held, 45, 'yield hold')
        trace['hold_start_s'] = probe.now_s()
        trace['run_id'] = probe.mission.identity.run_id
        if trace['hold_start_s'] > wait_until - 2.0:
            raise RuntimeError('Yield hold began too late for the scheduled ring car')
        probe.wait_sim(1.0)
        if not probe.held():
            raise RuntimeError('Yield hold did not remain at measured standstill')
        trace['hold_end_s'] = probe.now_s()
    probe.await_condition(lambda: probe.result is not None, 130, 'terminal roundabout result')
    result = probe.result
    trace.update(run_id=result.identity.run_id, outcome=result.outcome,
                 result_s=seconds(result.header.stamp), reason=result.reason)
    if result.outcome != 1 or result.identity.session_id != settings['session_id']:
        raise RuntimeError(f'Unexpected roundabout result {result.outcome}: {result.reason}')
    result_future = goal.get_result_async()
    probe.await_condition(result_future.done, 10, 'roundabout action result')
    action_result = result_future.result().result
    if action_result.outcome != 1 or action_result.run_id != result.identity.run_id:
        raise RuntimeError('Action result differs from recorded result')
    probe.wait_sim(1.0)
    if probe.authority.armed or probe.authority.permitted or abs(probe.motion.speed_mps) > probe.standstill_speed:
        raise RuntimeError('Terminal run did not remain neutral')


def main():
    return run_smoke(__doc__, CASES, 'roundabout', 'roundabout_case', trial, RoundaboutProbe)


if __name__ == '__main__':
    raise SystemExit(main())
