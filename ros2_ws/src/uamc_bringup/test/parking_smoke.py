#!/usr/bin/env python3
"""Drive one parking simulation through the normal mission and authority."""
import json

from uamc_interfaces.msg import RouteProgress

from practice_smoke import stop_from_other_client
from signal_smoke import SignalProbe, refuse_provider, run_smoke, seconds

CASES = ('free', 'occupied', 'uncertain')


class ParkingProbe(SignalProbe):
    task = 'parking'
    hold_phase = 'refused_bay'


def trial(probe, case, destination, trace):
    probe.await_condition(lambda: probe.authority and probe.clock and probe.control.service_is_ready()
                          and probe.drive.server_is_ready(), 45, 'controls and clock')
    settings_path, = destination.glob('*/session.json')
    settings = json.loads(settings_path.read_text())
    if refuse_provider(probe, settings, trace, 'camera_frames', 'missing'):
        return
    probe.await_condition(lambda: probe.authority.ready, 60, 'parking Ready')
    if settings['task'] != 'parking' or settings['parking_case'] != case:
        raise RuntimeError('Observed session does not match parking scenario')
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
        raise RuntimeError('Parking Start rejected')
    limits = settings['run_limits']
    deadline_probe = (case == 'free' and limits['run_deadline_s'] > 0 and
                      any(x.startswith('run_deadline_s:=') for x in trace['launch']))
    give_up_probe = (case == 'occupied' and limits['route_hold_give_up_s'] > 0 and
                     any(x.startswith('route_hold_give_up_s:=') for x in trace['launch']))
    if deadline_probe:
        probe.await_condition(lambda: probe.authority.permitted and probe.command is not None
                              and abs(probe.command.command.drive.speed) > 0.001, 45, 'permitted drive')
    if case != 'free':
        # A refusal holds on the road with its reason; nothing enters. Stop ends the run.
        probe.await_condition(probe.held, 60, 'refusal hold')
        trace['hold_start_s'] = probe.now_s()
        trace['run_id'] = probe.mission.identity.run_id
        trace['refusal_reason'] = probe.mission.reason
        probe.wait_sim(1.0)
        if not probe.held():
            raise RuntimeError('Refusal did not remain at measured standstill')
        trace['hold_end_s'] = probe.now_s()
        if not give_up_probe:
            stop_from_other_client(probe)
    expected = 3 if deadline_probe or give_up_probe else 1 if case == 'free' else 2
    probe.await_condition(lambda: probe.result is not None, 150, 'terminal parking result')
    result = probe.result
    trace.update(run_id=result.identity.run_id, outcome=result.outcome,
                 result_s=seconds(result.header.stamp), reason=result.reason)
    if result.outcome != expected or result.identity.session_id != settings['session_id']:
        raise RuntimeError(f'Unexpected parking result {result.outcome}: {result.reason}')
    result_future = goal.get_result_async()
    probe.await_condition(result_future.done, 10, 'parking action result')
    action_result = result_future.result().result
    if (action_result.outcome != expected or action_result.run_id != result.identity.run_id
            or action_result.progress_m != result.progress_m):
        raise RuntimeError('Action result differs from recorded result')
    if deadline_probe or give_up_probe:
        reason = 'Run deadline expired' if deadline_probe else 'Hold give-up: ' + trace['refusal_reason']
        probe.await_condition(lambda: probe.authority.revoked_run_id == result.identity.run_id
                              and probe.command and probe.command.command.drive.speed == 0,
                              10, 'neutral revoked run')
        if (result.reason != reason or action_result.reason != reason or result.identity.arm_id != arm.arm_id
                or probe.authority.revoked_outcome != 3 or probe.authority.revoked_reason != reason):
            raise RuntimeError('Terminal reason or identity mismatch')
        trace.update(progress_m=result.progress_m, revoked_run_id=probe.authority.revoked_run_id,
                     revoked_reason=probe.authority.revoked_reason, neutral_at_revocation=True)
        if deadline_probe and result.progress_m <= 0:
            raise RuntimeError('Deadline result has no route progress')
        count = probe.result_count
        late = probe.start(arm.arm_id)
        if late.accepted:
            raise RuntimeError('Old arm accepted a late Start')
        probe.wait_sim(1.0)
        if probe.result_count != count or probe.authority.permitted:
            raise RuntimeError('Late Start changed result or permission')
    probe.wait_sim(1.0)
    if probe.authority.armed or probe.authority.permitted or abs(probe.motion.speed_mps) > probe.standstill_speed:
        raise RuntimeError('Terminal run did not remain neutral')
    if deadline_probe or give_up_probe:
        trace['settled_speed_mps'] = probe.motion.speed_mps


def main():
    return run_smoke(__doc__, CASES, 'parking', 'parking_case', trial, ParkingProbe)


if __name__ == '__main__':
    raise SystemExit(main())
