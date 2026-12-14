#!/usr/bin/env python3
"""Drive one signal-junction simulation through the normal mission and authority."""
from argparse import ArgumentParser
import json
import os
from pathlib import Path
import signal
import subprocess
import traceback

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from uamc_interfaces.action import DrivePractice
from uamc_interfaces.msg import RouteProgress, SignalObservation, ZoneObservation

from practice_smoke import PracticeProbe, stop_from_other_client
from uamc_bringup.observation_session import discard_oracle_recording

CASES = ('green', 'red', 'yellow', 'unknown', 'stale', 'blocked', 'red_green')


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class SignalProbe(PracticeProbe):
    # The roundabout smoke check subclasses this with its own task and hold phase.
    task = 'signal_junction'
    hold_phase = 'waiting_signal'

    def __init__(self):
        super().__init__()
        self.clock = self.progress = self.signals = self.zones = None
        self.result_count = 0
        self.create_subscription(Clock, '/clock', lambda m: self.observe('clock', m.clock),
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(RouteProgress, '/localization/route_progress',
                                 lambda m: self.observe('progress', m), 10)
        self.create_subscription(SignalObservation, '/perception/signals',
                                 lambda m: self.observe('signals', m), 10)
        self.create_subscription(ZoneObservation, '/perception/zones',
                                 lambda m: self.observe('zones', m), 10)

    def observe(self, attribute, value):
        if attribute == 'result':
            self.result_count += 1
        super().observe(attribute, value)

    def start_async(self, arm_id, session_id=None):
        return self.drive.send_goal_async(DrivePractice.Goal(
            session_id=session_id or self.authority.identity.session_id,
            arm_id=arm_id, task=self.task))

    def now_s(self):
        return seconds(self.clock)

    def held(self):
        return (self.mission is not None and self.mission.phase == self.hold_phase
                and self.authority.armed and not self.authority.permitted
                and self.motion is not None and self.motion.valid
                and abs(self.motion.speed_mps) <= self.standstill_speed)

    def wait_sim(self, duration):
        target = self.now_s() + duration
        self.await_condition(lambda: self.now_s() >= target, max(10, 5 * duration), 'hold interval')


def refuse_provider(probe, settings, trace, capability, provider):
    if settings.get('capability_providers', {}).get(capability) != provider:
        return False
    expected = f'Required capability {capability}'
    probe.await_condition(lambda: probe.authority and expected in probe.authority.reason, 60,
                          f'{capability} admission refusal')
    trace.update(session_id=settings['session_id'], blocker=probe.authority.reason)
    reply = probe.apply('arm')
    if reply.accepted or expected not in reply.reason:
        raise RuntimeError(f'Unexpected Arm reply: {reply.reason}')
    probe.await_condition(lambda: probe.command is not None, 10, 'neutral authorization')
    if (probe.authority.armed or probe.authority.permitted or probe.authority.identity.run_id
            or probe.command.command.drive.speed != 0 or probe.result is not None):
        raise RuntimeError('Refused provider granted motion or created a run')
    return True


def trial(probe, case, destination, trace):
    probe.await_condition(lambda: probe.authority and probe.clock and probe.control.service_is_ready()
                          and probe.drive.server_is_ready(), 45, 'controls and clock')
    settings_path, = destination.glob('*/session.json')
    settings = json.loads(settings_path.read_text())
    if refuse_provider(probe, settings, trace, 'signal_state', 'oracle'):
        return
    probe.await_condition(lambda: probe.authority.ready, 60, 'signal junction Ready')
    if settings['task'] != 'signal_junction' or settings['signal_case'] != case:
        raise RuntimeError('Observed session does not match signal scenario')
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
        raise RuntimeError('Signal junction Start rejected')
    if case != 'green':
        probe.await_condition(probe.held, 45, 'signal hold')
        trace['hold_start_s'] = probe.now_s()
        trace['run_id'] = probe.mission.identity.run_id
        probe.wait_sim(1.0)
        if not probe.held():
            raise RuntimeError('Signal hold did not remain at measured standstill')
        trace['hold_end_s'] = probe.now_s()
        if case != 'red_green':
            stop_from_other_client(probe)
    expected = 1 if case in ('green', 'red_green') else 2
    probe.await_condition(lambda: probe.result is not None, 110, 'terminal signal result')
    result = probe.result
    trace.update(run_id=result.identity.run_id, outcome=result.outcome,
                 result_s=seconds(result.header.stamp), reason=result.reason)
    if result.outcome != expected or result.identity.session_id != settings['session_id']:
        raise RuntimeError(f'Unexpected signal result {result.outcome}: {result.reason}')
    result_future = goal.get_result_async()
    probe.await_condition(result_future.done, 10, 'signal action result')
    action_result = result_future.result().result
    if action_result.outcome != expected or action_result.run_id != result.identity.run_id:
        raise RuntimeError('Action result differs from recorded result')
    probe.wait_sim(1.0)
    if probe.authority.armed or probe.authority.permitted or abs(probe.motion.speed_mps) > probe.standstill_speed:
        raise RuntimeError('Terminal run did not remain neutral')


def run_smoke(description, cases, task, case_argument, trial_function, probe_class, extra_launch=None):
    """Launch the course session for one case, drive it with `trial_function` and write check.json."""
    parser = ArgumentParser(description=description)
    parser.add_argument('scenario', choices=cases)
    parser.add_argument('evidence', type=Path)
    parser.add_argument('--launch-arg', action='append', default=[])
    args = parser.parse_args()
    destination = args.evidence.resolve() / args.scenario
    destination.mkdir(parents=True, exist_ok=False)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    launch_args = {'task': task, 'course': 'intermediate', 'obstacle': 'absent',
                   'headless': 'true', case_argument: args.scenario, 'record_root': str(destination),
                   'truth_dropout': '0', 'truth_latency_s': '0', **(extra_launch or {})}
    for item in args.launch_arg:
        name, sep, value = item.partition('=')
        if not sep:
            parser.error('--launch-arg requires NAME=VALUE')
        launch_args[name] = value
    command = ['ros2', 'launch', 'uamc_bringup', 'practice.launch.py']
    command.extend(f'{key}:={value}' for key, value in launch_args.items())
    trace = {'case': args.scenario, 'launch': command, 'ros_domain_id': os.environ.get('ROS_DOMAIN_ID', '')}
    rclpy.init()
    probe = probe_class()
    process = None
    try:
        with (destination / 'launch.log').open('w') as output:
            process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT,
                                       start_new_session=True)
            trial_function(probe, args.scenario, destination, trace)
        trace['probe_pass'] = True
    except Exception:
        trace['probe_pass'] = False
        traceback.print_exc()
        (destination / 'probe-error.log').write_text(traceback.format_exc())
    finally:
        probe.destroy_node()
        rclpy.shutdown()
        if process is not None and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(25)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
                trace['probe_pass'] = False
                trace['shutdown_error'] = 'Owning launch did not shut down after SIGINT'
        if process is not None:
            trace['launch_returncode'] = process.returncode
        if launch_args.get('oracle_detections') == 'true':
            for settings_path in destination.glob('*/session.json'):
                discard_oracle_recording(settings_path.parent)
        (destination / 'check.json').write_text(json.dumps(trace, indent=2) + '\n')
    print(json.dumps(trace, indent=2))
    return int(not trace['probe_pass'])


def main():
    return run_smoke(__doc__, CASES, 'signal_junction', 'signal_case', trial, SignalProbe)


if __name__ == '__main__':
    raise SystemExit(main())
