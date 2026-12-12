#!/usr/bin/env python3
"""Exercise a Basic case through the normal practice launch and one Start."""

from argparse import ArgumentParser
import json
import os
from pathlib import Path
import signal
import subprocess
import traceback
from runpy import run_path

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from uamc_interfaces.action import DrivePractice
from uamc_interfaces.msg import ZoneObservation, ZoneState

from practice_smoke import PracticeProbe, child_pid, stop_from_other_client


SCORER = run_path(str(Path(__file__).resolve().parents[1] / 'scripts/score_basic'))


CASES = {
    'nominal': {},
    'uncertain': {'crossing': 'occluded'},
    'withheld': {'basic_intersection_allowed': 'false'},
    'prohibited': {'basic_bypass_allowed': 'false'},
    'blocked': {'obstacle': 'blocked'},
    'stale': {},
}


def seconds(time):
    return time.sec + time.nanosec / 1e9


class BasicProbe(PracticeProbe):
    def __init__(self):
        super().__init__()
        self.clock = None
        self.occupancy = None
        self.create_subscription(Clock, '/clock', lambda m: self.observe('clock', m.clock),
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(ZoneObservation, '/perception/zones',
                                 lambda m: self.observe('occupancy', m), 10)

    def start_async(self, arm_id, session_id=None):
        return self.drive.send_goal_async(DrivePractice.Goal(
            session_id=session_id or self.authority.identity.session_id, arm_id=arm_id, task='basic_heat',
        ))

    def sim_time(self):
        return seconds(self.clock)

    def wait_sim(self, duration, description):
        target = self.sim_time() + duration
        self.await_condition(lambda: self.sim_time() >= target, max(10, 5 * duration), description)

    def held(self, phase, reason, run_id=None):
        return (
            self.mission is not None and self.mission.phase == phase and self.mission.identity.run_id
            and (run_id is None or self.mission.identity.run_id == run_id)
            and any(word in self.mission.reason.lower() for word in reason)
            and self.authority.armed
            and not self.authority.permitted and self.authority.identity.run_id == self.mission.identity.run_id
            and self.motion is not None and self.motion.valid
            and abs(self.motion.speed_mps) <= self.standstill_speed
        )


def gz_command(args, settings, evidence, label):
    command = ['gz', *args]
    with (evidence / (label + '.log')).open('w') as output:
        output.write(json.dumps(command) + '\n')
        output.flush()
        result = subprocess.run(
            command, env={**os.environ, 'GZ_PARTITION': settings['gz_partition']},
            capture_output=True, text=True, timeout=7, check=False,
        )
        output.write(result.stdout + result.stderr)
        output.write(f'\nexit code {result.returncode}\n')
    if result.returncode:
        raise RuntimeError(f'Gazebo query failed. See {label}.log')
    return result.stdout


def confirm_removal(probe, settings, evidence, trace):
    basic = settings['scene']['basic']
    entity = SCORER['crossing_actor'](basic)['name']
    world = settings['scene']['world']
    partition = settings['gz_partition']
    if entity != 'basic_crossing_occupant' or not partition:
        raise RuntimeError('Manifest does not describe the expected crossing actor and partition')

    def models(label):
        reply = gz_command([
            'service', '-s', f'/world/{world}/scene/info', '--reqtype', 'gz.msgs.Empty',
            '--reptype', 'gz.msgs.Scene', '--timeout', '3000', '--req', '',
        ], settings, evidence, label)
        names = SCORER['gazebo_scene_names'](reply)
        if 'uamc' not in names:
            raise RuntimeError(f'Expected vehicle model missing. See {label}.log')
        return names

    if entity not in models('actor-before'):
        raise RuntimeError('Expected actor missing from the initial Gazebo scene')
    # Pump the observer once more so the recorded request lower bound is current.
    hold_reason = 'fresh clearance' if trace['case'] == 'uncertain' else 'occupied'
    probe.await_condition(lambda: probe.held('yield_crosswalk', (hold_reason,), trace['run_id']),
                          4, 'Occupied crossing hold before the removal request')
    lower_bound = probe.sim_time()
    reply = gz_command([
        'service', '-s', f'/world/{world}/remove', '--reqtype', 'gz.msgs.Entity',
        '--reptype', 'gz.msgs.Boolean', '--timeout', '3000',
        '--req', f'name: "{entity}" type: MODEL',
    ], settings, evidence, 'actor-remove')
    if not SCORER['gazebo_removal_accepted'](reply):
        raise RuntimeError('Gazebo did not accept actor removal. See actor-remove.log')
    if entity in models('actor-after'):
        raise RuntimeError('Actor remains in the Gazebo scene after removal')
    # Start a volatile Gazebo clock subscription after independent absence confirmation.
    reply = gz_command(
        ['topic', '-e', '-t', f'/world/{world}/clock', '-n', '1'],
        settings, evidence, 'actor-confirm-clock',
    )
    upper_bound = SCORER['gazebo_clock_stamp'](reply)
    if upper_bound <= lower_bound:
        raise RuntimeError('Gazebo confirmation clock did not advance past the request')
    trace.update({
        'actor_entity': entity, 'actor_partition': partition,
        'actor_removal_requested_s': lower_bound, 'actor_removal_confirmed_s': upper_bound,
    })


def hold_crossing(probe, dwell, trace, crosswalk_zone):
    uncertain = trace['case'] == 'uncertain'
    reason = 'fresh clearance' if uncertain else 'occupied'
    coverage = ZoneState.UNKNOWN if uncertain else ZoneState.OCCUPIED

    def current():
        zones = probe.occupancy
        crosswalk = next((z for z in zones.zones if z.zone_id == crosswalk_zone), None) \
            if zones is not None else None
        return (
            probe.held('yield_crosswalk', (reason,)) and crosswalk is not None
            and zones.meta.valid and crosswalk.occupancy == coverage
            and 0 <= probe.sim_time() - seconds(zones.header.stamp) <= probe.sensor_timeout
        )

    probe.await_condition(current, 55, f'Crossing hold with {reason}')
    trace['run_id'] = probe.mission.identity.run_id
    probe.wait_sim(dwell, 'Continuous crossing observation')
    if not current() or probe.mission.identity.run_id != trace['run_id']:
        raise RuntimeError('Crossing hold changed before the intervention')


def trial(probe, scenario, launch_log, destination, trace):
    probe.await_condition(lambda: probe.authority and probe.clock and probe.control.service_is_ready()
                          and probe.drive.server_is_ready(), 35, 'Practice controls and clock')
    probe.await_condition(lambda: probe.authority.ready, 45, 'Basic practice Ready')
    settings_path, = destination.glob('*/session.json')
    settings = json.loads(settings_path.read_text())
    if settings['task'] != 'basic_heat' or probe.authority.identity.session_id != settings['session_id']:
        raise RuntimeError('Observed graph does not match the Basic session')
    probe.standstill_speed = settings['limits']['standstill_speed_mps']
    probe.sensor_timeout = settings['limits']['sensor_timeout_s']
    dwell = settings['limits']['standstill_dwell_s']
    trace.update({'session_id': settings['session_id'], 'record': str(settings_path.parent)})
    arm = probe.apply('arm')
    if not arm.accepted:
        raise RuntimeError(f'Arm rejected: {arm.reason}')
    probe.await_condition(lambda: probe.authority.armed and probe.authority.identity.arm_id == arm.arm_id,
                          5, 'Armed Basic session')
    trace.update({
        'arm_id': arm.arm_id, 'start_count': 1, 'start_s': probe.sim_time(),
        'start_goal': {'session_id': settings['session_id'], 'arm_id': arm.arm_id, 'task': 'basic_heat'},
    })
    goal = probe.start(arm.arm_id)
    trace['accepted_start_count'] = int(goal.accepted)
    if not goal.accepted:
        raise RuntimeError('The Basic Start was rejected')
    trace['goal_id'] = bytes(goal.goal_id.uuid).hex()

    if scenario == 'withheld':
        probe.await_condition(lambda: probe.held('stop_intersection', ('right of way',)), 35,
                              'Withheld intersection standstill')
        trace['run_id'] = probe.mission.identity.run_id
        probe.wait_sim(dwell + 0.35, 'Withheld intersection observation')
        if not probe.held('stop_intersection', ('right of way',), trace['run_id']):
            raise RuntimeError('Withheld intersection did not sustain its hold')
        trace['operator_stop_requested_s'] = probe.sim_time()
        stop_from_other_client(probe)
    else:
        hold_crossing(probe, dwell + 0.10, trace,
                      settings['scene']['basic']['conflict_zones']['crosswalk'])
        if scenario == 'stale':
            perception = child_pid(launch_log, 'stopping_assessment')
            trace['perception_suspended_s'] = probe.sim_time()
            os.kill(perception, signal.SIGSTOP)
            try:
                probe.await_condition(lambda: probe.result and probe.result.outcome == 3, 8,
                                      'Terminal fault after required evidence expiry')
            finally:
                os.kill(perception, signal.SIGCONT)
                trace['perception_resumed_s'] = probe.sim_time()
            probe.await_condition(
                lambda: probe.occupancy and probe.occupancy.meta.valid
                and seconds(probe.occupancy.header.stamp) > trace['perception_resumed_s'],
                10, 'Reacquired original-stamped occupancy',
            )
            trace['observation_restored_s'] = seconds(probe.occupancy.header.stamp)
        else:
            confirm_removal(probe, settings, destination, trace)
            if scenario in ('prohibited', 'blocked'):
                reason = ('prohibits',) if scenario == 'prohibited' else ('observed-clear', 'occupied')
                probe.await_condition(
                    lambda: probe.held('wait_bypass', reason, trace['run_id']), 38, 'Bypass standstill',
                )
                probe.wait_sim(dwell + 0.35, 'Bypass hold observation')
                if not probe.held('wait_bypass', reason, trace['run_id']):
                    raise RuntimeError('Bypass did not sustain its attributed hold')
                trace['operator_stop_requested_s'] = probe.sim_time()
                stop_from_other_client(probe)

    expected = {'nominal': 1, 'uncertain': 1, 'withheld': 2, 'stale': 3, 'blocked': 2, 'prohibited': 2}[scenario]
    probe.await_condition(lambda: probe.result is not None, 100, 'One terminal Basic result')
    result = probe.result
    trace.update({'outcome': result.outcome, 'reason': result.reason,
                  'result_s': seconds(result.header.stamp), 'progress_m': result.progress_m})
    if (result.outcome != expected or result.identity.run_id != trace['run_id']
            or result.identity.session_id != settings['session_id'] or result.identity.arm_id != arm.arm_id):
        raise RuntimeError(f'Unexpected result: {result.outcome} {result.reason}')
    action_result = goal.get_result_async()
    probe.await_condition(action_result.done, 10, 'Basic action result')
    observed_action = action_result.result().result
    trace['action_outcome'] = observed_action.outcome
    if observed_action.outcome != expected or observed_action.run_id != result.identity.run_id:
        raise RuntimeError('Action outcome diverged from the recorded mission result')
    previous = len(probe.backend_speeds)
    probe.wait_sim(1.25, 'Post-result simulator observation')
    if (probe.authority.armed or probe.authority.permitted or not probe.motion.valid
            or abs(probe.motion.speed_mps) > probe.standstill_speed
            or len(probe.backend_speeds) == previous or any(probe.backend_speeds[previous:])):
        raise RuntimeError('The run did not sustain neutral measured standstill after the result')
    trace['observed_neutral_until_s'] = probe.sim_time()


def launch_arguments(parser, items):
    """The repeatable --launch-arg NAME=VALUE options as a dict; the last of a name wins."""
    result = {}
    for item in items:
        name, separator, value = item.partition('=')
        if not name or not separator:
            parser.error(f'--launch-arg expects NAME=VALUE, got {item!r}')
        result[name] = value
    return result


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('scenario', choices=CASES)
    parser.add_argument('evidence', type=Path, help='Parent of a fresh per-case evidence directory')
    parser.add_argument('--launch-arg', action='append', default=[], metavar='NAME=VALUE',
                        help='Extra practice.launch.py argument (repeatable), e.g. tracker=rpp')
    args = parser.parse_args()
    extra_launch_args = launch_arguments(parser, args.launch_arg)
    destination = args.evidence.resolve() / args.scenario
    destination.mkdir(parents=True, exist_ok=False)
    os.environ.setdefault('ROS_DOMAIN_ID', '78')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    launch_args = {
        'task': 'basic_heat', 'headless': 'true', 'crossing': 'occupied',
        'obstacle': 'in_path', 'basic_intersection_allowed': 'true',
        'basic_bypass_allowed': 'true', 'record_root': str(destination), **CASES[args.scenario],
    }
    launch_args.update(extra_launch_args)
    command = ['ros2', 'launch', 'uamc_bringup', 'practice.launch.py']
    command.extend(f'{name}:={value}' for name, value in launch_args.items())
    trace = {'case': args.scenario, 'launch': command, 'ros_domain_id': os.environ['ROS_DOMAIN_ID']}
    launch_log = destination / 'launch.log'
    rclpy.init()
    probe = BasicProbe()
    process = None
    try:
        with launch_log.open('w') as output:
            process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT,
                                       start_new_session=True)
            trial(probe, args.scenario, launch_log, destination, trace)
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
        (destination / 'check.json').write_text(json.dumps(trace, indent=2) + '\n')
    print(json.dumps(trace, indent=2))
    return int(not trace['probe_pass'])


if __name__ == '__main__':
    raise SystemExit(main())
