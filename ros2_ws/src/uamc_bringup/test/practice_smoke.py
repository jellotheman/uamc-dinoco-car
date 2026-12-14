#!/usr/bin/env python3
"""Automated smoke runs through the public launch, service and action."""

from argparse import ArgumentParser
from copy import deepcopy
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from uamc_interfaces.action import DrivePractice
from uamc_interfaces.msg import (
    AuthorityStatusV2 as AuthorityStatus, AuthorizedDriveV2 as AuthorizedDrive, LaneObservation,
    MissionStatusV2 as MissionStatus, MotionFeedback, StoppingAssessmentV2 as StoppingAssessment,
)
from uamc_interfaces.srv import ArmAuthority, ResetAuthority, StopAuthority


class PracticeProbe(Node):
    def __init__(self):
        super().__init__('practice_smoke')
        self.authority = None
        self.command = None
        self.motion = None
        self.mission = None
        self.result = None
        self.measured_max = 0.0
        self.backend_speeds = []
        self.assessment = None
        self.lane = None
        self.costmaps = 0
        self.costmap_frame = None
        self.costmap_lethal = 0
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for message, topic, attr, qos in [
            (AuthorityStatus, '/authority/status', 'authority', 10),
            (AuthorizedDrive, '/drive/authorized', 'command', 10),
            (MotionFeedback, '/feedback/motion', 'motion', 10),
            (MissionStatus, '/mission/status', 'mission', 10),
            (MissionStatus, '/mission/result', 'result', durable),
            (StoppingAssessment, '/perception/stopping', 'assessment', 10),
            (LaneObservation, '/perception/lane', 'lane', 10),
        ]:
            self.create_subscription(message, topic, lambda item, key=attr: self.observe(key, item), qos)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap', self.observe_costmap,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                            reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(Twist, '/sim/cmd_vel',
                                 lambda item: self.backend_speeds.append(item.linear.x), 10)
        self.delayed_command = self.create_publisher(AuthorizedDrive, '/drive/authorized', 1)
        self.control = self.create_client(ArmAuthority, '/authority/arm')
        self.reset = self.create_client(ResetAuthority, '/authority/reset')
        self.stop = self.create_client(StopAuthority, '/authority/stop')
        self.drive = ActionClient(self, DrivePractice, '/mission/drive_practice')

    def observe(self, attribute, value):
        setattr(self, attribute, value)
        if attribute == 'motion' and value.valid:
            self.measured_max = max(self.measured_max, abs(value.speed_mps))

    def observe_costmap(self, grid):
        # Advisory A5 costmap: 100 is a lethal cell, which only a scan return can have marked.
        self.costmaps += 1
        self.costmap_frame = grid.header.frame_id
        self.costmap_lethal = max(self.costmap_lethal, sum(1 for cell in grid.data if cell == 100))

    def await_condition(self, predicate, seconds, description, stall_s=None):
        # stall_s: give up early once the car has stood still with the same mission reason for
        # that long, so a run stuck in a hold reports in seconds rather than at the full timeout.
        end = time.monotonic() + seconds
        still_since, still_reason = None, None
        while time.monotonic() < end:
            if predicate():
                return
            rclpy.spin_once(self, timeout_sec=0.05)
            if stall_s is None:
                continue
            moving = self.motion is not None and abs(self.motion.speed_mps) > 0.01
            reason = self.mission.reason if self.mission is not None else None
            if moving or reason != still_reason:
                still_since, still_reason = time.monotonic(), reason
            elif time.monotonic() - still_since > stall_s:
                authority = self.authority.reason if self.authority is not None else 'no status'
                raise RuntimeError(f'{description} stalled: standing still for {stall_s:.0f} s. '
                                   f'Authority {authority}. Mission {reason}.')
        reason = self.authority.reason if self.authority is not None else 'no status'
        mission = self.mission.reason if self.mission is not None else 'no status'
        raise RuntimeError(f'{description} timed out. Authority {reason}. Mission {mission}.')

    def apply(self, operation, revision=None, session_id=None):
        session = session_id or self.authority.identity.session_id
        if operation == 'stop':
            client, message = self.stop, StopAuthority.Request(session_id=session)
        else:
            client = self.control if operation == 'arm' else self.reset
            service = ArmAuthority if operation == 'arm' else ResetAuthority
            message = service.Request(session_id=session, expected_revision=(
                self.authority.revision if revision is None else revision))
        future = client.call_async(message)
        self.await_condition(future.done, 6, 'Control reply')
        return future.result().reply

    def start_async(self, arm_id, session_id=None):
        return self.drive.send_goal_async(DrivePractice.Goal(
            session_id=session_id or self.authority.identity.session_id, arm_id=arm_id, task='obstacle_stop'
        ))

    def start(self, arm_id):
        future = self.start_async(arm_id)
        self.await_condition(future.done, 6, 'Start reply')
        return future.result()


def child_pid(log, executable):
    entries = re.findall(r'\[' + re.escape(executable) + r'-\d+\]: process started with pid \[(\d+)\]', log.read_text())
    if len(entries) != 1:
        raise RuntimeError(f'Expected one {executable} process in launch log')
    return int(entries[0])


def stop_from_other_client(probe):
    node = Node('practice_reconnected_operator')
    try:
        control = node.create_client(StopAuthority, '/authority/stop')
        assert control.wait_for_service(timeout_sec=4), 'Direct Stop service not discovered'
        request = StopAuthority.Request(session_id=probe.authority.identity.session_id)
        sent = time.monotonic()
        reply = control.call_async(request)
        rclpy.spin_until_future_complete(node, reply, timeout_sec=5)
        assert reply.done() and reply.result().reply.accepted, 'Direct Stop was not accepted'
        return sent
    finally:
        node.destroy_node()


def assert_neutral_samples(probe, seconds, require_motion=True):
    previous = len(probe.backend_speeds)
    until = time.monotonic() + seconds
    while time.monotonic() < until:
        rclpy.spin_once(probe, timeout_sec=0.025)
    assert len(probe.backend_speeds) > previous
    assert all(speed == 0.0 for speed in probe.backend_speeds[previous:])
    if require_motion:
        assert probe.motion.valid and probe.motion.speed_mps < 0.015


def call_world(log, service, request_type, request):
    settings_path, = log.parent.glob('*/session.json')
    settings = json.loads(settings_path.read_text())
    reply = subprocess.run(
        ['gz', 'service', '-s', f'/world/practice/{service}', '--reqtype', request_type,
         '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', request],
        env={**os.environ, 'GZ_PARTITION': settings['gz_partition']},
        capture_output=True, text=True, timeout=6, check=True,
    )
    assert 'true' in reply.stdout, reply.stdout + reply.stderr


def remove_after_completion(probe, log):
    previous = probe.assessment.header.stamp
    call_world(log, 'remove', 'gz.msgs.Entity', 'name: "practice_obstacle" type: MODEL')
    probe.await_condition(lambda: probe.assessment and probe.assessment.header.stamp != previous
                          and probe.assessment.coverage == StoppingAssessment.CLEAR,
                          6, 'Fresh scan clear after removal')
    assert not probe.authority.armed and not probe.authority.permitted
    assert_neutral_samples(probe, 0.4)


def reject_previous_session(probe, previous):
    old_session = previous['session_id']
    old_backend = previous['backend_session_id']
    assert old_session != probe.authority.identity.session_id
    assert old_backend != probe.authority.backend_session_id
    assert not probe.apply('arm', session_id=old_session).accepted
    pending = probe.start_async('previous-arm', session_id=old_session)
    probe.await_condition(pending.done, 6, 'Obsolete session Start reply')
    assert not pending.result().accepted
    probe.await_condition(lambda: probe.command and probe.delayed_command.get_subscription_count() > 0,
                          5, 'Current session and injected command receiver')
    delayed = deepcopy(probe.command)
    delayed.backend_session_id = old_backend
    delayed.identity.session_id = old_session
    delayed.identity.arm_id = 'previous-arm'
    delayed.identity.run_id = 'previous-run'
    delayed.command.drive.speed = 0.16
    delayed.sequence += 100
    probe.delayed_command.publish(delayed)
    assert_neutral_samples(probe, 0.5)
    assert not probe.authority.armed and not probe.authority.permitted
    return {'previous_session': old_session, 'current_session': probe.authority.identity.session_id,
            'old_arm_start_and_backend_rejected': True}


def run_trial(probe, scenario, process, log, previous_session):
    probe.await_condition(lambda: probe.authority and probe.control.service_is_ready()
                          and probe.drive.server_is_ready(), 35, 'Authority, controls and Start discovery')
    if scenario in ('missing_camera', 'missing_lidar', 'missing_recording'):
        expected = {'missing_camera': 'lane', 'missing_lidar': 'scan', 'missing_recording': 'recorder'}[scenario]
        probe.await_condition(lambda: not probe.authority.ready
                              and expected in probe.authority.reason.lower(),
                              30, 'Named blocked-start reason')
        assert not probe.apply('arm').accepted
        assert not probe.start('').accepted
        assert not probe.authority.permitted and probe.measured_max < 0.015
        return {'blocker': probe.authority.reason}

    probe.await_condition(lambda: probe.authority.ready, 45, 'Ready')
    if scenario == 'old_session':
        return reject_previous_session(probe, previous_session)
    assert not probe.start('').accepted, 'Start accepted while disarmed'
    stale_revision = probe.authority.revision
    first_arm = probe.apply('arm')
    assert first_arm.accepted, first_arm.reason
    probe.await_condition(lambda: probe.authority.armed, 5, 'Armed')
    assert not probe.authority.permitted and probe.measured_max < 0.015
    if scenario == 'pending_start':
        mission_pid = child_pid(log, 'practice_mission')
        os.kill(mission_pid, signal.SIGSTOP)
        try:
            pending = probe.start_async(first_arm.arm_id)
            assert not pending.done()
            assert probe.apply('stop').accepted
        finally:
            os.kill(mission_pid, signal.SIGCONT)
        probe.await_condition(pending.done, 6, 'Delayed Start reply')
        assert not pending.result().accepted, 'Delayed Start was accepted after Stop'
    else:
        assert probe.apply('stop').accepted
    probe.await_condition(lambda: not probe.authority.armed, 5, 'Stop before Start')
    assert probe.result is None
    assert not probe.apply('arm', revision=stale_revision).accepted
    assert not probe.start(first_arm.arm_id).accepted, 'Obsolete Start accepted'

    if scenario == 'pending_start':
        assert_neutral_samples(probe, 0.5)
        return {'delayed_start_rejected': True, 'terminal_result_present': False}
    arm = probe.apply('arm')
    assert arm.accepted, arm.reason
    goal = probe.start(arm.arm_id)
    assert goal.accepted, 'Ready, armed Start rejected'
    probe.await_condition(lambda: probe.authority.permitted and probe.measured_max > 0.05, 20, 'Measured movement')

    probe.await_condition(lambda: probe.command and probe.command.command.drive.speed > 0,
                          4, 'Nonzero authorized drive')
    moving = deepcopy(probe.command)
    trigger = time.monotonic()
    lane_refresh = None
    if scenario in ('bridge_exit', 'adapter_exit', 'input_loss', 'assessment_loss',
                    'frozen_lane', 'mission_loss', 'authority_expiry'):
        name, event = {
            'bridge_exit': ('parameter_bridge', signal.SIGKILL),
            'adapter_exit': ('sim_adapter', signal.SIGKILL),
            'input_loss': ('lane_perception', signal.SIGSTOP),
            'assessment_loss': ('stopping_assessment', signal.SIGSTOP),
            'frozen_lane': ('lane_perception', signal.SIGSTOP),
            'mission_loss': ('practice_mission', signal.SIGSTOP),
            'authority_expiry': ('motion_authority', signal.SIGSTOP),
        }[scenario]
        if scenario == 'bridge_exit':
            command = subprocess.check_output(['ps', '-o', 'pid=,args=', '--ppid', str(process.pid)], text=True)
            found = [line.split()[0] for line in command.splitlines()
                     if 'parameter_bridge' in line and '__node:=practice_command_bridge' in line]
            if len(found) != 1:
                raise RuntimeError(f'Could not identify command bridge child: {found}')
            pid = int(found[0])
        else:
            pid = child_pid(log, name)
        if scenario == 'frozen_lane':
            probe.await_condition(lambda: probe.lane and probe.lane.valid, 5, 'Fresh lane fixture input')
            lane = deepcopy(probe.lane)
            lane_publisher = probe.create_publisher(LaneObservation, '/perception/lane', 10)
            probe.await_condition(lambda: lane_publisher.get_subscription_count() > 1, 5,
                                  'Lane fixture reception endpoints')
        trigger = time.monotonic()
        os.kill(pid, event)
        if scenario == 'frozen_lane':
            lane_refresh = probe.create_timer(0.025, lambda: lane_publisher.publish(lane))
        if event == signal.SIGKILL:
            probe.await_condition(lambda: process.poll() is not None, 25, 'Simulation teardown')
            return {'interruption': scenario, 'measured_movement': probe.measured_max}
        if scenario == 'authority_expiry':
            try:
                probe.await_condition(lambda: probe.motion and probe.motion.valid and probe.motion.speed_mps < 0.015,
                                      6, 'Local adapter expiry and measured standstill')
            finally:
                os.kill(pid, signal.SIGCONT)
            elapsed = time.monotonic() - trigger
            probe.await_condition(lambda: probe.result and probe.result.outcome == 3,
                                  6, 'Authority recovered its fault reason')
            assert not probe.authority.armed and not probe.authority.permitted
            assert_neutral_samples(probe, 0.4)
            return {'outcome': probe.result.outcome, 'run_id': probe.result.identity.run_id,
                    'reason': probe.result.reason, 'measured_peak_speed_mps': probe.measured_max,
                    'observed_standstill_s': elapsed}
        if scenario == 'mission_loss':
            try:
                probe.await_condition(lambda: probe.authority.faulted and not probe.authority.permitted,
                                      6, 'Stale mission withdraws permission')
            finally:
                os.kill(pid, signal.SIGCONT)
    elif scenario in ('clock_pause', 'clock_reset'):
        if scenario == 'clock_pause':
            call_world(log, 'control', 'gz.msgs.WorldControl', 'pause: true')
            try:
                probe.await_condition(lambda: probe.authority.faulted and not probe.authority.permitted,
                                      5, 'Paused clock expires authority')
                assert_neutral_samples(probe, 0.3, require_motion=False)
            finally:
                call_world(log, 'control', 'gz.msgs.WorldControl', 'pause: false')
        else:
            call_world(log, 'control', 'gz.msgs.WorldControl', 'reset: { time_only: true }')
    elif scenario == 'launch_exit':
        probe.await_condition(lambda: probe.mission and probe.mission.progress_m > 0.18,
                              8, 'Stable moving record before interruption')
        os.killpg(process.pid, signal.SIGINT)
        probe.await_condition(lambda: process.poll() is not None, 25, 'Owner shutdown')
        return {'interruption': scenario, 'measured_movement': probe.measured_max}
    elif scenario == 'operator_stop':
        trigger = stop_from_other_client(probe)
    elif scenario == 'stop_approach':
        probe.await_condition(lambda: probe.mission and 'stopp' in probe.mission.phase.lower(),
                              50, 'Obstacle stopping phase')
        trigger = time.monotonic()
        assert probe.apply('stop').accepted
    elif scenario == 'adjacent':
        probe.await_condition(lambda: probe.mission and probe.mission.progress_m >= 3.9,
                              70, 'Progress beyond adjacent obstacle')
        assert probe.result is None, 'Adjacent obstacle produced a terminal result'
        assert probe.apply('stop').accepted

    expected = {'operator_stop': 2, 'stop_approach': 2, 'adjacent': 2,
                'input_loss': 3, 'assessment_loss': 3, 'mission_loss': 3, 'frozen_lane': 3,
                'clock_pause': 3, 'clock_reset': 3, 'nominal': 1, 'remove_obstacle': 1}[scenario]
    try:
        probe.await_condition(lambda: probe.result is not None, 65, 'Authoritative terminal result')
        assert probe.result.outcome == expected, (probe.result.outcome, probe.result.reason)
        if scenario == 'clock_reset':
            probe.await_condition(lambda: probe.authority.faulted and not probe.authority.armed
                                  and probe.command and probe.command.command.drive.speed == 0.0,
                                  5, 'Disarmed and neutral after clock rollback')
            assert 'clock rolled back' in probe.result.reason.lower(), probe.result.reason
            assert not probe.apply('reset').accepted
            assert_neutral_samples(probe, 0.4, require_motion=False)
            return {'outcome': probe.result.outcome, 'run_id': probe.result.identity.run_id,
                    'reason': probe.result.reason, 'standstill_verified': False,
                    'neutral_output_after_reset': True}
        probe.await_condition(lambda: probe.motion and probe.motion.valid
                              and probe.motion.speed_mps < 0.015 and not probe.authority.armed
                              and probe.command is not None and probe.command.command.drive.speed == 0.0,
                              10, 'Disarmed, neutral and measured standstill')
        observation = {'outcome': probe.result.outcome, 'run_id': probe.result.identity.run_id,
                       'reason': probe.result.reason, 'progress_m': probe.result.progress_m,
                       'measured_peak_speed_mps': probe.measured_max}
        if scenario in ('operator_stop', 'stop_approach', 'input_loss', 'assessment_loss',
                        'frozen_lane', 'mission_loss', 'clock_pause'):
            observation['observed_standstill_s'] = time.monotonic() - trigger
        if scenario == 'operator_stop':
            terminal = deepcopy(probe.result)
            assert probe.command.sequence > moving.sequence
            probe.await_condition(lambda: probe.delayed_command.get_subscription_count() > 0, 4,
                                  'Delayed command fixture discovery')
            moving.command.header.stamp = probe.command.command.header.stamp
            probe.delayed_command.publish(moving)
            assert_neutral_samples(probe, 0.4)
            assert probe.apply('stop').accepted
            assert probe.result == terminal
            observation['old_backend_sequence_inhibited'] = True
        if scenario == 'nominal':
            # The advisory costmap is up in odom and marked the in-path obstacle from the scans.
            probe.await_condition(lambda: probe.costmap_lethal > 0, 5, 'Lethal local costmap cell')
            assert probe.costmap_frame == 'odom', probe.costmap_frame
            observation['local_costmap_lethal_cells'] = probe.costmap_lethal
        if scenario == 'remove_obstacle':
            remove_after_completion(probe, log)
            observation['obstacle_removed_without_motion'] = True
        if scenario in ('input_loss', 'assessment_loss', 'frozen_lane', 'mission_loss', 'clock_pause'):
            assert not probe.apply('arm').accepted
            if scenario in ('input_loss', 'assessment_loss', 'frozen_lane'):
                assert not probe.apply('reset').accepted
                if lane_refresh:
                    lane_refresh.cancel()
                os.kill(pid, signal.SIGCONT)
            probe.await_condition(lambda: probe.authority.ready, 8, 'Ready after input recovery')
            assert not probe.authority.armed
            reset = probe.apply('reset')
            assert reset.accepted, reset.reason
        return observation
    finally:
        if lane_refresh:
            lane_refresh.cancel()
        if scenario in ('input_loss', 'assessment_loss', 'frozen_lane'):
            os.kill(pid, signal.SIGCONT)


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
    parser.add_argument('scenario', choices=[
        'nominal', 'operator_stop', 'stop_approach', 'adjacent', 'missing_camera', 'missing_lidar',
        'missing_recording', 'input_loss', 'assessment_loss', 'mission_loss',
        'pending_start', 'remove_obstacle', 'old_session', 'frozen_lane', 'clock_pause', 'clock_reset',
        'launch_exit', 'bridge_exit', 'adapter_exit', 'authority_expiry',
    ])
    parser.add_argument('evidence', type=Path)
    parser.add_argument('--visual', action='store_true')
    parser.add_argument('--previous-session', type=Path, help='Earlier session.json for old_session')
    parser.add_argument('--launch-arg', action='append', default=[], metavar='NAME=VALUE',
                        help='Extra practice.launch.py argument (repeatable), e.g. tracker=rpp')
    arguments = parser.parse_args()
    extra_launch_args = launch_arguments(parser, arguments.launch_arg)
    if arguments.scenario == 'old_session' and arguments.previous_session is None:
        parser.error('old_session requires --previous-session')
    previous_session = (
        json.loads(arguments.previous_session.read_text()) if arguments.previous_session else None
    )
    destination = arguments.evidence.resolve() / arguments.scenario
    destination.mkdir(parents=True, exist_ok=False)
    os.environ.setdefault('ROS_DOMAIN_ID', '78')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    launch_args = {
        'headless': 'false' if arguments.visual else 'true', 'record_root': str(destination),
        **{
            'adjacent': {'obstacle': 'adjacent'}, 'missing_camera': {'camera': 'false'},
            'missing_lidar': {'lidar': 'false'}, 'missing_recording': {'omit_record_topic': '/drive/request'},
        }.get(arguments.scenario, {}),
    }
    launch_args.update(extra_launch_args)

    rclpy.init()
    probe = PracticeProbe()
    log = destination / 'launch.log'
    with log.open('w') as output:
        process = subprocess.Popen(
            ['ros2', 'launch', 'uamc_bringup', 'practice.launch.py']
            + [f'{name}:={value}' for name, value in launch_args.items()],
            stdout=output, stderr=subprocess.STDOUT, start_new_session=True,
        )
        try:
            details = run_trial(probe, arguments.scenario, process, log, previous_session)
            (destination / 'check.json').write_text(json.dumps(details, indent=2) + '\n')
            print(json.dumps(details))
            time.sleep(0.55)
        finally:
            probe.destroy_node()
            rclpy.shutdown()
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(25)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
                    raise RuntimeError('Owning launch did not shut down after SIGINT')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
