#!/usr/bin/env python3
"""Verify that practice bag playback reprocesses inputs in a read-only domain."""

from argparse import ArgumentParser
from contextlib import contextmanager
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from uamc_bringup.archive import decoded_fields, validate_topics
from uamc_interfaces.msg import (AuthorizedDrive, AuthorizedDriveV2, AuthorityStatusV2,
                                 LaneObservation, MissionStatus, MissionStatusV2)


@contextmanager
def launch(arguments, log):
    with log.open('w') as output:
        process = subprocess.Popen(['ros2', 'launch', 'uamc_bringup', *arguments],
                                   stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            yield process
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=25)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
                    raise RuntimeError(f'Launch did not stop. See {log}') from None


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('record', type=Path)
    parser.add_argument('evidence', type=Path)
    parser.add_argument('--expect', type=int, choices=[0, 1, 2, 3], default=1,
                        help='Expected recorded outcome. 0 means an interrupted run with no terminal result.')
    parser.add_argument('--live', action='store_true', help='Also observe a disarmed live Gazebo session')
    args = parser.parse_args()

    settings = json.loads((args.record / 'session.json').read_text())
    args.evidence.mkdir(parents=True, exist_ok=False)
    os.environ['ROS_DOMAIN_ID'] = '78'
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'

    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(args.record / 'bag')), ConverterOptions('', ''))
    recorded = validate_topics(reader.get_all_topics_and_types())
    command_type = {'uamc_interfaces/msg/AuthorizedDrive': AuthorizedDrive,
                    'uamc_interfaces/msg/AuthorizedDriveV2': AuthorizedDriveV2}[recorded['/drive/authorized']]
    result_type = {'uamc_interfaces/msg/MissionStatus': MissionStatus,
                   'uamc_interfaces/msg/MissionStatusV2': MissionStatusV2}[recorded['/mission/result']]
    historical_commands = []
    recomputed = []
    results = []
    durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    replay_context = rclpy.Context()
    replay_context.init(domain_id=97)
    replay = Node('practice_historical_probe', context=replay_context)
    replay_executor = SingleThreadedExecutor(context=replay_context)
    replay_executor.add_node(replay)
    replay.create_subscription(command_type, '/historical/drive/authorized',
                               historical_commands.append, 10)
    replay.create_subscription(LaneObservation, '/recomputed/perception/lane', recomputed.append, 10)
    replay.create_subscription(result_type, '/mission/result', results.append, durable)
    try:
        if args.live:
            with launch(['practice.launch.py', 'headless:=true',
                         f'record_root:={args.evidence / "live"}'], args.evidence / 'live.log'):
                live_context = rclpy.Context()
                live_context.init(domain_id=78)
                live = Node('practice_live_isolation_probe', context=live_context)
                live_executor = SingleThreadedExecutor(context=live_context)
                live_executor.add_node(live)
                status = []
                commands = []
                live.create_subscription(AuthorityStatusV2, '/authority/status', status.append, 5)
                live.create_subscription(AuthorizedDriveV2, '/drive/authorized', commands.append, 5)
                try:
                    end = time.monotonic() + 35
                    while time.monotonic() < end and not (status and status[-1].ready):
                        live_executor.spin_once(timeout_sec=0.15)
                    assert status and status[-1].ready, 'Live comparison graph did not become ready'
                    evidence = verify(args, settings, replay, replay_executor,
                                      historical_commands, recomputed, results, live_executor)
                    assert commands and all(cmd.command.drive.speed == 0 for cmd in commands)
                    assert all(status_item.identity.session_id != settings['session_id'] and not status_item.armed
                               for status_item in status)
                    assert all(cmd.identity.session_id != settings['session_id'] for cmd in commands)
                    evidence['disarmed_live_commands'] = len(commands)
                finally:
                    live_executor.shutdown()
                    live.destroy_node()
                    live_context.shutdown()
        else:
            evidence = verify(args, settings, replay, replay_executor,
                              historical_commands, recomputed, results)
    finally:
        replay_executor.shutdown()
        replay.destroy_node()
        replay_context.shutdown()

    if args.expect == 0:
        session_end = json.loads((args.record / 'session_end.json').read_text())
        capture_end = json.loads((args.record / 'capture_end.json').read_text())
        assert session_end.get('reason') and capture_end.get('state') == 'closed'
        evidence['session_end'] = session_end
        evidence['capture_end'] = capture_end
    (args.evidence / 'check.json').write_text(json.dumps(evidence, indent=2) + '\n')
    print(json.dumps(evidence))


def verify(args, settings, replay, executor, commands, recomputed, results, live=None):
    log = args.evidence / 'replay.log'
    with launch(['replay.launch.py', f'record:={args.record.resolve()}', 'headless:=true',
                 'recompute_lane:=true'], log) as process:
        end = time.monotonic() + 75
        while time.monotonic() < end and process.poll() is None:
            executor.spin_once(timeout_sec=0.05)
            if live:
                for _ in range(4):
                    live.spin_once(timeout_sec=0.0)
            topics = {name for name, _ in replay.get_topic_names_and_types()}
            assert topics.isdisjoint({'/sim/cmd_vel', '/drive/authorized', '/drive/request'})
            services = {name for name, _ in replay.get_service_names_and_types()}
            assert services.isdisjoint({'/authority/control', '/authority/arm', '/authority/reset',
                                        '/authority/stop', '/authority/register_run', '/authority/cancel_run',
                                        '/authority/complete_run', '/authority/fault_run'})
            if any(item.valid for item in recomputed) and commands and results and args.expect:
                break
            if args.expect == 0 and 'process has finished cleanly' in log.read_text():
                break
    assert commands and all(decoded_fields(item).session_id == settings['session_id'] for item in commands)
    assert any(item.command.drive.speed > 0 for item in commands), 'Replay did not carry a moving command'
    valid = [item for item in recomputed if item.valid]
    assert valid and all(item.path.header.frame_id == 'base_link' for item in valid)
    assert all(item.path.header.stamp.sec or item.path.header.stamp.nanosec for item in valid)
    assert {item.outcome for item in results} == ({args.expect} if args.expect else set())
    assert all(decoded_fields(item).session_id == settings['session_id'] for item in results)
    return {
        'recorded_session': settings['session_id'],
        'historical_commands': len(commands),
        'valid_recomputed_lanes': len(valid),
        'history': [{'run_id': decoded_fields(item).run_id, 'outcome': item.outcome, 'reason': item.reason}
                    for item in results],
    }


if __name__ == '__main__':
    main()
