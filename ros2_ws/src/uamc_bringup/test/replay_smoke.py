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

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosgraph_msgs.msg import Clock
from uamc_bringup.archive import decoded_fields, validate_topics
from uamc_bringup.observation_session import refuse_oracle_session
from uamc_interfaces.msg import (AuthorizedDrive, AuthorizedDriveV2, AuthorityStatusV2,
                                 BayObservation, DecisionRecord, LandmarkEvent, LaneObservation,
                                 MissionStatus, MissionStatusV2, ObjectObservation,
                                 ObservationMeta, RouteProgress, SignalObservation,
                                 SignObservation, ZoneObservation)
from uamc_sim.domain import REPLAY_DOMAIN, live_domain
from vision_msgs.msg import Detection2DArray


# A course session (sim only) records the lamp truth and the truth observer's observations.
COURSE_TOPIC_TYPES = {
    '/sim/signal_truth': SignalObservation, '/perception/signs': SignObservation,
    '/perception/signals': SignalObservation, '/perception/bays': BayObservation,
    '/perception/zones': ZoneObservation, '/perception/landmarks': LandmarkEvent,
    '/sim/route_truth': RouteProgress, '/localization/route_progress': RouteProgress,
    # The opt-in 2-D detector (T8a): only a session started with detector:=true records it.
    '/perception/detections': Detection2DArray,
    # The opt-in camera observation node (T8b, observation:=true) and, in a course session, the
    # truth observer's signs and signals moved aside while it publishes the real ones.
    '/perception/objects': ObjectObservation,
    '/sim/truth_signs': SignObservation, '/sim/truth_signals': SignalObservation,
    # Truth landmark events moved aside while the lane node publishes the camera's (T8f-a).
    '/sim/truth_landmarks': LandmarkEvent,
}


# The observation topics the truth observer or a camera node publishes; each message carries
# `meta.source`, and a message's source must be one a producer of its topic can state.
OBSERVATION_TOPICS = {'/sim/signal_truth', '/perception/signs', '/perception/signals',
                      '/perception/bays', '/perception/zones', '/perception/landmarks',
                      '/sim/truth_signs', '/sim/truth_signals', '/sim/truth_landmarks',
                      '/perception/objects'}


@contextmanager
def launch(arguments, log):
    with log.open('w') as output:
        process = subprocess.Popen(['ros2', 'launch', '--noninteractive', 'uamc_bringup', *arguments],
                                   stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            yield process
        finally:
            if process.poll() is None:
                # Let launch signal the children once, rather than interrupting them twice.
                process.send_signal(signal.SIGINT)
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
    parser.add_argument('--require-replayed', action='append', default=[], metavar='TOPIC',
                        help='Fail unless the recording carried TOPIC with messages and replay '
                             'delivered them (repeatable). Without it a topic with no messages is '
                             'simply not checked')
    parser.add_argument('--live', action='store_true', help='Also observe a disarmed live Gazebo session')
    parser.add_argument('--require-decision-records', action='store_true',
                        help='Fail if the recording lacks /mission/decision_record (for recordings '
                             'made by the current launch; older archives predate it)')
    args = parser.parse_args()

    settings = json.loads((args.record / 'session.json').read_text())
    refuse_oracle_session(settings)
    if args.live:
        os.environ['ROS_DOMAIN_ID'] = live_domain(os.environ, '78')
    args.evidence.mkdir(parents=True, exist_ok=False)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ.pop('ROS_STATIC_PEERS', None)

    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(args.record / 'bag')), ConverterOptions('', ''))
    recorded = validate_topics(reader.get_all_topics_and_types())
    service_events = {entry.topic_metadata.name: entry.message_count
                      for entry in reader.get_metadata().topics_with_message_count
                      if entry.topic_metadata.name.endswith('/_service_event')}
    decision_records_recorded = {entry.topic_metadata.name: entry.message_count
                                 for entry in reader.get_metadata().topics_with_message_count
                                 }.get('/mission/decision_record', 0)
    message_counts = {entry.topic_metadata.name: entry.message_count
                      for entry in reader.get_metadata().topics_with_message_count}
    course_recorded = {name: message_counts[name] for name in COURSE_TOPIC_TYPES if message_counts.get(name)}
    course_replayed = {name: [] for name in course_recorded}
    command_type = {'uamc_interfaces/msg/AuthorizedDrive': AuthorizedDrive,
                    'uamc_interfaces/msg/AuthorizedDriveV2': AuthorizedDriveV2}[recorded['/drive/authorized']]
    result_type = {'uamc_interfaces/msg/MissionStatus': MissionStatus,
                   'uamc_interfaces/msg/MissionStatusV2': MissionStatusV2}[recorded['/mission/result']]
    historical_commands = []
    recomputed = []
    results = []
    decision_records = []
    clocks = []
    durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    replay_context = rclpy.Context()
    replay_context.init(domain_id=int(REPLAY_DOMAIN))
    replay = Node('practice_historical_probe', context=replay_context)
    replay_executor = SingleThreadedExecutor(context=replay_context)
    replay_executor.add_node(replay)
    replay.create_subscription(command_type, '/historical/drive/authorized',
                               historical_commands.append, 10)
    replay.create_subscription(LaneObservation, '/recomputed/perception/lane', recomputed.append, 10)
    replay.create_subscription(result_type, '/mission/result', results.append, durable)
    replay.create_subscription(DecisionRecord, '/mission/decision_record', decision_records.append, 10)
    replay.create_subscription(Clock, '/clock', clocks.append, qos_profile_sensor_data)
    for name in course_recorded:
        replay.create_subscription(COURSE_TOPIC_TYPES[name], name, course_replayed[name].append, 200)
    try:
        if args.live:
            with launch(['practice.launch.py', 'headless:=true',
                         f'record_root:={args.evidence / "live"}'], args.evidence / 'live.log'):
                live_context = rclpy.Context()
                live_context.init(domain_id=int(os.environ['ROS_DOMAIN_ID']))
                live = Node('practice_live_isolation_probe', context=live_context)
                live_executor = SingleThreadedExecutor(context=live_context)
                live_executor.add_node(live)
                status = []
                commands = []
                velocity = []
                live.create_subscription(AuthorityStatusV2, '/authority/status', status.append, 5)
                live.create_subscription(AuthorizedDriveV2, '/drive/authorized', commands.append, 5)
                live.create_subscription(Twist, '/sim/cmd_vel', velocity.append, 5)
                try:
                    end = time.monotonic() + 35
                    while time.monotonic() < end and not (status and status[-1].ready):
                        live_executor.spin_once(timeout_sec=0.15)
                    assert status and status[-1].ready, 'Live comparison graph did not become ready'
                    status.clear()
                    commands.clear()
                    velocity.clear()
                    evidence = verify(args, settings, replay, replay_executor,
                                      historical_commands, recomputed, results, clocks, service_events,
                                      decision_records, decision_records_recorded,
                                      live, live_executor, course_recorded, course_replayed)
                    assert commands and all(cmd.command.drive.speed == 0 for cmd in commands)
                    assert status and all(status_item.identity.session_id != settings['session_id']
                                          and not status_item.armed for status_item in status)
                    assert all(cmd.identity.session_id != settings['session_id'] for cmd in commands)
                    assert velocity and all(command == Twist() for command in velocity)
                    evidence.update(live_domain=int(os.environ['ROS_DOMAIN_ID']),
                                    disarmed_live_commands=len(commands),
                                    disarmed_live_status_samples=len(status),
                                    neutral_sim_commands=len(velocity))
                finally:
                    live_executor.shutdown()
                    live.destroy_node()
                    live_context.shutdown()
        else:
            evidence = verify(args, settings, replay, replay_executor,
                              historical_commands, recomputed, results, clocks, service_events,
                              decision_records, decision_records_recorded,
                              course_recorded=course_recorded, course_replayed=course_replayed)
    finally:
        replay_executor.shutdown()
        replay.destroy_node()
        replay_context.shutdown()

    evidence['recorded_service_event_counts'] = service_events
    if args.expect == 0:
        session_end = json.loads((args.record / 'session_end.json').read_text())
        capture_end = json.loads((args.record / 'capture_end.json').read_text())
        assert session_end.get('reason') and capture_end.get('state') == 'closed'
        evidence['session_end'] = session_end
        evidence['capture_end'] = capture_end
    (args.evidence / 'check.json').write_text(json.dumps(evidence, indent=2) + '\n')
    print(json.dumps(evidence))


def verify(args, settings, replay, executor, commands, recomputed, results, clocks,
           service_events, decision_records, decision_records_recorded,
           live=None, live_executor=None, course_recorded=None, course_replayed=None):
    course_replayed = course_replayed or {}
    log = args.evidence / 'replay.log'
    replay_clock_gids = set()
    replay_event_gids = {name: set() for name in service_events}
    with launch(['replay.launch.py', f'record:={args.record.resolve()}', 'headless:=true',
                 'recompute_lane:=true'], log) as process:
        end = time.monotonic() + 75
        while time.monotonic() < end and process.poll() is None:
            executor.spin_once(timeout_sec=0.05)
            # Count unique publisher GIDs as well as concurrent endpoints: a
            # second clock must not silently take over from the first one.
            replay_clock_gids.update(tuple(info.endpoint_gid)
                                     for info in replay.get_publishers_info_by_topic('/clock'))
            assert len(replay_clock_gids) <= 1, 'Replay exposed more than one clock publisher'
            for name, gids in replay_event_gids.items():
                gids.update(tuple(info.endpoint_gid) for info in replay.get_publishers_info_by_topic(name))
            if live_executor:
                for _ in range(4):
                    live_executor.spin_once(timeout_sec=0.0)
                assert not any(name.startswith('/historical/') for name, _ in live.get_topic_names_and_types())
                assert replay_clock_gids.isdisjoint(
                    tuple(info.endpoint_gid) for info in live.get_publishers_info_by_topic('/clock'))
                # Jazzy publishes service-event observations by default. The live
                # graph may have its own publisher on the same service-event path.
                for name, gids in replay_event_gids.items():
                    live_gids = {tuple(info.endpoint_gid) for info in live.get_publishers_info_by_topic(name)}
                    assert gids.isdisjoint(live_gids), f'Replay service-event publisher visible live: {name}'
            topics = {name for name, _ in replay.get_topic_names_and_types()}
            assert topics.isdisjoint({'/sim/cmd_vel', '/drive/authorized', '/drive/request'})
            services = {name for name, _ in replay.get_service_names_and_types()}
            assert services.isdisjoint({'/authority/control', '/authority/arm', '/authority/reset',
                                        '/authority/stop', '/authority/register_run', '/authority/cancel_run',
                                        '/authority/complete_run', '/authority/fault_run'})
            # Done once everything the recording carries has been seen, not at the first sign of the
            # main topics: a course recording's topics and the decision records arrive later.
            if args.expect and clocks and any(item.valid for item in recomputed) and commands \
                    and results and (decision_records or not decision_records_recorded) \
                    and all(course_replayed[name] for name in course_replayed):
                break
            if args.expect == 0 and '[replay_player-1]: process has finished cleanly' in log.read_text():
                break
        assert process.poll() in (None, 0), f'Replay exited with {process.returncode}. See {log}'
    assert clocks and len(replay_clock_gids) == 1
    assert commands and all(decoded_fields(item).session_id == settings['session_id'] for item in commands)
    assert any(item.command.drive.speed > 0 for item in commands), 'Replay did not carry a moving command'
    valid = [item for item in recomputed if item.valid]
    assert valid and all(item.path.header.frame_id == 'base_link' for item in valid)
    assert all(item.path.header.stamp.sec or item.path.header.stamp.nanosec for item in valid)
    assert {item.outcome for item in results} == ({args.expect} if args.expect else set())
    assert all(decoded_fields(item).session_id == settings['session_id'] for item in results)
    assert decision_records_recorded or not args.require_decision_records, (
        'The recording carries no /mission/decision_record')
    if decision_records_recorded:
        # A recording that carries the behaviour layer's decision record replays it unchanged:
        # one per tick, each naming at least the live handler and a path owner.
        assert decision_records, 'Replay did not carry the recorded decision records'
        assert all(item.identity.session_id == settings['session_id'] for item in decision_records)
        assert all(item.proposals and item.path_owner for item in decision_records)
    for name in args.require_replayed:
        assert name in (course_recorded or {}), f'Required topic {name} has no messages in the recording'
        assert course_replayed.get(name), f'Replay did not carry the required topic {name}'
        if name == '/perception/landmarks':
            assert any(item.meta.source == ObservationMeta.SOURCE_CAMERA for item in course_replayed[name]), (
                'No camera landmark event was replayed')
    # A course recording replays the truth observer's observations, all still marked truth.
    for name, count in (course_recorded or {}).items():
        assert course_replayed[name], f'Replay did not carry the recorded {name} ({count} messages)'
    # Who produced each replayed observation, still as recorded. The truth observer is the only
    # producer of its topics, with two exceptions: /perception/landmarks may also carry the lane
    # node's camera events (T7, a white-marked Basic session), and in a Basic session
    # /perception/zones is the LiDAR conflict-area check's (T8f-c). So each message's source must be
    # one a producer of that topic can state, agree with its source id, and truth needs a session
    # that records a truth observer.
    truth_session = 'truth_observer' in settings
    camera_session = 'observation' in settings  # the camera observation node ran (T8b)
    for name in OBSERVATION_TOPICS & set(course_replayed):
        producers = {ObservationMeta.SOURCE_TRUTH: 'truth_observer'}
        if name == '/perception/landmarks':
            producers[ObservationMeta.SOURCE_CAMERA] = 'lane_perception'
        if name in ('/perception/signs', '/perception/signals') and camera_session:
            # The camera observation node publishes these, the truth observer's copies moved to
            # /sim/truth_signs and /sim/truth_signals: one source per topic.
            producers = {ObservationMeta.SOURCE_CAMERA: 'observation_node'}
        if name == '/perception/objects':
            assert camera_session, '/perception/objects in a session that records no observation node'
            producers = {ObservationMeta.SOURCE_CAMERA: 'observation_node'}
        if name == '/perception/zones' and 'basic' in settings['scene']:
            # A Basic session's conflict-area check (T8f-c): the LiDAR region check, never truth.
            producers = {ObservationMeta.SOURCE_LIDAR: 'stopping_assessment'}
        for item in course_replayed[name]:
            assert item.meta.source in producers, (name, item.meta.source)
            if name != '/sim/signal_truth':  # the light scheduler's own source id
                assert item.meta.source_id == producers[item.meta.source], (name, item.meta.source_id)
            assert truth_session or item.meta.source != ObservationMeta.SOURCE_TRUTH, (
                f'{name}: truth observations in a session that records no truth observer')
            if item.meta.source == ObservationMeta.SOURCE_LIDAR:
                # One camera image then one scan; only the scene's two conflict areas.
                assert item.header.frame_id == 'base_link' and len(item.meta.inputs) == 2, name
                ids = set(settings['scene']['basic']['conflict_zones'].values())
                assert {zone.zone_id for zone in item.zones} <= ids, name
            if item.meta.source == ObservationMeta.SOURCE_CAMERA and name == '/perception/landmarks':
                assert item.kind != item.KIND_UNKNOWN and item.ahead_valid, name
            if item.meta.source == ObservationMeta.SOURCE_CAMERA and name != '/perception/landmarks':
                # The observation node: the image's own stamp, geometry in base_link, the image it
                # used named, and votes that really are n of the voting window.
                assert item.header.frame_id == 'base_link', (name, item.header.frame_id)
                assert item.header.stamp.sec or item.header.stamp.nanosec, name
                assert item.meta.valid and item.meta.inputs, name
                for sign in getattr(item, 'signs', []):
                    assert sign.sign_class and 1 <= sign.votes <= sign.vote_window, name
                    assert not sign.range_valid or sign.range_m > 0.0, name
                for state in getattr(item, 'signals', []):
                    assert state.state in (state.UNKNOWN, state.RED, state.YELLOW, state.GREEN), name
                for obj in getattr(item, 'objects', []):
                    assert obj.object_class != 0 and obj.pose.covariance[0] > 0.0, name
    # The detector's output, when the session ran it, replays well formed: the source image's own
    # stamp and frame, one named and scored box per detection (T8a).
    for item in course_replayed.get('/perception/detections', []):
        assert 'detector' in settings, '/perception/detections in a session that records no detector'
        assert item.header.stamp.sec or item.header.stamp.nanosec, 'detections without the image stamp'
        assert item.header.frame_id, 'detections without the image frame'
        for detection in item.detections:
            assert detection.header.stamp == item.header.stamp and detection.header.frame_id == item.header.frame_id
            assert len(detection.results) == 1 and detection.results[0].hypothesis.class_id
            assert 0.0 <= detection.results[0].hypothesis.score <= 1.0
            assert detection.bbox.size_x > 0 and detection.bbox.size_y > 0
    return {
        'recorded_course_topics': course_recorded or {},
        'replayed_course_topics': {name: len(items) for name, items in (course_replayed or {}).items()},
        'recorded_decision_records': decision_records_recorded,
        'replayed_decision_records': len(decision_records),
        'recorded_session': settings['session_id'],
        'replay_domain': int(REPLAY_DOMAIN),
        'replay_clock_publishers': len(replay_clock_gids),
        'replay_clock_samples': len(clocks),
        'replay_service_event_publishers': {name: len(gids) for name, gids in replay_event_gids.items()},
        'historical_commands': len(commands),
        'valid_recomputed_lanes': len(valid),
        'history': [{'run_id': decoded_fields(item).run_id, 'outcome': item.outcome, 'reason': item.reason}
                    for item in results],
    }


if __name__ == '__main__':
    main()
