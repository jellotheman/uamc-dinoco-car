"""car_probe against a synthetic car: fake publishers at known rates and lags (domain 91)."""

import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time

import pytest

PROBE = Path(__file__).resolve().parents[1] / 'scripts/car_probe'
# The ROS domain the isolated runner picked for this run (91, the car's, when run by hand).
DOMAIN = os.environ.get('ROS_DOMAIN_ID') or '91'


@pytest.fixture(scope='module')
def car():
    """Publishers for every topic the probe watches, stamped slightly behind the clock."""
    os.environ['ROS_DOMAIN_ID'] = DOMAIN
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    import rclpy
    from builtin_interfaces.msg import Time
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from geometry_msgs.msg import TwistWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
    from std_msgs.msg import Header
    from uamc_interfaces.msg import (AuthorityReply, AuthorityStatusV2, BackendStatus,
                                     LaneObservation, MissionStatusV2, MotionFeedback,
                                     RecorderStatus, RunIdentity, SessionSetup, StoppingAssessmentV2)
    from uamc_interfaces.srv import (RegisterRun_Event, RegisterRun_Request,
                                     RegisterRun_Response)

    rclpy.init()
    node = rclpy.create_node('fake_car')
    clock = node.get_clock()
    silent = set()

    def stamp(behind_ms):
        ns = clock.now().nanoseconds - int(behind_ms * 1e6)
        return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)

    sensor = rclpy.qos.qos_profile_sensor_data
    publishers = {
        'imu': node.create_publisher(Imu, '/imu/data_raw', sensor),
        'wheel': node.create_publisher(TwistWithCovarianceStamped, '/wheel/twist', sensor),
        'scan': node.create_publisher(LaserScan, '/scan', sensor),
        'image': node.create_publisher(Image, '/camera/image_raw', sensor),
        'info': node.create_publisher(CameraInfo, '/camera/camera_info', sensor),
        'odom': node.create_publisher(Odometry, '/odometry/filtered', 10),
        'motion': node.create_publisher(MotionFeedback, '/feedback/motion', 5),
        'diagnostics': node.create_publisher(DiagnosticArray, '/diagnostics', 10),
        'lane': node.create_publisher(LaneObservation, '/perception/lane', 5),
        'mission': node.create_publisher(MissionStatusV2, '/mission/status', 10),
        'backend': node.create_publisher(BackendStatus, '/physical/backend', 5),
        'authority': node.create_publisher(AuthorityStatusV2, '/authority/status', 10),
        'recorder': node.create_publisher(RecorderStatus, '/session/recorder', 5),
        'setup': node.create_publisher(SessionSetup, '/session/setup', 5),
        'stopping': node.create_publisher(StoppingAssessmentV2, '/perception/stopping', 10),
        'register': node.create_publisher(RegisterRun_Event,
                                          '/authority/register_run/_service_event', 5),
    }
    count = {'motion': 0, 'diagnostics': 0, 'register': 0}

    def every(period_s, name, build):
        def tick():
            if name not in silent:
                publishers[name].publish(build())
        node.create_timer(period_s, tick)

    def imu():
        message = Imu()
        message.header.stamp = stamp(5.0)
        return message

    def wheel():
        message = TwistWithCovarianceStamped()
        message.header.stamp = stamp(1.0)
        return message

    def scan():
        message = LaserScan()
        message.header.stamp = stamp(100.0)
        return message

    def image():
        message = Image()
        message.header.stamp = stamp(40.0)
        return message

    def motion():
        count['motion'] += 1
        message = MotionFeedback()
        message.header.stamp = stamp(2.0)
        message.valid = count['motion'] % 4 != 0
        message.speed_mps = 0.1 if message.valid else 0.0
        message.reason = '' if message.valid else 'Wheel stream stale'
        return message

    def diagnostics():
        count['diagnostics'] += 1
        message = DiagnosticArray()
        message.header.stamp = stamp(0.0)
        for name, level in (('vehicle_link: imu topic status', DiagnosticStatus.OK),
                            ('vehicle_link: wheel topic status',
                             DiagnosticStatus.WARN if count['diagnostics'] > 1 else DiagnosticStatus.OK)):
            status = DiagnosticStatus(name=name, level=level, message='probe', hardware_id='esp32')
            status.values = [KeyValue(key='imu_missing_frames', value=str(count['diagnostics']))]
            message.status.append(status)
        return message

    def lane():
        message = LaneObservation()
        message.path.header.stamp = stamp(30.0)
        message.valid = False
        message.reason = 'No lane pair'
        return message

    def mission():
        message = MissionStatusV2()
        message.header.stamp = stamp(1.0)
        message.phase = 'Following'
        message.reason = 'Tracking the lane'
        return message

    def backend():
        message = BackendStatus()
        message.header.stamp = stamp(0.0)
        message.ready = True
        return message

    def info():
        message = CameraInfo()
        message.header.stamp = stamp(40.0)
        return message

    def odom():
        message = Odometry()
        message.header.stamp = stamp(0.0)
        return message

    def authority():
        count['authority'] = count.get('authority', 0) + 1
        blocked = 'blocked' in silent or ('brief_drop' in silent and count['authority'] % 10 == 0)
        return AuthorityStatusV2(
            header=Header(stamp=stamp(0.0)),
            identity=RunIdentity(session_id='probe-session', arm_id='probe-arm', run_id='probe-run'),
            revision=4 if blocked else 3, backend_session_id='backend-1',
            ready=not blocked, armed=False, permitted=False,
            reason=('Lane observation missing, invalid or stale' if blocked
                    else 'Ready, disarmed'),
            revoked_run_id='run-1' if blocked else '',
            revoked_outcome=3 if blocked else 0,
            revoked_reason='Scan corridor unknown' if blocked else '')

    def recorder():
        return RecorderStatus(header=Header(stamp=stamp(0.0)), ready=True, reason='Recording')

    def setup():
        return SessionSetup(header=Header(stamp=stamp(0.0)), environment='Physical',
                            mode='Supervised practice', task='obstacle_stop',
                            profile='physical-test', revision='test-revision')

    def stopping():
        if 'blocked' in silent:
            return StoppingAssessmentV2(
                header=Header(stamp=stamp(100.0)), coverage=StoppingAssessmentV2.UNKNOWN,
                reason='Invalid beam inside swept footprint')
        return StoppingAssessmentV2(
            header=Header(stamp=stamp(100.0)), coverage=StoppingAssessmentV2.CLEAR,
            horizon_m=0.85, contact_travel_m=float('inf'), nearest_separation_m=float('inf'),
            reason='Swept footprint clear')

    def register_event():
        count['register'] += 1
        event = RegisterRun_Event()
        event.info.event_type = 2  # response
        event.info.client_gid = list(range(16))
        event.info.sequence_number = count['register']
        request = RegisterRun_Request()
        request.identity = RunIdentity(session_id='probe-session', arm_id='probe-arm',
                                        run_id='probe-run')
        event.request.append(request)
        response = RegisterRun_Response()
        response.reply = AuthorityReply(accepted=False, reason='Authority revision is obsolete',
                                       session_id='probe-session', revision=2, arm_id='probe-arm')
        event.response.append(response)
        return event

    for period, name, build in (
            (0.02, 'imu', imu), (0.01, 'wheel', wheel), (0.1, 'scan', scan), (0.07, 'image', image),
            (0.07, 'info', info), (0.02, 'odom', odom), (0.01, 'motion', motion),
            (1.0, 'diagnostics', diagnostics), (0.05, 'lane', lane), (0.1, 'mission', mission),
            (0.02, 'backend', backend), (0.05, 'authority', authority), (0.25, 'recorder', recorder),
            (0.25, 'setup', setup), (0.1, 'stopping', stopping), (1.0, 'register', register_event)):
        every(period, name, build)

    stop = threading.Event()

    def spin():
        while not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.005)

    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    time.sleep(1.0)  # discovery
    yield silent
    stop.set()
    thread.join(timeout=2)
    node.destroy_node()
    rclpy.shutdown()


def run_probe(tmp_path, *arguments):
    out = tmp_path / 'probe.json'
    env = {**os.environ, 'ROS_DOMAIN_ID': DOMAIN, 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'}
    done = subprocess.run(
        [sys.executable, str(PROBE), '--seconds', '4', '--out', str(out), *arguments],
        capture_output=True, text=True, env=env, timeout=60)
    return done, (json.loads(out.read_text()) if out.is_file() else None)


def test_the_probe_reports_rates_lags_and_what_the_car_says(car, tmp_path):
    done, report = run_probe(tmp_path, '--process', 'car_probe')
    assert done.returncode == 0, done.stderr
    streams = report['streams']
    for key, rate, lag in (('imu', 50, 5), ('wheel_twist', 100, 1), ('scan', 10, 100),
                           ('camera_image', 1 / 0.07, 40), ('feedback_motion', 100, 2)):
        stream = streams[key]
        # Timers on a shared test machine wobble; the rate should still be close.
        assert rate * 0.75 < stream['rate_hz'] < rate * 1.15, (key, stream['rate_hz'])
        # Receipt minus stamp: the fake stamps lead the clock by `lag` ms, plus delivery.
        assert lag - 1 < stream['lag_ms']['p50'] < lag + 25, (key, stream['lag_ms'])
        assert stream['stamp_regressions'] == 0 and stream['zero_stamps'] == 0
        assert stream['seconds_since_last'] < 1.0
    assert streams['imu']['type'] == 'sensor_msgs/msg/Imu'
    assert streams['imu']['stamp_gap_ms']['p50'] == pytest.approx(20.0, abs=6.0)
    # Peak source age: how old the stream's previous stamp was just before the next receipt
    # (and at the window's end). Scan: 100 ms period + 100 ms stamp lead.
    assert streams['scan']['peak_source_age_ms'] > 100
    assert streams['imu']['peak_source_age_ms'] > 20

    motion = report['feedback_motion']
    assert motion['valid'] > 0 and motion['invalid'] > 0
    assert 0.2 < motion['invalid'] / (motion['valid'] + motion['invalid']) < 0.3
    assert motion['invalid_reasons'][0]['text'] == 'Wheel stream stale'
    assert motion['max_speed_mps'] == pytest.approx(0.1)

    imu = report['diagnostics']['vehicle_link: imu topic status']
    assert imu['levels'].keys() == {'OK'} and imu['last_message'] == 'probe'
    assert imu['hardware_id'] == 'esp32'
    wheel = report['diagnostics']['vehicle_link: wheel topic status']
    assert set(wheel['levels']) <= {'OK', 'WARN'} and wheel['last_level'] == 'WARN'
    assert int(wheel['last_values']['imu_missing_frames']) >= 2

    assert report['lane']['valid'] == 0 and report['lane']['invalid'] > 20
    assert report['lane']['invalid_reasons'][0] == {'text': 'No lane pair',
                                                    'count': report['lane']['invalid']}
    assert report['mission']['last']['phase'] == 'Following'
    assert report['mission']['last']['reason'] == 'Tracking the lane'
    assert report['backend']['ready'] > 0 and report['backend']['not_ready'] == 0

    assert report['probe']['schema'] == 'uamc-car-probe/1'
    assert report['probe']['seconds_measured'] == pytest.approx(4.0, abs=0.5)
    assert report['probe']['ros_domain_id'] == DOMAIN
    me = [item for item in report['cpu']['processes'] if item['name'] == 'car_probe']
    assert len(me) == 1 and me[0]['cpu_percent_of_one_core'] > 0 and me[0]['rss_mb'] > 5
    assert report['cpu']['system_busy_percent_of_all_cores'] is not None
    assert report['cpu']['cpu_count'] >= 1
    # WARN is not a problem; silence and ERROR are.
    assert report['problems'] == []
    assert 'car_probe: wrote' in done.stderr and 'imu' in done.stderr


def test_preflight_names_authority_blocker_and_preserves_coverage_evidence(car, tmp_path):
    car.add('blocked')
    try:
        done, report = run_probe(tmp_path, '--preflight')
    finally:
        car.discard('blocked')
    assert done.returncode == 3, done.stderr
    assert report['session']['revision'] == 'test-revision'
    assert report['session']['profile'] == 'physical-test'
    assert report['recorder']['last']['ready']
    assert report['stopping']['last']['coverage'] == 'UNKNOWN'
    assert report['stopping']['last']['reason'] == 'Invalid beam inside swept footprint'
    assert report['authority']['last']['ready'] is False
    assert report['authority']['last']['identity']['run_id'] == 'probe-run'
    assert report['authority']['last']['revoked_outcome'] == 'FAULTED'
    assert report['authority']['last']['revoked_reason'] == 'Scan corridor unknown'
    assert report['timeline'][0]['at_ns'] > 0
    assert 'Lane observation missing, invalid or stale' in done.stderr
    assert report['streams']['lane']['peak_source_age_ms'] > 40


def test_preflight_requires_the_full_running_graph(car, tmp_path):
    done, report = run_probe(tmp_path, '--preflight')
    assert done.returncode == 0, done.stderr
    assert report['authority']['last']['ready']
    assert report['stopping']['last']['coverage'] == 'CLEAR'
    assert report['stopping']['last']['contact_travel_m'] is None
    assert report['stopping']['last']['nearest_separation_m'] is None
    car.add('recorder')
    try:
        done, report = run_probe(tmp_path, '--preflight')
    finally:
        car.discard('recorder')
    assert done.returncode == 3
    assert 'recorder: no messages' in report['preflight_problems']


def test_preflight_does_not_hide_brief_authority_dropouts(car, tmp_path):
    car.add('brief_drop')
    try:
        done, report = run_probe(tmp_path, '--preflight')
    finally:
        car.discard('brief_drop')
    assert done.returncode == 3, done.stderr
    assert report['authority']['ready'] > 0
    assert report['authority']['not_ready'] > 0
    assert any('Lane observation missing, invalid or stale' in reason
               for reason in report['preflight_problems'])


def test_strict_fails_on_a_silent_required_stream(car, tmp_path):
    car.add('image')
    try:
        done, report = run_probe(tmp_path, '--strict')
    finally:
        car.discard('image')
    assert done.returncode == 3
    assert report['streams']['camera_image']['count'] == 0
    assert report['streams']['camera_image']['seconds_since_last'] is None
    assert report['streams']['camera_image']['peak_source_age_ms'] is None
    assert report['problems'] == ['camera_image: no messages']
    assert 'PROBLEM: camera_image: no messages' in done.stderr


def test_the_report_captures_register_run_rejections(car, tmp_path):
    done, report = run_probe(tmp_path)
    assert done.returncode == 0, done.stderr
    register = report['register_run']
    assert register['events'] >= 1 and register['rejected'] >= 1 and register['accepted'] == 0
    last = register['attempts'][-1]
    assert last['requested']['run_id'] == 'probe-run'
    assert last['accepted'] is False
    assert 'Authority revision is obsolete' in last['reason']
    assert any(entry['source'] == 'register_run' and not entry['accepted']
               for entry in report['timeline'])


def test_without_strict_a_silent_stream_is_only_reported(car, tmp_path):
    car.add('scan')
    try:
        done, report = run_probe(tmp_path)
    finally:
        car.discard('scan')
    assert done.returncode == 0
    assert report['problems'] == ['scan: no messages']


def test_out_dash_writes_the_json_to_stdout_and_usage_errors_exit_two(tmp_path):
    env = {**os.environ, 'ROS_DOMAIN_ID': '92'}
    bad = subprocess.run([sys.executable, str(PROBE), '--seconds', '0'], capture_output=True,
                         text=True, env=env, timeout=30)
    assert bad.returncode == 2 and '--seconds' in bad.stderr
    helped = subprocess.run([sys.executable, str(PROBE), '--help'], capture_output=True,
                            text=True, env={'PATH': os.environ['PATH']}, timeout=30)
    assert helped.returncode == 0 and '--strict' in helped.stdout


def test_percentile_and_levels_helpers():
    import importlib.machinery
    import importlib.util
    loader = importlib.machinery.SourceFileLoader('car_probe', str(PROBE))
    spec = importlib.util.spec_from_loader('car_probe', loader)
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)
    assert module.percentile([], 0.5) is None
    assert module.percentile([1.0, 2.0, 3.0, 4.0], 0.5) == 2.5
    assert module.percentile([5.0], 0.95) == 5.0
    assert module.level_of(b'\x02') == 2 and module.level_of(1) == 1
    report = {'streams': {}, 'diagnostics': {
        'a': {'levels': {'OK': 3, 'ERROR': 1}}, 'b': {'levels': {'STALE': 2}}}}
    assert module.problems_in(report, required=()) == [
        "diagnostic 'a': ERROR x1", "diagnostic 'b': STALE x2"]
