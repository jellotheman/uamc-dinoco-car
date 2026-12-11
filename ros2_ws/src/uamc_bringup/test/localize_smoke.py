#!/usr/bin/env python3
"""Sim check of the course matcher (Increment 3, T5): one Gazebo, the whole connected route.

Starts `practice_sim.launch.py course:=intermediate` (the world, the truth observer, the light
scheduler), then `localize_sim.launch.py`: the odometry relay with the injected error
(`--odom-error`, default car_like), the course matcher and the sim-only route driver, which steers
the car along the 77-edge route through the tracker seam. The run is recorded and scored by
`score_course` (the `localization_error` evaluator): along-route error against the simulator's
truth, at most 0.15 m just after each snap and 0.30 m between snaps; with `--declared-start` naming
a start the car was not placed at, the first snap must be rejected and the status LOST instead.

    ROS_DOMAIN_ID=120 python3 localize_smoke.py EVIDENCE_DIR [--odom-error car_like] [--declared-start ID]

Needs a sourced workspace. Never run it in ROS domain 97.
"""
from argparse import ArgumentParser
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix, get_package_share_path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from uamc_interfaces.msg import RouteProgress
from uamc_sim import course_world

RECORDED = ('/clock', '/sim/truth', '/sim/signal_truth', '/perception/signs', '/perception/signals',
            '/perception/bays', '/perception/zones', '/perception/landmarks', '/sim/route_truth',
            '/localization/route_progress', '/odometry/filtered', '/tf')


class Probe(Node):
    def __init__(self):
        super().__init__('localize_smoke')
        self.truth = None
        self.progress = None
        self.rejected_at = None
        self.clock = 0.0
        self.create_subscription(RouteProgress, '/sim/route_truth', lambda m: setattr(self, 'truth', m), 50)
        self.create_subscription(RouteProgress, '/localization/route_progress', self.on_progress, 50)
        self.create_subscription(Clock, '/clock', lambda m: setattr(
            self, 'clock', m.clock.sec + m.clock.nanosec * 1e-9), qos_profile_sensor_data)

    def on_progress(self, message):
        self.progress = message
        if message.snaps_rejected and self.rejected_at is None:
            self.rejected_at = self.clock

    def spin_until(self, predicate, seconds, what):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return
        raise RuntimeError(f'Timed out waiting for {what}')


def stop(process, name, seconds=30):
    if process is not None and process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(seconds)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
            raise RuntimeError(f'{name} did not shut down after SIGINT')


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('evidence', type=Path)
    parser.add_argument('--odom-error', default='car_like', choices=['none', 'car_like'])
    parser.add_argument('--declared-start', default='')
    parser.add_argument('--tracker', default='rpp', choices=['lane_steering', 'rpp'])
    parser.add_argument('--timeout', type=float, default=900.0, help='wall seconds for the drive')
    args = parser.parse_args()
    evidence = args.evidence.resolve()
    evidence.mkdir(parents=True, exist_ok=True)
    domain = os.environ.get('ROS_DOMAIN_ID', '')
    if not domain or domain == '97':
        raise SystemExit('Set ROS_DOMAIN_ID to a live simulation domain (not 97)')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['GZ_PARTITION'] = os.environ.get('GZ_PARTITION', f'uamc_practice_{domain}')

    share = get_package_share_path('uamc_sim')
    manifest = course_world.load_manifest('intermediate')
    data = get_package_share_path('uamc_course') / 'data'
    snapshot = course_world.export_snapshot(
        data / manifest['course']['graph'], data / manifest['course']['overlay'],
        Path(get_package_prefix('uamc_course'), 'lib/uamc_course/course_export'))
    declared = args.declared_start or manifest['start']
    wrong = declared != manifest['start']

    recording = evidence / 'recording'
    recording.mkdir(parents=True, exist_ok=True)
    session = {
        'environment': 'Simulation', 'mode': 'Localization smoke', 'session_id': 'localize-smoke',
        'revision': 'localize smoke recording', 'obstacle': 'absent',
        'odom_error': args.odom_error, 'tracker': args.tracker,
        'scene': {'scene_revision': manifest['scene_revision'], 'segments': [],
                  'course': {'name': 'intermediate', 'course_id': snapshot['course_id'],
                             'revision': snapshot['revision'], 'start': manifest['start'],
                             'route': manifest['route'],
                             'localization': {'declared_start': declared, 'placed_start': manifest['start']}}},
    }
    # The course scene the recording is scored against, as the launch records it.
    (recording / 'course_view.json').write_text(json.dumps(course_world.course_view_for('intermediate')[0]))
    session['course_view'] = 'course_view.json'
    (recording / 'session.json').write_text(json.dumps(session, indent=2) + '\n')

    result = {'odom_error': args.odom_error, 'tracker': args.tracker, 'declared_start': declared, 'placed_start': manifest['start']}
    sim = matcher = recorder = None
    rclpy.init()
    probe = Probe()
    try:
        sim = subprocess.Popen(
            ['ros2', 'launch', 'uamc_sim', 'practice_sim.launch.py', 'course:=intermediate'],
            stdout=(evidence / 'sim.log').open('w'), stderr=subprocess.STDOUT, start_new_session=True)
        probe.spin_until(lambda: probe.truth is not None and probe.clock > 0.5, 120, 'the simulator and truth observer')
        recorder = subprocess.Popen(
            ['ros2', 'bag', 'record', '--use-sim-time', '--disable-keyboard-controls', '--storage', 'mcap',
             '-o', str(recording / 'bag'), '--topics', *RECORDED],
            stdout=(recording / 'recorder.log').open('w'), stderr=subprocess.STDOUT, start_new_session=True)
        time.sleep(4.0)
        launch = ['ros2', 'launch', 'uamc_bringup', 'localize_sim.launch.py',
                  f'session_file:={recording / "session.json"}', f'odom_error:={args.odom_error}',
                  f'declared_start:={declared}', f'tracker:={args.tracker}']
        matcher = subprocess.Popen(launch, stdout=(evidence / 'localize.log').open('w'),
                                   stderr=subprocess.STDOUT, start_new_session=True)
        probe.spin_until(lambda: probe.progress is not None, 60, 'the course matcher')
        started = time.monotonic()
        clock0 = probe.clock
        last_print = 0.0
        progress_at, best_s = probe.clock, 0.0
        while time.monotonic() - started < args.timeout:
            rclpy.spin_once(probe, timeout_sec=0.05)
            if matcher.poll() is not None:
                raise RuntimeError('the localization launch exited early; see localize.log')
            if probe.truth.route_s_m > best_s + 0.05:
                best_s, progress_at = probe.truth.route_s_m, probe.clock
            if probe.clock - progress_at > 30.0 and not (wrong and probe.rejected_at is not None) and best_s < 29.0:
                raise RuntimeError(f'the route driver stalled at s = {best_s:.2f} m; see localize.log')
            now = time.monotonic()
            if now - last_print > 20.0:
                last_print = now
                print(f'  t={probe.clock - clock0:6.1f}s truth_s={probe.truth.route_s_m:6.2f} '
                      f'est_s={probe.progress.route_s_m:6.2f} status={probe.progress.status} '
                      f'accepted={probe.progress.snaps_accepted} rejected={probe.progress.snaps_rejected}',
                      flush=True)
            if wrong and probe.rejected_at is not None and probe.clock - probe.rejected_at > 8.0:
                break
            # The driver stops 0.1 m before the end of the 30 m route: done once the car stands there.
            if probe.truth.route_s_m > 29.0 and not wrong and probe.clock - progress_at > 6.0:
                break
        else:
            raise RuntimeError(f'the route was not finished within {args.timeout:.0f} s')
        for _ in range(60):  # let the last messages arrive
            rclpy.spin_once(probe, timeout_sec=0.05)
        result['truth_route_s_m'] = probe.truth.route_s_m
        result['sim_seconds'] = round(probe.clock - clock0, 1)
        result['progress_final'] = {
            'status': probe.progress.status, 'route_s_m': round(probe.progress.route_s_m, 3),
            'snaps_accepted': probe.progress.snaps_accepted,
            'snaps_rejected': probe.progress.snaps_rejected, 'reason': probe.progress.reason}
        stop(matcher, 'localize launch')
        stop(recorder, 'recorder')
        recorder = None
        scorer = Path(get_package_prefix('uamc_bringup'), 'lib/uamc_bringup/score_course')
        done = subprocess.run([str(scorer), str(recording)], capture_output=True, text=True, timeout=300)
        (recording / 'score.json').write_text(done.stdout)
        verdict = json.loads(done.stdout)
        localization = verdict['events']['localization']
        result['localization'] = localization
        result['scored_events'] = {name: event['pass'] for name, event in verdict['events'].items()}
        # This mode scores the matcher. The landmark-passed events are listed above for reference:
        # they belong to the course smoke, and the driver stops 0.1 m short of the route's end,
        # where the last bay (bay_s1, 8.60 m) lies.
        passed = localization['pass']
        result['passed'] = bool(passed)
        assert passed, f'score_course: {json.dumps(localization)[:900]}'
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        stop(matcher, 'localize launch')
        stop(recorder, 'recorder')
        stop(sim, 'simulator')
        (evidence / 'check.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
