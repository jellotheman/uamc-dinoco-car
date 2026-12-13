#!/usr/bin/env python3
"""Headless smoke run of the Intermediate course scene (sim only, one Gazebo).

Starts `practice_sim.launch.py course:=intermediate`, then checks that the camera
publishes, that the light scheduler publishes a state for every movement, and that a
lamp really changes colour in the rendered image (the car is moved in front of the
junction's signal with the set_pose service). Then the car is set along the connected
route from the declared start (T6b) and the sim-only truth observer's observations are
checked: every message says source = truth, the signs, signal head, bays, zone and
landmark crossings the route passes appear in route order with their along-route
positions, and they arrive with the stated latency. The drive is also recorded (T6c) and the
recording is scored per overlay event by `score_course`, which must pass every event. Saves
frames, the recording (`recording/`) and `check.json`.

Before any of that, the floor (T8g): a camera looking straight down is spawned over the
roundabout, the junction, the east road's crosswalk and the bays, and the bright paint in
each frame must match the organiser's drawing (`floor_camera`, `topdown.paint_agreement`);
the frames are saved as `floor_*.png`.

    ROS_DOMAIN_ID=120 python3 course_smoke.py EVIDENCE_DIR

Needs a sourced workspace. Never run it in ROS domain 97.
"""
import heapq
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

from ament_index_python.packages import get_package_prefix, get_package_share_path
import numpy as np
from PIL import Image as PilImage
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image
from uamc_interfaces.msg import (
    BayObservation, LandmarkEvent, ObservationMeta, SignalObservation, SignalState, SignObservation,
    ZoneObservation)
from uamc_sim import course_world
from uamc_sim.gz_pose import GzPose

LIGHT = 'tl_junction'
SIGN = 'sign_roundabout_342'
RECORDED = ('/clock', '/sim/truth', '/sim/signal_truth', '/perception/signs', '/perception/signals',
            '/perception/bays', '/perception/zones', '/perception/landmarks', '/sim/route_truth')


OBSERVATIONS = {
    '/perception/signs': SignObservation, '/perception/signals': SignalObservation,
    '/perception/bays': BayObservation, '/perception/zones': ZoneObservation,
    '/perception/landmarks': LandmarkEvent,
}


class Probe(Node):
    def __init__(self):
        super().__init__('course_smoke')
        self.frames = []
        self.observed = {topic: [] for topic in OBSERVATIONS}
        self.clock = 0.0
        self.truth_log = []
        for topic, kind in OBSERVATIONS.items():
            self.create_subscription(
                kind, topic, lambda m, topic=topic: self.observed[topic].append((self.clock, m)), 200)
        self.create_subscription(
            Clock, '/clock', lambda m: setattr(self, 'clock', m.clock.sec + m.clock.nanosec * 1e-9),
            qos_profile_sensor_data)
        self.truth = None
        self.create_subscription(Image, '/camera/image_raw', self.frames.append,
                                 qos_profile_sensor_data)
        self.create_subscription(SignalObservation, '/sim/signal_truth', self.on_truth, 10)

    def on_truth(self, message):
        self.truth = message
        self.truth_log.append((self.clock, {s.movement_id: s.state for s in message.signals}))

    def spin_until(self, predicate, seconds, what):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return
        raise RuntimeError(f'Timed out waiting for {what}')

    def state(self):
        if self.truth is None or not self.truth.meta.valid:
            return None
        states = {s.state for s in self.truth.signals}
        return states.pop() if len(states) == 1 else None

    def fresh_frame(self, after_frames=3):
        start = len(self.frames)
        self.spin_until(lambda: len(self.frames) >= start + after_frames, 20, 'camera frames')
        message = self.frames[-1]
        return np.frombuffer(bytes(message.data), np.uint8).reshape(
            message.height, message.width, 3)


def lamp_blobs(mask):
    """Pixels of `mask` in round, compact blobs (a lit lamp), leaving out long stripes: the organiser's red
    bus lane runs right behind the junction's head (T8g) and is as saturated as a lit lamp. Blobs larger
    than 1% of the frame are left out too: from the light's view pose the bus lane's near corner fills a
    compact patch of about 21,000 pixels, while a lit lamp there is a few hundred."""
    import cv2
    count, _, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
    largest = 0.01 * mask.size
    total = 0
    for x, y, w, h, area in stats[1:count]:
        if 0.5 <= w / h <= 2.0 and area >= 0.5 * w * h and area <= largest:
            total += int(area)
    return total


def lamp_pixels(frame):
    red = (frame[..., 0] > 200) & (frame[..., 1] < 60) & (frame[..., 2] < 60)
    green = (frame[..., 1] > 200) & (frame[..., 0] < 60) & (frame[..., 2] < 60)
    return lamp_blobs(red), lamp_blobs(green)


def move_car(partition, x, y, yaw):
    request = (f'name:"uamc" position{{x:{x:.4f} y:{y:.4f} z:0.052}} '
               f'orientation{{z:{math.sin(yaw / 2):.6f} w:{math.cos(yaw / 2):.6f}}}')
    subprocess.run(
        ['gz', 'service', '-s', '/world/practice/set_pose', '--reqtype', 'gz.msgs.Pose',
         '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', request],
        env={**os.environ, 'GZ_PARTITION': partition}, check=True, capture_output=True, timeout=10)


def plan_polyline(snapshot, start_id, via, to):
    """Points along the manifest's route (straight along the drawn edges), for the test driver.
    The observer plans the same route with the course library; this only moves the car."""
    nodes = {n['id']: (n['x'], n['y']) for n in snapshot['nodes']}
    start = next(s for s in snapshot['starts'] if s['id'] == start_id)
    out = {}
    for e in snapshot['edges']:
        out.setdefault(e['from'], []).append(e)

    def leg(a, b):
        best, prev, heap = {a: 0.0}, {}, [(0.0, a)]
        while heap:
            cost, u = heapq.heappop(heap)
            if cost > best[u]:
                continue
            for e in out.get(u, []):
                c = cost + e['length_m']
                if c < best.get(e['to'], 1e9):
                    best[e['to']], prev[e['to']] = c, e
                    heapq.heappush(heap, (c, e['to']))
        edges, u = [], b
        while u != a:
            edges.append(prev[u])
            u = prev[u]['from']
        return edges[::-1]

    waypoints = [start['node'], *via, to]
    edges = [e for a, b in zip(waypoints, waypoints[1:]) for e in leg(a, b)]
    points = [(nodes[edges[0]['from']][0], nodes[edges[0]['from']][1], start['yaw_rad'])]
    for e in edges:
        (x0, y0), (x1, y1) = nodes[e['from']], nodes[e['to']]
        length = math.hypot(x1 - x0, y1 - y0)
        if length < 1e-6:
            continue
        yaw = math.atan2(y1 - y0, x1 - x0)
        steps = max(1, int(length / 0.04))
        for i in range(1, steps + 1):
            points.append((x0 + (x1 - x0) * i / steps, y0 + (y1 - y0) * i / steps, yaw))
    return points, [e['id'] for e in edges]


def check_observations(probe, snapshot, manifest, route_edges, result):
    """The truth observer's output over the drive along the route."""
    every = [m for topic in probe.observed.values() for _, m in topic]
    assert every, 'The truth observer published nothing'
    for message in every:
        meta = message.meta
        assert meta.source == ObservationMeta.SOURCE_TRUTH, 'an observation is not marked truth'
        assert meta.source_id == 'truth_observer' and meta.valid
    result['messages'] = {topic: len(items) for topic, items in probe.observed.items()}

    events = [m for _, m in probe.observed['/perception/landmarks']]
    crossed = [e for e in events if e.event == LandmarkEvent.EVENT_CROSSED]
    observed = [e for e in events if e.event == LandmarkEvent.EVENT_OBSERVED]
    expected = manifest['scored_landmarks']['landmark_passed']
    order = [e.landmark_id for e in crossed if e.landmark_id in expected]
    result['crossed'] = [(e.landmark_id, e.kind, e.edge_id, round(e.s_m, 2)) for e in crossed]
    assert order == expected, f'crossings {order}, expected {expected}'
    assert {e.landmark_id for e in observed} >= {'sl_junction_south', 'sl_ring_318', 'sign_parking_bays'}
    on_route = {e.landmark_id: e for e in crossed if e.landmark_id in expected}
    assert all(e.along_route_valid and e.edge_id for e in on_route.values())
    s_values = [on_route[name].s_m for name in expected]
    assert s_values == sorted(s_values), f'along-route positions out of order: {s_values}'
    assert on_route['sl_junction_south'].edge_id == '1069'
    assert on_route['sl_junction_south'].kind == LandmarkEvent.KIND_STOP_LINE
    assert on_route['sign_roundabout_318'].kind == LandmarkEvent.KIND_SIGN
    assert on_route['bay_s1'].kind == LandmarkEvent.KIND_BAY
    assert all(e.ahead_m == 0.0 for e in crossed)

    sign_ids = {s.landmark_id for _, m in probe.observed['/perception/signs'] for s in m.signs}
    assert {'sign_roundabout_318', 'sign_parking_bays'} <= sign_ids, sign_ids
    ranges = [s.range_m for _, m in probe.observed['/perception/signs'] for s in m.signs]
    assert 0 < min(ranges) and max(ranges) < 1.8, (min(ranges), max(ranges))

    heads = [m for _, m in probe.observed['/perception/signals'] if m.signals]
    assert heads, 'the signal head was never in view'
    movements = {s.movement_id for m in heads for s in m.signals}
    assert movements == {mv['id'] for mv in snapshot['signals'][0]['movements']}
    lit = {s.state for m in heads for s in m.signals}
    assert lit & {SignalState.RED, SignalState.GREEN}, lit
    # The observed state is the lamp truth near its acquisition time (tolerating a change). A message
    # stamped before the truth log starts (published before the logs were cleared for the drive and
    # delivered after) has no truth to compare with and is skipped (a race seen in the T8g gate).
    log_start = min(t for t, _ in probe.truth_log)
    for _, message in probe.observed['/perception/signals']:
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if stamp < log_start - 1.0:
            continue
        for state in message.signals:
            nearby = {states[state.movement_id] for t, states in probe.truth_log
                      if abs(t - stamp) <= 1.0 and state.movement_id in states}
            assert state.state in nearby or state.state == SignalState.UNKNOWN, (
                state, nearby, stamp, log_start, max(t for t, _ in probe.truth_log))

    bay_ids = {b.bay_id for _, m in probe.observed['/perception/bays'] for b in m.bays}
    assert {'bay_s1', 'bay_s2'} <= bay_ids
    assert all(b.occupancy == 1 for _, m in probe.observed['/perception/bays'] for b in m.bays)  # FREE
    zone_ids = {z.zone_id for _, m in probe.observed['/perception/zones'] for z in m.zones}
    assert 'z_rb1_ring' in zone_ids, zone_ids

    # Latency: each message arrived about latency_s (0.10) of sim time after its stamp.
    delays = sorted(clock - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
                    for clock, m in probe.observed['/perception/signs'])
    result['latency_s_median'] = round(delays[len(delays) // 2], 3)
    assert 0.08 <= delays[len(delays) // 2] <= 0.35, delays[len(delays) // 2]
    result['route_edges'] = len(route_edges)


def start_recording(directory, manifest, snapshot):
    """Record the drive as a course session (what `practice.launch.py` records for one): the
    session file the scorers read, and a bag of the truth and observation topics."""
    directory.mkdir(parents=True, exist_ok=True)
    # The course scene the recording is scored against, as the launch records it.
    (directory / 'course_view.json').write_text(json.dumps(course_world.course_view_for('intermediate')[0]))
    (directory / 'session.json').write_text(json.dumps({
        'environment': 'Simulation', 'mode': 'Course smoke', 'session_id': 'course-smoke',
        'revision': 'course smoke recording', 'obstacle': 'absent', 'course_view': 'course_view.json',
        'scene': {'scene_revision': manifest['scene_revision'], 'segments': [],
                  'course': {'name': 'intermediate', 'course_id': snapshot['course_id'], 'revision': snapshot['revision'],
                             'start': manifest['start'], 'route': manifest['route']}},
    }, indent=2) + '\n')
    log = (directory / 'recorder.log').open('w')
    process = subprocess.Popen(
        ['ros2', 'bag', 'record', '--disable-keyboard-controls', '--storage', 'mcap',
         '-o', str(directory / 'bag'), '--topics', *RECORDED],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    return process


def stop_recording(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(30)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
            raise RuntimeError('The recorder did not shut down after SIGINT')


def score_recording(directory, result):
    """Score the recording per overlay event; every landmark of the route must be passed."""
    scorer = Path(get_package_prefix('uamc_bringup'), 'lib/uamc_bringup/score_course')
    done = subprocess.run([str(scorer), str(directory)], capture_output=True, text=True, timeout=120)
    (directory / 'score.json').write_text(done.stdout)
    assert done.returncode == 0, f'score_course exited {done.returncode}: {done.stdout[-600:]}{done.stderr}'
    verdict = json.loads(done.stdout)
    result['scored_events'] = {name: event['pass'] for name, event in verdict['events'].items()}
    assert verdict['pass'] and list(verdict['events']) == manifest_landmarks(directory), verdict


# Floor views (course x, y): clear of the car at its declared start (15.29, 1.54).
FLOOR_VIEWS = {'roundabout': (16.04, 10.57), 'junction': (15.30, 3.30), 'east_crosswalk': (17.07, 2.60),
               'bays': (10.60, 0.80)}
FLOOR_AGREEMENT = 0.97


def check_floor(evidence, result):
    """The live renderer shows the organiser's paint where the drawing has it (T8g)."""
    import cv2
    from uamc_sim import floor_camera
    camera = floor_camera.FloorCamera()
    result['floor'] = {}
    for label, (x, y) in FLOOR_VIEWS.items():
        image, grid = camera.look(label, x, y)
        cv2.imwrite(str(evidence / f'floor_{label}.png'), image)
        agreement = floor_camera.agreement(image, grid)
        result['floor'][label] = {'precision': round(agreement.precision, 4),
                                  'recall': round(agreement.recall, 4), 'drawn_px': agreement.drawn}
        assert agreement.drawn > 10000, (label, agreement)
        assert agreement.precision > FLOOR_AGREEMENT and agreement.recall > FLOOR_AGREEMENT, (label, agreement)


def manifest_landmarks(directory):
    return course_world.load_manifest('intermediate')['scored_landmarks']['landmark_passed']


def view_of(furniture, back_m):
    """Car pose in its lane, back_m behind a sign or signal head, looking at it."""
    yaw = furniture['yaw']
    d = (math.cos(yaw), math.sin(yaw))
    n = (-d[1], d[0])
    side = course_world.SIDE_OFFSET_M
    return (furniture['x'] - n[0] * side - d[0] * back_m,
            furniture['y'] - n[1] * side - d[1] * back_m, yaw)


def main():
    evidence = Path(sys.argv[1]).resolve()
    evidence.mkdir(parents=True, exist_ok=True)
    domain = os.environ.get('ROS_DOMAIN_ID', '')
    if not domain or domain == '97':
        raise SystemExit('Set ROS_DOMAIN_ID to a live simulation domain (not 97)')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    partition = os.environ.get('GZ_PARTITION', f'uamc_practice_{domain}')
    os.environ['GZ_PARTITION'] = partition

    # The same writer the launch uses, only to know where the furniture stands.
    share = get_package_share_path('uamc_sim')
    manifest = course_world.load_manifest('intermediate')
    data = get_package_share_path('uamc_course') / 'data'
    snapshot = course_world.export_snapshot(
        data / manifest['course']['graph'], data / manifest['course']['overlay'],
        Path(get_package_prefix('uamc_course'), 'lib/uamc_course/course_export'))
    with tempfile.TemporaryDirectory() as scratch:
        index = course_world.write_course_world(
            share / 'worlds/practice_base.sdf', Path(scratch) / 'w.sdf', snapshot, manifest,
            share / 'textures')

    result = {}
    recorder = None
    rclpy.init()
    probe = Probe()
    with (evidence / 'launch.log').open('w') as log:
        process = subprocess.Popen(
            ['ros2', 'launch', 'uamc_sim', 'practice_sim.launch.py', 'course:=intermediate'],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            probe.spin_until(lambda: len(probe.frames) >= 5, 90, 'the first camera frames')
            started = time.monotonic()
            count = len(probe.frames)
            probe.spin_until(lambda: time.monotonic() - started > 3.0, 10, 'a rate window')
            result['camera_hz'] = round((len(probe.frames) - count) / (time.monotonic() - started), 1)
            assert result['camera_hz'] > 2.0, f"camera too slow: {result['camera_hz']} Hz"
            PilImage.fromarray(probe.fresh_frame()).save(evidence / 'frame_spawn.png')
            check_floor(evidence, result)

            probe.spin_until(lambda: probe.truth is not None and probe.truth.meta.valid, 60,
                             'the light scheduler')
            movements = [s.movement_id for s in probe.truth.signals]
            result['movements'] = movements
            assert movements == [m['id'] for m in snapshot['signals'][0]['movements']]
            assert probe.truth.meta.source == probe.truth.meta.SOURCE_TRUTH

            move_car(partition, *view_of(index['signals'][LIGHT], 1.23))
            frames = {}
            for name, code in (('red', SignalState.RED), ('green', SignalState.GREEN)):
                probe.spin_until(lambda c=code: probe.state() == c, 40, f'{name} truth')
                frame = probe.fresh_frame(after_frames=4)
                PilImage.fromarray(frame).save(evidence / f'frame_light_{name}.png')
                frames[name] = lamp_pixels(frame)
            result['lamp_pixels_red_green'] = frames
            assert frames['red'][0] >= 20 and frames['red'][1] <= 2, frames
            assert frames['green'][1] >= 20 and frames['green'][0] <= 2, frames

            move_car(partition, *view_of(index['signs'][SIGN], 1.0))
            time.sleep(1.0)
            PilImage.fromarray(probe.fresh_frame(after_frames=4)).save(
                evidence / 'frame_ring_entry_sign.png')

            # The connected route (T6b): set the car along it from the declared start, in 4 cm
            # steps, and let the truth observer report what it passes.
            points, route_edges = plan_polyline(
                snapshot, manifest['start'], manifest['route']['via'], manifest['route']['to'])
            assert index['spawn']['start'] == manifest['start']
            set_pose = GzPose()
            set_pose(*points[0])
            probe.spin_until(lambda: probe.truth_log and probe.state() is not None, 40,
                             'the lamps at the start')
            for observations in probe.observed.values():
                observations.clear()
            probe.truth_log.clear()
            result['route_points'] = len(points)
            recorder = start_recording(evidence / 'recording', manifest, snapshot)
            end = time.monotonic() + 3.0  # the recorder subscribes before the car moves
            while time.monotonic() < end:
                rclpy.spin_once(probe, timeout_sec=0.05)
            for x, y, yaw in points:
                set_pose(x, y, yaw)
                end = time.monotonic() + 0.045
                while time.monotonic() < end:
                    rclpy.spin_once(probe, timeout_sec=0.005)
            time.sleep(0.5)
            end = time.monotonic() + 0.5
            while time.monotonic() < end:
                rclpy.spin_once(probe, timeout_sec=0.05)
            check_observations(probe, snapshot, manifest, route_edges, result)
            stop_recording(recorder)
            score_recording(evidence / 'recording', result)
            result['passed'] = True
        finally:
            if recorder is not None:
                stop_recording(recorder)
            probe.destroy_node()
            rclpy.shutdown()
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(30)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
                    raise RuntimeError('Launch did not shut down after SIGINT')
    (evidence / 'check.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
