#!/usr/bin/env python3
"""Sim check of the camera observation node (Increment 3, T8b): one Gazebo, the Intermediate scene.

Starts `practice.launch.py course:=intermediate detector:=true observation:=true` (the world, the
detector, the observation node, the truth observer's copies moved to /sim/truth_signs and
/sim/truth_signals, the light scheduler) and moves the car in front of the scene's signs and the
junction's signal at a set of distances (`set_pose`; the session is disarmed, nothing drives).
Everything the observation node publishes is compared with the simulator's truth:

* `--detector oracle`: the detector is idle and this script publishes boxes projected from the
  simulator's true poses (perfect detection) as /perception/detections. That measures the
  observation step alone: voting, range from known size, and light state read from rendered
  lamps, against /sim/signal_truth and the true distance. It is not a detection result.
* `--detector model`: the configured model (`--detector-params`, default the COCO smoke model
  of the T8a README, no model trained on our classes exists) runs for real. That measures what
  the model finds in the rendered frames, per distance, and what the observation node makes of it.

Writes `check.json` (the numbers, never a pass/fail on detection) and keeps the recording
(`recording/`) for the replay check.

    ROS_DOMAIN_ID=33 python3 observation_smoke.py EVIDENCE_DIR --detector oracle|model

Needs a sourced workspace. Never run it in ROS domain 97.
"""
from argparse import ArgumentParser
import json
import math
import os
from pathlib import Path
import signal
import statistics
import subprocess
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image
from geometry_msgs.msg import PoseStamped
import tf2_ros
from uamc_interfaces.msg import (ObjectObservation, ObservationMeta, SignalObservation,
                                 SignalState, SignObservation)
from uamc_sim import course_world
from uamc_sim.gz_pose import GzPose
from vision_msgs.msg import (Detection2D, Detection2DArray, ObjectHypothesisWithPose)

STATE_NAMES = {0: 'unknown', 1: 'red', 2: 'yellow', 3: 'green'}
SIGN_DISTANCES = (2.0, 1.5, 1.2, 1.0, 0.8, 0.6, 0.5)
LIGHT_DISTANCES = (2.0, 1.5, 1.0, 0.6)
SIGN_DWELL_S = 3.0
LIGHT_DWELL_S = 24.0  # a whole schedule (22 s) per distance
SETTLE_S = 1.5
# The COCO smoke model names its stop sign `stop_sign`: compared with our `stop` here, only here.
COCO_SIGN_NAMES = {'stop_sign': 'stop'}


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Probe(Node):
    def __init__(self, oracle, scene):
        super().__init__('observation_smoke', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=False)])
        self.oracle = oracle
        self.scene = scene
        self.clock = 0.0
        self.pose = None
        self.info = None
        self.frames = 0
        self.truth_log = []   # (clock, state)
        self.messages = {name: [] for name in
                         ('signs', 'signals', 'objects', 'truth_signs', 'truth_signals', 'detections')}
        self.pending = []     # oracle detections waiting for the node to have the image
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.create_subscription(Clock, '/clock', lambda m: setattr(
            self, 'clock', m.clock.sec + m.clock.nanosec * 1e-9), qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/sim/truth', lambda m: setattr(self, 'pose', m), 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', lambda m: setattr(self, 'info', m),
                                 qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(SignalObservation, '/sim/signal_truth', self.on_lamp_truth, 10)
        for name, kind, topic in (
                ('signs', SignObservation, '/perception/signs'),
                ('signals', SignalObservation, '/perception/signals'),
                ('objects', ObjectObservation, '/perception/objects'),
                ('truth_signs', SignObservation, '/sim/truth_signs'),
                ('truth_signals', SignalObservation, '/sim/truth_signals'),
                ('detections', Detection2DArray, '/perception/detections')):
            self.create_subscription(kind, topic, lambda m, n=name: self.messages[n].append((self.clock, m)), 200)
        self.publisher = self.create_publisher(Detection2DArray, '/perception/detections', 5) if oracle else None
        self.last_oracle_stamp = -1.0
        if oracle:
            self.create_timer(0.02, self.flush_oracle)

    def on_lamp_truth(self, message):
        states = {s.state for s in message.signals}
        if len(states) == 1:
            state = states.pop()
            if not self.truth_log or self.truth_log[-1][1] != state:
                self.truth_log.append((self.clock, state))  # when it changed

    def truth_state_at(self, t, settle_s=1.6):
        """The lamp state at sim time t, or None within `settle_s` of a change (the render and the
        voting both lag a change)."""
        current = [(c, s) for c, s in self.truth_log if c <= t]
        if not current or t - current[-1][0] < settle_s:
            return None
        return current[-1][1]

    def spin_until(self, predicate, seconds, what):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return
        raise RuntimeError(f'Timed out waiting for {what}')

    def spin_sim(self, seconds):
        start = self.clock
        end = time.monotonic() + seconds * 20 + 30
        while self.clock - start < seconds and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    # ---- the oracle detector: boxes projected from the true poses ----
    def project(self, points_world):
        """Image pixels of world points through the true car pose and the camera's TF."""
        pose = self.pose.pose
        yaw = yaw_of(pose.orientation)
        c, s = math.cos(yaw), math.sin(yaw)
        transform = self.buffer.lookup_transform('camera_optical_frame', 'base_link', rclpy.time.Time())
        t = transform.transform
        q = t.rotation
        r = np.array([
            [1 - 2 * (q.y ** 2 + q.z ** 2), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w)],
            [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x ** 2 + q.z ** 2), 2 * (q.y * q.z - q.x * q.w)],
            [2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w), 1 - 2 * (q.x ** 2 + q.y ** 2)]])
        origin = np.array([t.translation.x, t.translation.y, t.translation.z])
        k = np.array(self.info.k).reshape(3, 3)
        pixels = []
        for x, y, z in points_world:
            dx, dy = x - pose.position.x, y - pose.position.y
            body = np.array([dx * c + dy * s, -dx * s + dy * c, z - pose.position.z])
            cam = r @ body + origin
            if cam[2] <= 0.05:
                return None
            pixels.append((k[0, 0] * cam[0] / cam[2] + k[0, 2], k[1, 1] * cam[1] / cam[2] + k[1, 2]))
        return pixels

    def box_of(self, x, y, yaw, half_w, half_d, z0, z1):
        corners = []
        for u in (-half_d, half_d):
            for v in (-half_w, half_w):
                for z in (z0, z1):
                    corners.append((x + u * math.cos(yaw) - v * math.sin(yaw),
                                    y + u * math.sin(yaw) + v * math.cos(yaw), z))
        pixels = self.project(corners)
        if pixels is None:
            return None
        us, vs = [p[0] for p in pixels], [p[1] for p in pixels]
        left, right, top, bottom = max(0.0, min(us)), min(self.info.width - 1.0, max(us)), \
            max(0.0, min(vs)), min(self.info.height - 1.0, max(vs))
        if right - left < 2 or bottom - top < 2:
            return None
        return ((left + right) / 2, (top + bottom) / 2, right - left, bottom - top)

    def on_image(self, image):
        self.frames += 1
        if not self.oracle or self.pose is None or self.info is None:
            return
        stamp = image.header.stamp.sec + image.header.stamp.nanosec * 1e-9
        if stamp - self.last_oracle_stamp < 0.14:
            return  # about 7 frames a second, like the detector
        self.last_oracle_stamp = stamp
        boxes = []
        try:
            for name, sign in self.scene['signs'].items():
                box = self.box_of(sign['x'], sign['y'], sign['yaw'], 0.03, 0.002, 0.17, 0.23)
                if box and self.faces_camera(sign):
                    boxes.append((sign['type'], box))
            for head in self.scene['signals'].values():
                box = self.box_of(head['x'], head['y'], head['yaw'], 0.03, 0.02, 0.0, 0.24)
                if box and self.faces_camera(head):
                    boxes.append(('traffic_light', box))
        except tf2_ros.TransformException:
            return
        array = Detection2DArray()
        array.header = image.header
        for class_id, (cx, cy, w, h) in boxes:
            d = Detection2D()
            d.header = image.header
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = class_id
            hypothesis.hypothesis.score = 0.9
            d.results.append(hypothesis)
            d.bbox.center.position.x, d.bbox.center.position.y = cx, cy
            d.bbox.size_x, d.bbox.size_y = w, h
            array.detections.append(d)
        self.pending.append((time.monotonic() + 0.04, array))

    def faces_camera(self, thing):
        pose = self.pose.pose
        wx, wy = pose.position.x - thing['x'], pose.position.y - thing['y']
        length = math.hypot(wx, wy)
        return length > 1e-6 and (-math.cos(thing['yaw']) * wx - math.sin(thing['yaw']) * wy) / length > 0.26

    def flush_oracle(self):
        while self.pending and self.pending[0][0] <= time.monotonic():
            self.publisher.publish(self.pending.pop(0)[1])


def stop(process, name, seconds=40):
    if process is not None and process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(seconds)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
            raise RuntimeError(f'{name} did not shut down after SIGINT')


def summary(values):
    return {'n': len(values), 'mean': round(statistics.fmean(values), 4) if values else None,
            'max_abs': round(max(abs(v) for v in values), 4) if values else None}


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('evidence', type=Path)
    parser.add_argument('--detector', choices=['oracle', 'model'], required=True)
    parser.add_argument('--detector-params', default=str(Path.home() / '.local/share/uamc/models/smoke_detector.yaml'))
    parser.add_argument('--observation-params', default='')
    parser.add_argument('--quick', action='store_true', help='fewer distances, a short light dwell')
    args = parser.parse_args()
    evidence = args.evidence.resolve()
    evidence.mkdir(parents=True, exist_ok=True)
    domain = os.environ.get('ROS_DOMAIN_ID', '')
    if not domain or domain == '97':
        raise SystemExit('Set ROS_DOMAIN_ID to a live simulation domain (not 97)')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    oracle = args.detector == 'oracle'
    scene = course_world.course_view_for('intermediate')[0]['index']
    sign_distances = (1.5, 1.0, 0.6) if args.quick else SIGN_DISTANCES
    light_distances = (1.5,) if args.quick else LIGHT_DISTANCES
    light_dwell = 6.0 if args.quick else LIGHT_DWELL_S

    detector_params = args.detector_params
    observation_params = args.observation_params
    if oracle:
        # No model: the detector idles and this script is the only publisher of /perception/detections.
        detector_params = str(evidence / 'idle_detector.yaml')
        Path(detector_params).write_text('object_detector:\n  ros__parameters:\n    model_param: ""\n')
    elif not observation_params:
        # The COCO smoke model's names for what it can see.
        observation_params = str(evidence / 'coco_observation.yaml')
        Path(observation_params).write_text(
            'observation_node:\n  ros__parameters:\n    pedestrian_class: person\n    car_class: car\n')
    launch = ['ros2', 'launch', 'uamc_bringup', 'practice.launch.py', 'course:=intermediate',
              'obstacle:=absent', 'headless:=true', 'detector:=true', 'observation:=true',
              f'detector_params:={detector_params}', f'record_root:={evidence / "recording"}']
    if observation_params:
        launch.append(f'observation_params:={observation_params}')

    result = {'detector': args.detector, 'sign_distances_m': list(sign_distances),
              'light_distances_m': list(light_distances)}
    session = None
    rclpy.init()
    probe = Probe(oracle, scene)
    sim = None
    try:
        sim = subprocess.Popen(launch, stdout=(evidence / 'launch.log').open('w'),
                               stderr=subprocess.STDOUT, start_new_session=True)
        probe.spin_until(lambda: probe.pose is not None and probe.clock > 0.5 and probe.info is not None,
                         180, 'the simulator, its camera and the truth pose')
        session_file = next((evidence / 'recording').glob('*/session.json'))
        session = json.loads(session_file.read_text())
        result['recording'] = str(session_file.parent)
        os.environ['GZ_PARTITION'] = session['gz_partition']
        move = GzPose()
        # Wait for the camera image path and (oracle) the TF to exist.
        probe.spin_until(lambda: probe.frames > 5, 60, 'camera frames')
        windows = []   # (kind, id, distance, start clock, end clock)

        def stand_before(thing, distance):
            x = thing['x'] - distance * math.cos(thing['yaw'])
            y = thing['y'] - distance * math.sin(thing['yaw'])
            move(x, y, thing['yaw'])

        def dwell(kind, name, thing, distance, seconds):
            stand_before(thing, distance)
            probe.spin_sim(SETTLE_S)
            start = probe.clock
            probe.spin_sim(seconds)
            car = probe.pose.pose.position
            windows.append((kind, name, distance, start, probe.clock, dict(thing), (car.x, car.y)))

        for name, sign in scene['signs'].items():
            for distance in sign_distances:
                dwell('sign', name, sign, distance, SIGN_DWELL_S)
        for name, head in scene['signals'].items():
            for distance in light_distances:
                dwell('light', name, head, distance, light_dwell)
        probe.spin_sim(2.0)
        result.update(analyse(probe, windows, oracle))
    finally:
        stop(sim, 'practice launch')
        probe.destroy_node()
        rclpy.shutdown()
    (evidence / 'check.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))


def in_window(messages, start, end):
    return [m for clock, m in messages if start <= stamp_s(m.header) <= end]


def stamp_s(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def analyse(probe, windows, oracle):
    """The numbers: per kind and distance, what the node published against what the simulator knows."""
    out = {'signs': {}, 'lights': {}}
    for kind, name, distance, start, end, thing, (car_x, car_y) in windows:
        true_range = math.hypot(thing['x'] - car_x, thing['y'] - car_y)
        if kind == 'sign':
            cell = out['signs'].setdefault(f'{name}@{distance:.1f}m', {})
            detections = in_window(probe.messages['detections'], start, end)
            observations = in_window(probe.messages['signs'], start, end)
            reference = in_window(probe.messages['truth_signs'], start, end)
            wanted = thing['type']
            named = lambda cls: COCO_SIGN_NAMES.get(cls, cls)  # noqa: E731
            seen = [any(named(d.results[0].hypothesis.class_id) == wanted for d in a.detections if d.results)
                    for a in detections]
            confirmed = [[s for s in o.signs if named(s.sign_class) == wanted] for o in observations]
            truth_has = [any(s.landmark_id == name for s in t.signs) for t in reference]
            ranges = [s.range_m - true_range for c in confirmed for s in c if s.range_valid]
            cell.update({
                'true_range_m': round(true_range, 3), 'sign_type': wanted,
                'detector_frames': len(detections), 'detector_found_fraction':
                    round(sum(seen) / len(seen), 3) if seen else None,
                'observation_frames': len(observations), 'confirmed_fraction':
                    round(sum(1 for c in confirmed if c) / len(confirmed), 3) if confirmed else None,
                'truth_observer_frames': len(reference), 'truth_observer_sees_fraction':
                    round(sum(truth_has) / len(truth_has), 3) if truth_has else None,
                'range_error_m': summary(ranges),
                'sources': sorted({o.meta.source_id for o in observations}),
            })
        else:
            cell = out['lights'].setdefault(f'{name}@{distance:.1f}m', {})
            detections = in_window(probe.messages['detections'], start, end)
            observations = in_window(probe.messages['signals'], start, end)
            truth_state = lambda o: probe.truth_state_at(stamp_s(o.header))  # noqa: E731
            right = wrong = unknown = unscored = no_report = 0
            confusion = {}
            for o in observations:
                expected = truth_state(o)
                reported = {s.state for s in o.signals}
                if not o.signals:
                    no_report += 1
                    continue
                if expected is None:
                    unscored += 1
                    continue
                state = reported.pop() if len(reported) == 1 else 0
                key = f'{STATE_NAMES[expected]}->{STATE_NAMES[state]}'
                confusion[key] = confusion.get(key, 0) + 1
                if state == 0:
                    unknown += 1
                elif state == expected:
                    right += 1
                else:
                    wrong += 1
            scored = right + wrong + unknown
            cell.update({
                'true_range_m': round(true_range, 3), 'detector_frames': len(detections),
                'detector_housing_fraction': round(sum(
                    1 for a in detections if any(d.results and d.results[0].hypothesis.class_id == 'traffic_light'
                                                for d in a.detections)) / len(detections), 3) if detections else None,
                'observation_frames': len(observations), 'frames_with_a_signal': scored + unscored,
                'scored_frames': scored, 'correct': right, 'wrong': wrong, 'unknown': unknown,
                'accuracy': round(right / scored, 3) if scored else None,
                'wrong_state_rate': round(wrong / scored, 3) if scored else None,
                'confusion': confusion, 'frames_without_a_housing': no_report,
            })
    out['messages'] = {name: len(items) for name, items in probe.messages.items()}
    return out


if __name__ == '__main__':
    main()
