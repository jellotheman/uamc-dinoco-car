#!/usr/bin/env python3
"""Headless smoke run of the Intermediate course scene (sim only, one Gazebo).

Starts `practice_sim.launch.py course:=intermediate`, then checks that the camera
publishes, that the light scheduler publishes a state for every movement, and that a
lamp really changes colour in the rendered image (the car is moved in front of the
junction's signal with the set_pose service). Saves frames to the evidence directory.

    ROS_DOMAIN_ID=120 python3 course_smoke.py EVIDENCE_DIR

Needs a sourced workspace. Never run it in ROS domain 97.
"""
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
from sensor_msgs.msg import Image
from uamc_interfaces.msg import SignalState
from uamc_interfaces.msg import SignalObservation
from uamc_sim import course_world

LIGHT = 'tl_junction'
SIGN = 'sign_stop_342'


class Probe(Node):
    def __init__(self):
        super().__init__('course_smoke')
        self.frames = []
        self.truth = None
        self.create_subscription(Image, '/camera/image_raw', self.frames.append,
                                 qos_profile_sensor_data)
        self.create_subscription(SignalObservation, '/sim/signal_truth',
                                 lambda m: setattr(self, 'truth', m), 10)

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


def lamp_pixels(frame):
    red = int(((frame[..., 0] > 200) & (frame[..., 1] < 60) & (frame[..., 2] < 60)).sum())
    green = int(((frame[..., 1] > 200) & (frame[..., 0] < 60) & (frame[..., 2] < 60)).sum())
    return red, green


def move_car(partition, x, y, yaw):
    request = (f'name:"uamc" position{{x:{x:.4f} y:{y:.4f} z:0.052}} '
               f'orientation{{z:{math.sin(yaw / 2):.6f} w:{math.cos(yaw / 2):.6f}}}')
    subprocess.run(
        ['gz', 'service', '-s', '/world/practice/set_pose', '--reqtype', 'gz.msgs.Pose',
         '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', request],
        env={**os.environ, 'GZ_PARTITION': partition}, check=True, capture_output=True, timeout=10)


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

    # The same writer the launch uses, only to know where the furniture stands.
    share = get_package_share_path('uamc_sim')
    manifest = json.loads((share / 'config/course_intermediate.json').read_text())
    data = get_package_share_path('uamc_course') / 'data'
    snapshot = course_world.export_snapshot(
        data / manifest['course']['graph'], data / manifest['course']['overlay'],
        Path(get_package_prefix('uamc_course'), 'lib/uamc_course/course_export'))
    with tempfile.TemporaryDirectory() as scratch:
        index = course_world.write_course_world(
            share / 'worlds/practice_base.sdf', Path(scratch) / 'w.sdf', snapshot, manifest,
            share / 'textures')

    result = {}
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
            PilImage.fromarray(probe.fresh_frame()).save(evidence / 'frame_spawn_bays.png')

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
                evidence / 'frame_stop_sign.png')
            result['passed'] = True
        finally:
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
