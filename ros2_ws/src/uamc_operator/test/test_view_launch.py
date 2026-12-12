"""Start the installed operator view headless (Qt offscreen) on a course session and an old
scene, feed it the Increment 3 topics, and check what it subscribed to, what it says and what it
drew. Needs the built workspace; uses ROS domain 80 (pinned in CMakeLists.txt)."""
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import time

from ament_index_python.packages import get_package_prefix, get_package_share_path
from geometry_msgs.msg import PoseStamped, TransformStamped
import numpy as np
from PIL import Image
import pytest
import rclpy
from tf2_ros import TransformBroadcaster
from uamc_sim.practice_scene import practice_scene
from uamc_interfaces.msg import (
    DecisionRecord, HandlerProposal, LandmarkEvent, ObservationMeta, RouteProgress,
    SignalObservation, SignalState, TaskState)

DATA = Path(__file__).resolve().parent / 'data'
# The ROS domain the isolated runner picked for this run (80 when the file is run by hand).
DOMAIN = os.environ.get('ROS_DOMAIN_ID') or '80'
VIEW = Path(get_package_prefix('uamc_operator')) / 'lib/uamc_operator/practice_view'
SCREENSHOTS = os.environ.get('UAMC_OPERATOR_SCREENSHOT_DIR')

# The route is amber at 60 % over the dark road; the map pose is a dashed magenta outline.
AMBER = (165, 131, 61)
MAP_POSE = (176, 40, 154)
RED_LAMP = (217, 54, 54)


def course_settings():
    scene = practice_scene('qualification')
    scene.update(segments=[], obstacles={'absent': None}, course={
        'name': 'intermediate', 'traffic_side': 'keep_left', 'start': {'start': 'start_route'},
        'route': {'via': ['318', '333'], 'to': '227'}})
    return {'environment': 'Simulation', 'task': 'obstacle_stop', 'session_id': 'o1',
            'backend_session_id': 'b1', 'scene': scene, 'obstacle': 'absent',
            'profile': {}, 'course_view': 'course_view.json'}


LEGACY = Path(__file__).resolve().parents[2] / 'uamc_sim/test/data'
PAINT = (245, 244, 236)


def old_settings():
    """An archived Qualification session: its scene block holds the lane segments, and it has no
    course view file."""
    scene = json.loads((LEGACY / 'legacy_qualification_scene.json').read_text())
    return {'environment': 'Simulation', 'task': 'obstacle_stop', 'session_id': 'o1',
            'backend_session_id': 'b1', 'scene': scene, 'obstacle': 'in_path', 'profile': {}}


def transform(stamp, parent, child, x, y, yaw):
    message = TransformStamped()
    message.header.stamp, message.header.frame_id, message.child_frame_id = stamp, parent, child
    message.transform.translation.x, message.transform.translation.y = x, y
    message.transform.rotation.z, message.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return message


def feed(node, publishers, with_map=True):
    """One round of the Increment 3 topics: a car on the route, a red light, a stop line crossed.
    The matcher's pose comes from the `map` frame: map -> odom (the matcher) and odom -> base_link
    (the odometry), here with the car at the route's start and an odometry frame 5 m west of it."""
    stamp = node.get_clock().now().to_msg()
    if with_map:
        node.broadcaster.sendTransform([
            transform(stamp, 'map', 'odom', 15.29 - 5.0, 1.54, 1.597),
            transform(stamp, 'odom', 'base_link', 0.0, 0.0, 0.0)])
    truth = PoseStamped()
    truth.header.stamp = stamp
    truth.pose.position.x, truth.pose.position.y = 15.29, 2.0
    truth.pose.orientation.z, truth.pose.orientation.w = 0.7195, 0.6945  # about 1.6 rad
    publishers['/sim/truth'].publish(truth)

    task = TaskState()
    task.header.stamp = stamp
    task.task_id, task.handler, task.phase = 'obstacle_stop', 'stop_line', 'APPROACH'
    task.state, task.hold, task.epoch = TaskState.STATE_HOLD, True, 7
    task.reason = 'red light at sl_junction_south'
    publishers['/mission/task_state'].publish(task)

    decision = DecisionRecord()
    decision.header.stamp = stamp
    decision.speed_capped, decision.speed_cap_mps, decision.cap_owner = True, 0.25, 'roundabout'
    decision.hold, decision.hold_owner, decision.path_owner = True, 'stop_line', 'lane'
    decision.reason = 'hold wins'
    decision.proposals = [HandlerProposal(handler_id='stop_line', hold=True)]
    publishers['/mission/decision_record'].publish(decision)

    progress = RouteProgress()
    progress.header.stamp = stamp
    progress.route_id, progress.edge_id, progress.status = 'r1', '1073', RouteProgress.LOCALISED
    progress.s_m, progress.route_s_m = 0.32, 4.5
    progress.snaps_accepted, progress.snaps_rejected = 3, 1
    progress.correction_stamp = stamp
    progress.correction_landmark_id, progress.correction_age_s = 'sl_junction_south', 1.2
    publishers['/localization/route_progress'].publish(progress)

    signals = SignalObservation()
    signals.header.stamp = stamp
    signals.meta.source, signals.meta.source_id = ObservationMeta.SOURCE_TRUTH, 'truth_observer'
    signals.meta.valid = True
    signals.signals = [SignalState(movement_id='tl_junction_to_50', signal_id='tl_junction',
                                   state=SignalState.RED, state_since=stamp)]
    publishers['/perception/signals'].publish(signals)

    landmark = LandmarkEvent()
    landmark.header.stamp = stamp
    landmark.landmark_id, landmark.kind = 'sl_junction_south', LandmarkEvent.KIND_STOP_LINE
    landmark.event = LandmarkEvent.EVENT_CROSSED
    landmark.meta.source = ObservationMeta.SOURCE_TRUTH
    publishers['/perception/landmarks'].publish(landmark)


TYPES = {
    '/sim/truth': PoseStamped, '/mission/task_state': TaskState,
    '/mission/decision_record': DecisionRecord, '/localization/route_progress': RouteProgress,
    '/perception/signals': SignalObservation, '/perception/landmarks': LandmarkEvent,
}


def run_view(tmp_path, settings, name, publish=True, replay=False, with_map=True, view='intermediate'):
    session = tmp_path / name / 'session.json'
    session.parent.mkdir()
    session.write_text(json.dumps(settings))
    shutil.copy(DATA / f'course_view_{view}.json', session.parent / 'course_view.json')
    png = (Path(SCREENSHOTS) if SCREENSHOTS else session.parent) / f'{name}.png'
    png.parent.mkdir(parents=True, exist_ok=True)
    environment = {**os.environ, 'QT_QPA_PLATFORM': 'offscreen', 'ROS_DOMAIN_ID': DOMAIN,
                   'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'}
    command = [str(VIEW), '--ros-args', '-p', f'settings_path:={session}',
               '-p', f'screenshot_path:={png}', '-p', 'screenshot_after_s:=3.0']
    if replay:
        command += ['-p', 'replay:=true']
    os.environ.update(ROS_DOMAIN_ID=DOMAIN, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    rclpy.init()
    node = rclpy.create_node('operator_view_test')
    node.broadcaster = TransformBroadcaster(node)
    publishers = {topic: node.create_publisher(kind, topic, 10) for topic, kind in TYPES.items()}
    process = subprocess.Popen(command, env=environment)
    subscribed = set()
    try:
        deadline = time.monotonic() + 20.0
        while process.poll() is None and time.monotonic() < deadline:
            subscribed |= {t for t, p in publishers.items() if p.get_subscription_count() > 0}
            if publish:
                feed(node, publishers, with_map)
            rclpy.spin_once(node, timeout_sec=0.05)
        assert process.poll() == 0, 'the view did not close itself after its screenshot'
    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(10)
        node.destroy_node()
        rclpy.shutdown()
    texts = json.loads(Path(str(png) + '.json').read_text())
    return png, texts, subscribed


def count(image, colour, tolerance=40):
    pixels = np.asarray(Image.open(image).convert('RGB')).astype(int)
    return int((np.abs(pixels - np.array(colour)).sum(axis=2) < tolerance).sum())


def test_course_session_subscribes_draws_and_reports(tmp_path):
    png, texts, subscribed = run_view(tmp_path, course_settings(), 'course')
    # It listens to every Increment 3 topic it shows.
    assert subscribed == set(TYPES)
    assert texts['course_session'] is True and texts['course_drawn'] is True

    assert 'handler stop_line' in texts['task'] and 'epoch 7' in texts['task']
    assert 'Reason: red light at sl_junction_south' in texts['task']
    assert 'Speed cap 0.25 m/s from roundabout' in texts['decision']
    assert 'Hold yes, stop_line' in texts['decision'] and 'Path owner lane' in texts['decision']
    assert 'localised' in texts['progress'] and 'snaps 3 accepted, 1 rejected' in texts['progress']
    assert 'Signals from truth (truth_observer)' in texts['signals']
    assert 'tl_junction_to_50 (tl_junction): red' in texts['signals']
    assert 'sl_junction_south (stop line)' in texts['landmarks']

    size = Image.open(png).size
    assert size[0] >= 900 and size[1] >= 700
    # The planned route, the matcher's pose (dashed outline) and the red head are on the picture.
    assert count(png, AMBER, 30) > 200
    assert texts['map_pose_drawn'] is True and count(png, MAP_POSE) > 20
    assert count(png, RED_LAMP) > 8


def test_the_matcher_pose_is_not_drawn_without_a_map_transform(tmp_path):
    # The matcher reports itself localised, but nothing says where `map` puts base_link: the
    # operator draws no pose of its own from the route position.
    png, texts, _ = run_view(tmp_path, course_settings(), 'course-no-map', with_map=False)
    assert 'localised' in texts['progress']
    assert texts['map_pose_drawn'] is False and count(png, MAP_POSE, 12) < 5  # text fringes are near, not equal
    assert count(png, AMBER, 30) > 200


def test_course_session_without_the_new_topics_says_no_data(tmp_path):
    png, texts, subscribed = run_view(
        tmp_path, course_settings(), 'course-replay-old', publish=False, replay=True)
    assert 'Task: no data' == texts['task']
    assert 'Decision: no data' == texts['decision']
    assert 'Route progress: no data' == texts['progress']
    assert 'Signals: no data' == texts['signals']
    assert texts['landmarks'] == 'Landmark passes: none yet'
    # The course is still drawn (from the recording's own course view); only the car is missing.
    assert texts['course_drawn'] is True
    assert texts['map_pose_drawn'] is False and count(png, AMBER, 30) > 200


def test_course_session_with_no_course_view_file_still_runs(tmp_path):
    settings = course_settings()
    settings['course_view'] = 'not_there.json'
    png, texts, _ = run_view(tmp_path, settings, 'course-no-view', publish=False)
    assert texts['course_drawn'] is False and texts['task'] == 'Task: no data'
    assert png.stat().st_size > 1000


def practice_settings(name, task, obstacle):
    return {'environment': 'Simulation', 'task': task, 'session_id': 'o1', 'backend_session_id': 'b1',
            'scene': practice_scene(name), 'obstacle': obstacle, 'profile': {},
            'course_view': 'course_view.json'}


@pytest.mark.parametrize(('name', 'task', 'obstacle'), [
    ('qualification', 'obstacle_stop', 'in_path'), ('basic', 'basic_heat', 'blocked')])
def test_a_practice_session_draws_its_course_from_the_course_view_it_recorded(tmp_path, name, task, obstacle):
    png, texts, subscribed = run_view(
        tmp_path, practice_settings(name, task, obstacle), f'{name}-view', view=name)
    # Not a course session: no task panels, no matcher, only the truth pose is subscribed, but the lane
    # (its paint) and, for Basic, the stop line and finish line are drawn from the recorded course.
    assert texts['course_session'] is False and texts['course_drawn'] is True
    assert not {'task', 'decision', 'progress', 'signals', 'landmarks'} & set(texts)
    assert subscribed == {'/sim/truth'}
    assert count(png, PAINT, 30) > 200
    assert Image.open(png).size[1] == 700
    if name == 'basic':
        assert count(png, (185, 35, 199), 40) > 20  # the finish line


def test_an_archived_scene_without_a_course_view_is_drawn_from_its_lane_segments(tmp_path):
    png, texts, subscribed = run_view(tmp_path, old_settings(), 'archived')
    assert texts['course_session'] is False and texts['course_drawn'] is True
    assert not {'task', 'decision', 'progress', 'signals', 'landmarks'} & set(texts)
    assert subscribed == {'/sim/truth'}
    assert count(png, PAINT, 30) > 200
    assert Image.open(png).size[1] == 700
