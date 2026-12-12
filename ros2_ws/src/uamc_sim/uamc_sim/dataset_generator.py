"""Gazebo dataset generator (Increment 3, T8c, D5; sim only).

Starts the Intermediate course scene (`practice_sim.launch.py course:=intermediate`, the light
scheduler off), then renders randomised frames of its signs and signal head and writes them with
labels (`dataset_writer`). Everything it labels comes from the same place the truth observer reads:
the course snapshot as the world writer drew it (`course_world.course_view_for`, which returns the
pose of every sign and head) and the car's true pose. There is no second sign list. The extra signs
below are the one addition and are labelled from the poses this script spawns them at.

Per session (one lighting draw, `dataset_session`): the sun's direction, colour and strength and a
fill light (standing in for ambient light) are set through Gazebo's `light_config`; each batch of frames
shows one lamp state set through `visual_config` (the scheduler's own `GzLamps`); each frame puts the
car at a random distance (0.5 to 2 m, a few farther), bearing and approach angle from a random sign
or the head, with `set_pose`; exposure, bloom and noise are applied to the saved frame
(`camera_effects`). Whole sessions go to train, val or hold-out.

All nine sign faces have artwork (the organiser's sheet, `sign_sheet`), but the Intermediate overlay places
only some of them (stop, roundabout, parking) and has no pedestrian or second vehicle (T11). Every sign type
the scene does not place is spawned as an extra sign standing outside the lane beside a real one, and
labelled from the pose it was spawned at.

Backdrops (T8d): `--grounds default,asphalt,slate` gives each session a ground in turn and `--skies all`
(or Poly Haven ids) a CC0 sky picture, drawn without repeats; Gazebo reads the sky once at start-up, so
the simulator is restarted whenever a session's ground or sky differs from the running one. The assets
come from `~/.cache/uamc` (fetched on first use) and their source and licence go into `sessions.json`.

    ROS_DOMAIN_ID=34 ros2 run uamc_sim generate_dataset OUT_DIR --sessions 6 --frames-per-session 40 \\
        --grounds asphalt,slate --skies all

Needs a sourced workspace, one free ROS domain (never 97) and a few GB of memory: one Gazebo.
"""
from argparse import ArgumentParser
import json
import math
import os
from pathlib import Path
import random
import signal
import subprocess
import time

import numpy as np
import cv2

from uamc_sim import backdrop, camera_effects, dataset_labels, dataset_session, sim_assets
from uamc_sim.dataset_writer import DatasetWriter

WORLD = 'practice'
CLASS_FILE_PACKAGE = 'uamc_perception'
BATCH_FRAMES = 12            # frames per lamp state
SETTLE_SIM_S = 0.35          # after set_pose, before an image is taken
LAMP_SETTLE_SIM_S = 1.0      # after a lamp change (S2: the render shows it within 0.8 s)
FAR_PROBABILITY = 0.1        # a view from 2 to 3.5 m, mostly too small to label: negatives
LIGHT_PROBABILITY = 0.25     # the share of frames aimed at the signal head
EXTRA_SIGN_OFFSET_M = 0.5    # extra signs stand this far outside the real one, away from the lane
EXTRA_SIGN_SPACING_M = 0.45  # and this far apart along the road from each other
NON_SIGN_CLASSES_FROM = 'traffic_light'   # the class list's sign names come before this line


def read_classes():
    from ament_index_python.packages import get_package_share_path
    text = (get_package_share_path(CLASS_FILE_PACKAGE) / 'config/uamc_classes.txt').read_text()
    return [line.strip() for line in text.splitlines() if line.strip() and not line.startswith('#')]


def sign_classes(classes):
    """The sign names at the head of the detector's class list (everything before `traffic_light`)."""
    if NON_SIGN_CLASSES_FROM not in classes:
        raise ValueError(f'The class list has no {NON_SIGN_CLASSES_FROM}: cannot tell the signs from the rest')
    return list(classes[:classes.index(NON_SIGN_CLASSES_FROM)])


def extra_signs(index, sign_types):
    """Signs of `sign_types` the scene does not place, one each, beside real signs (outside the lane,
    where the car never stands) and spread along the road so none hides another. Returns
    {id: sign dict} in the shape of `index['signs']`."""
    present = {sign['type'] for sign in index['signs'].values()}
    anchors = list(index['signs'].values())
    extras = {}
    for k, sign_type in enumerate(t for t in sign_types if t not in present):
        anchor = anchors[k % len(anchors)]
        along = EXTRA_SIGN_SPACING_M * (k // len(anchors))   # the first row stands level with its anchor
        # Signs stand on the left of travel (keep-left): further left is further from the lane.
        # (The index carries the snapshot's 'keep_left' / 'keep_right'; T8g found 'left' compared here, which
        # put every extra across the road.)
        side = -1.0 if index.get('traffic_side', 'keep_left') == 'keep_right' else 1.0
        yaw = anchor['yaw']
        extras[f'extra_{sign_type}'] = {
            'type': sign_type, 'extra': True, 'yaw': yaw,
            'x': anchor['x'] - math.sin(yaw) * EXTRA_SIGN_OFFSET_M * side + math.cos(yaw) * along,
            'y': anchor['y'] + math.cos(yaw) * EXTRA_SIGN_OFFSET_M * side + math.sin(yaw) * along}
    return extras


class Gazebo:
    """The simulator's service calls this generator needs (gz-transport python bindings)."""

    def __init__(self):
        from gz.transport13 import Node as GzNode
        self.node = GzNode()

    def _call(self, service, request, request_type, timeout_ms=3000):
        from gz.msgs10.boolean_pb2 import Boolean
        ok, reply = self.node.request(f'/world/{WORLD}/{service}', request, request_type, Boolean, timeout_ms)
        if not (ok and reply.data):
            raise RuntimeError(f'Gazebo service {service} failed')

    def spawn(self, sdf):
        from gz.msgs10.entity_factory_pb2 import EntityFactory
        request = EntityFactory()
        request.sdf = sdf
        self._call('create', request, EntityFactory)

    def set_light(self, name, direction, rgb, specular=0.0):
        from gz.msgs10.light_pb2 import Light
        request = Light()
        request.name = name
        request.type = Light.DIRECTIONAL
        request.pose.position.z = 10.0
        request.diffuse.r, request.diffuse.g, request.diffuse.b, request.diffuse.a = (*rgb, 1.0)
        request.specular.r = request.specular.g = request.specular.b = specular
        request.specular.a = 1.0
        request.direction.x, request.direction.y, request.direction.z = direction
        self._call('light_config', request, Light)


FILL_LIGHT_SDF = (
    '<sdf version="1.9"><light name="fill" type="directional"><pose>0 0 10 0 0 0</pose>'
    '<diffuse>0 0 0 1</diffuse><specular>0 0 0 1</specular><direction>0.3 -0.2 -0.9</direction>'
    '<cast_shadows>false</cast_shadows></light></sdf>')


def apply_environment(gazebo, env: dataset_session.Environment):
    tint = env.sun_tint
    gazebo.set_light('sun', dataset_session.sun_direction(env.sun_azimuth_rad, env.sun_elevation_rad),
                     tuple(env.sun_intensity * c for c in tint), specular=0.1)
    # The fill light comes from a different, higher direction and is white: a stand-in for ambient.
    gazebo.set_light('fill', dataset_session.sun_direction(env.fill_azimuth_rad, 1.1),
                     (env.fill_intensity,) * 3)


def build_rig_class():
    """The ROS node, built lazily so the pure parts of this module import without rclpy."""
    import rclpy
    import tf2_ros
    from geometry_msgs.msg import PoseStamped
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import CameraInfo, Image

    class Rig(Node):
        def __init__(self):
            super().__init__('dataset_generator', parameter_overrides=[
                rclpy.parameter.Parameter('use_sim_time', value=False)])
            self.clock = 0.0
            self.pose = None
            self.info = None
            self.image = None
            self.frames = 0
            self.buffer = tf2_ros.Buffer()
            self.listener = tf2_ros.TransformListener(self.buffer, self)
            self.create_subscription(Clock, '/clock', lambda m: setattr(
                self, 'clock', m.clock.sec + m.clock.nanosec * 1e-9), qos_profile_sensor_data)
            self.create_subscription(PoseStamped, '/sim/truth', lambda m: setattr(self, 'pose', m), 10)
            self.create_subscription(CameraInfo, '/camera/camera_info',
                                     lambda m: setattr(self, 'info', m), qos_profile_sensor_data)
            self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)

        def reset(self):
            """Forget the previous simulator's state before another one starts."""
            self.clock = 0.0
            self.pose = None
            self.info = None
            self.image = None
            self.frames = 0
            self.buffer.clear()      # a new simulator's clock starts again at zero

        def on_image(self, message):
            self.frames += 1
            self.image = message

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
                rclpy.spin_once(self, timeout_sec=0.02)

        def fresh_image(self, after_sim_s):
            """The first camera frame stamped at or after `after_sim_s` (sim time)."""
            self.image = None
            end = time.monotonic() + 20
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.02)
                if self.image is not None:
                    stamp = self.image.header.stamp.sec + self.image.header.stamp.nanosec * 1e-9
                    if stamp >= after_sim_s:
                        return self.image
                    self.image = None
            raise RuntimeError('No fresh camera frame')

    return Rig


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def image_to_bgr(message):
    data = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.width, -1)
    if message.encoding == 'rgb8':
        return cv2.cvtColor(data, cv2.COLOR_RGB2BGR)
    if message.encoding == 'bgr8':
        return data.copy()
    raise RuntimeError(f'Unexpected camera encoding {message.encoding}')


def pick_target(rng, index):
    """(kind, thing, view config) for one frame: the head a quarter of the time, otherwise a sign
    of a randomly chosen type (so each type is seen equally often), occasionally from far away."""
    far = rng.random() < FAR_PROBABILITY
    config = dataset_labels.ViewConfig(min_distance_m=2.0, max_distance_m=3.5) if far \
        else dataset_labels.ViewConfig()
    if index['signals'] and rng.random() < LIGHT_PROBABILITY:
        return 'light', rng.choice(list(index['signals'].values())), config
    types = sorted({s['type'] for s in index['signs'].values()})
    kind = rng.choice(types)
    return 'sign', rng.choice([s for s in index['signs'].values() if s['type'] == kind]), config


def stop_process(process, seconds=40):
    if process is not None and process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(seconds)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def parse_skies(text):
    """`--skies`: none, all, or comma-separated Poly Haven ids."""
    if text == 'none':
        return []
    if text == 'all':
        return list(sim_assets.SKIES)
    return [name for name in text.split(',') if name]


def parse_grounds(text):
    grounds = [name for name in text.split(',') if name]
    for name in grounds:
        backdrop.ground_spec(name)       # refuses an unknown name before anything starts
    if not grounds:
        raise ValueError('--grounds needs at least one ground')
    return grounds


def asset_keys(grounds, skies):
    keys = [f'hdri/{sky}' for sky in skies if sky]
    keys += [f'ground/{backdrop.GROUNDS[name].texture_id}' for name in grounds if name != backdrop.DEFAULT_GROUND]
    return keys


def launch_sim(log, ground, sky):
    """The course scene as its own process group, with this session's ground and sky."""
    arguments = ['ros2', 'launch', 'uamc_sim', 'practice_sim.launch.py', 'course:=intermediate',
                 'obstacle:=absent', 'light_scheduler:=false', 'headless_rendering:=true',
                 f'ground:={ground}']
    if sky:
        arguments.append(f'sky:={sky}')
    handle = log.open('a')
    handle.write(f'\n==== simulator start: ground={ground} sky={sky or "none"} ====\n')
    handle.flush()
    return subprocess.Popen(arguments, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True)


def main(argv=None):
    parser = ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('output', type=Path, help='dataset directory (created; not committed)')
    parser.add_argument('--sessions', type=int, default=6, help='at least 3: whole sessions go to one split')
    parser.add_argument('--frames-per-session', type=int, default=48)
    parser.add_argument('--seed', type=int, default=1)
    parser.add_argument('--grounds', default=backdrop.DEFAULT_GROUND,
                        help=f'comma-separated, used in turn: {", ".join(backdrop.GROUND_NAMES)} (default: default)')
    parser.add_argument('--skies', default='none',
                        help='none (default), all, or comma-separated Poly Haven HDRI ids; one per session, '
                             'drawn without repeats; each needs a simulator restart')
    parser.add_argument('--evidence', type=Path, default=None, help='where to keep the simulator log')
    args = parser.parse_args(argv)
    domain = os.environ.get('ROS_DOMAIN_ID', '')
    if not domain or domain == '97':
        raise SystemExit('Set ROS_DOMAIN_ID to an unused simulation domain (never 97, replay only)')
    os.environ.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    splits = dataset_session.assign_splits(args.sessions)
    grounds = parse_grounds(args.grounds)
    skies = parse_skies(args.skies)
    plan_rng = random.Random(args.seed * 7919)
    backdrops = dataset_session.draw_backdrops(plan_rng, args.sessions, grounds, skies)
    cache = sim_assets.Cache()
    for ground in set(grounds) - {backdrop.DEFAULT_GROUND}:
        cache.ensure_texture(backdrop.GROUNDS[ground].texture_id)   # fetch before anything starts
    for sky in set(skies):
        cache.ensure_hdri(sky)
    classes = read_classes()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    log = (args.evidence or out) / 'simulator.log'
    log.parent.mkdir(parents=True, exist_ok=True)
    log.write_text('')

    import rclpy
    from uamc_sim import course_world
    from uamc_sim.gz_pose import GzPose
    from uamc_sim.light_scheduler import GzLamps
    from ament_index_python.packages import get_package_share_path
    scene_index = course_world.course_view_for('intermediate')[0]['index']
    textures = get_package_share_path('uamc_sim') / 'textures'

    rclpy.init()
    rig = build_rig_class()()
    sim = None
    running = None            # the (ground, sky) of the running simulator

    def bring_up(ground, sky):
        """Start the simulator for this backdrop; returns (gazebo, move, lamps, index, extras)."""
        nonlocal sim, running
        stop_process(sim)
        rig.reset()
        sim = launch_sim(log, ground, sky)
        running = (ground, sky)
        rig.spin_until(lambda: rig.pose is not None and rig.clock > 0.5 and rig.info is not None
                       and rig.frames > 5, 240, 'the simulator, its camera and the truth pose')
        os.environ.setdefault('GZ_PARTITION', f'uamc_practice_{domain}')
        gazebo = Gazebo()
        move = GzPose(WORLD)
        lamps = GzLamps(WORLD, scene_index['signals'])
        rig.spin_until(lambda: lamps.resolve(), 60, 'the lamp entities')
        extras = extra_signs(scene_index, sign_classes(classes))
        for name, sign in extras.items():
            gazebo.spawn(course_world.sign_model_sdf(name, sign['type'], sign['x'], sign['y'], sign['yaw'],
                                                     textures))
        gazebo.spawn(FILL_LIGHT_SDF)
        return gazebo, move, lamps, {**scene_index, 'signs': {**scene_index['signs'], **extras}}, extras

    try:
        writer = camera = None
        sessions = {}
        counts = {}
        all_extras = {}
        for number, split in enumerate(splits):
            session = f's{number:02d}'
            ground, sky = backdrops[number]
            if running != (ground, sky):
                gazebo, move, lamps, index, all_extras = bring_up(ground, sky)
            if camera is None:
                transform = rig.buffer.lookup_transform('camera_optical_frame', 'base_link', rclpy.time.Time())
                q, t = transform.transform.rotation, transform.transform.translation
                rotation = np.array([
                    [1 - 2 * (q.y ** 2 + q.z ** 2), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w)],
                    [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x ** 2 + q.z ** 2), 2 * (q.y * q.z - q.x * q.w)],
                    [2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w), 1 - 2 * (q.x ** 2 + q.y ** 2)]])
                camera = dataset_labels.CameraView.from_transform(
                    rig.info.k, rig.info.width, rig.info.height, rotation, (t.x, t.y, t.z))
                writer = DatasetWriter(out, classes, rig.info.width, rig.info.height)
            rng = random.Random(args.seed * 100003 + number)
            effects_rng = np.random.default_rng(args.seed * 100003 + number)
            env = dataset_session.draw_environment(rng)
            apply_environment(gazebo, env)
            batches = max(1, math.ceil(args.frames_per_session / BATCH_FRAMES))
            plan = dataset_session.lamp_state_plan(rng, batches)
            kept = 0
            rejected = 0
            for lamp_state in plan:
                for signal_id in index['signals']:
                    if not lamps.show(signal_id, lamp_state):
                        raise RuntimeError('Could not set the lamps')
                rig.spin_sim(LAMP_SETTLE_SIM_S)
                for _ in range(BATCH_FRAMES):
                    if kept >= args.frames_per_session:
                        break
                    kind, thing, config = pick_target(rng, index)
                    view = dataset_labels.sample_view(rng, thing, config)
                    x, y, yaw = view.pose
                    move(x, y, yaw)
                    rig.spin_sim(SETTLE_SIM_S)
                    pose_time = rig.clock
                    message = rig.fresh_image(pose_time)
                    truth = rig.pose.pose
                    actual = (truth.position.x, truth.position.y, yaw_of(truth.orientation))
                    if math.hypot(actual[0] - x, actual[1] - y) > 0.03 or \
                            abs(math.remainder(actual[2] - yaw, 2 * math.pi)) > 0.03:
                        rejected += 1   # the car had not settled where it was put
                        continue
                    labels = dataset_labels.label_frame(index, camera, actual, lamp_state=lamp_state)
                    if not labels and view.distance_m < 2.0:
                        rejected += 1   # a near view that sees nothing: not a useful negative
                        continue
                    effects = camera_effects.Effects(
                        exposure_ev=env.exposure_ev + float(effects_rng.uniform(-0.15, 0.15)),
                        bloom=env.bloom, noise_sigma=env.noise_sigma)
                    image = camera_effects.apply_effects(image_to_bgr(message), effects, effects_rng)
                    frame = f'{session}_{kept:05d}'
                    writer.add_frame(split, session, frame, image, labels,
                                     view_distance_m=view.distance_m)
                    for label in labels:
                        counts.setdefault(split, {}).setdefault(label.class_name, 0)
                        counts[split][label.class_name] += 1
                    kept += 1
            sessions[session] = {
                'split': split, 'seed': args.seed * 100003 + number, 'frames': kept,
                'rejected_frames': rejected, 'environment': env.to_json(), 'lamp_plan': plan,
                'ground': ground, 'sky': sky,
                'camera_effects': 'exposure, bloom and noise applied to the saved frame (camera_effects)',
                'ambient_note': 'scene ambient is fixed in the world file; the fill light stands in for it',
                'sky_note': 'the sky is a background picture only; it does not light the scene'}
            print(f'session {session} ({split}, ground {ground}, sky {sky or "none"}): {kept} frames, '
                  f'{rejected} rejected', flush=True)
        writer.finish(camera.to_json(), {
            'generator': 'uamc_sim.dataset_generator (T8c, T8d)', 'scene': 'intermediate',
            'extra_signs': {name: {k: v for k, v in sign.items() if k != 'extra'}
                            for name, sign in all_extras.items()},
            'assets': cache.provenance(asset_keys(grounds, skies)),
            'sessions': sessions})
        print(json.dumps({'objects_per_split': counts}, indent=1))
    finally:
        stop_process(sim)
        rig.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
