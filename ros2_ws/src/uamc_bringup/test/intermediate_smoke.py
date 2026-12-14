#!/usr/bin/env python3
"""Drive one Intermediate simulation run (T12) through the normal mission and authority."""
from collections import deque
import json
import math
import os
import signal

from geometry_msgs.msg import PoseStamped
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from uamc_bringup.crosswalk_events import near_edge
from uamc_interfaces.msg import (BayObservation, BayState, DecisionRecord, LandmarkEvent,
                                 ObservationMeta, RouteProgress, SignalState, ZoneState)

from practice_smoke import child_pid, stop_from_other_client
from signal_smoke import SignalProbe, run_smoke, seconds

CASES = ('nominal', 'crosswalk', 'red_green', 'bypass_blocked', 'lane_dropout', 'kerb_pedestrian')
# The hold each case shows, by the mission phase it holds in (none for nominal).
HOLD_PHASE = {'kerb_pedestrian': 'waiting_crosswalk', 'crosswalk': 'waiting_crosswalk', 'red_green': 'waiting_signal', 'bypass_blocked': 'wait_bypass'}
# How long the hold may take to begin: the obstruction lies about two thirds along the route.
HOLD_WAIT_S = {'bypass_blocked': 400}


class IntermediateProbe(SignalProbe):
    task = 'intermediate'

    def __init__(self):
        super().__init__()
        # (sim seconds, reference_source, reason) of every decision record (B8).
        self.records = []
        self.create_subscription(DecisionRecord, '/mission/decision_record', self.on_record, 50)

        self.landmarks = []
        self.scan_samples = deque(maxlen=25)
        self.bay_samples = []
        self.zone_samples = []
        self.green_samples = []
        self.motion_samples = []
        self.phases = []
        self.localization_faults = set()
        self.truth_pose = None
        self.transforms = Buffer()
        self.transform_listener = TransformListener(self.transforms, self)
        self.create_subscription(LandmarkEvent, '/perception/landmarks', self.landmarks.append, 20)
        self.create_subscription(LaserScan, '/scan', self.scan_samples.append, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/sim/truth', lambda m: self.observe('truth_pose', m), 10)
        self.create_subscription(BayObservation, '/perception/bays', self.on_bays, 10)

    @staticmethod
    def envelope(message, source):
        return (message and message.meta.valid and message.meta.source == source
                and message.meta.source_id == 'observation_node')

    def observe(self, attribute, value):
        super().observe(attribute, value)
        if attribute == 'motion':
            self.motion_samples.append((seconds(value.header.stamp), value.valid, value.speed_mps))
        if attribute == 'mission' and value.identity.run_id:
            if not self.phases or self.phases[-1][1] != value.phase:
                self.phases.append((seconds(value.header.stamp), value.phase, value.reason))
        if attribute == 'progress' and value.status in (RouteProgress.DEAD_RECKONING, RouteProgress.LOST):
            self.localization_faults.add(value.status)
        if attribute == 'zones' and self.envelope(value, ObservationMeta.SOURCE_FUSED) and len(value.meta.inputs) == 2:
            self.zone_samples.extend((zone.zone_id, zone.occupancy, zone.coverage,
                                      seconds(value.header.stamp), seconds(value.meta.inputs[-1].stamp))
                                     for zone in value.zones if zone.occupancy != ZoneState.UNKNOWN)
        if attribute == 'signals' and self.envelope(value, ObservationMeta.SOURCE_CAMERA):
            self.green_samples.extend((item.signal_id, seconds(value.header.stamp))
                                      for item in value.signals if item.state == SignalState.GREEN and item.signal_id)

    def on_bays(self, message):
        self.bays = message
        if (self.envelope(message, ObservationMeta.SOURCE_LIDAR) and len(message.meta.inputs) == 1
                and message.meta.inputs[0].stamp == message.header.stamp):
            self.bay_samples.extend((bay.bay_id, bay.occupancy, bay.coverage, seconds(message.header.stamp))
                                    for bay in message.bays)

    def verify_truth_off_graph(self, settings):
        topics = {'/perception/landmarks': 'LandmarkEvent', '/perception/signals': 'SignalObservation',
                  '/perception/zones': 'ZoneObservation', '/perception/bays': 'BayObservation',
                  '/perception/signs': 'SignObservation', '/perception/objects': 'ObjectObservation'}
        expected = {topic: ('observation_node', 'uamc_interfaces/msg/' + kind)
                    for topic, kind in topics.items()}
        expected.update({'/perception/detections': ('object_detector', 'vision_msgs/msg/Detection2DArray'),
                         '/sim/route_truth': ('route_truth', 'uamc_interfaces/msg/RouteProgress'),
                         '/sim/signal_truth': ('sim_light_scheduler', 'uamc_interfaces/msg/SignalObservation')})
        nodes = self.get_node_names()
        if settings.get('oracle') or 'truth_observer' in nodes:
            raise RuntimeError('Truth or oracle observation found in truth-off graph')
        providers = dict.fromkeys(('route_landmarks', 'signal_state', 'conflict_occupancy',
                                   'bay_occupancy'), 'observation_node')
        if settings['capability_providers'] != dict(providers, camera_frames='camera'):
            raise RuntimeError('Unexpected truth-off provider descriptors')
        for topic, (name, kind) in expected.items():
            endpoints = {(e.node_name, e.node_namespace, e.topic_type)
                         for e in self.get_publishers_info_by_topic(topic)}
            if endpoints != {(name, '/', kind)} or self.count_publishers(topic) != 1:
                raise RuntimeError(f'{topic}: unexpected publisher endpoints {endpoints}')
        for topic in ('/sim/truth_signs', '/sim/truth_signals', '/sim/truth_landmarks'):
            if self.count_publishers(topic):
                raise RuntimeError(f'{topic}: unexpected truth publisher')
        return expected

    def scan_contact(self, stamp, doll):
        scan = next((m for m in reversed(self.scan_samples) if m.header.stamp == stamp), None)
        if scan is None:
            return None
        try:
            tf = self.transforms.lookup_transform('map', scan.header.frame_id, Time.from_msg(stamp)).transform
        except TransformException:
            return None
        yaw = yaw_of(tf.rotation)
        x, y, doll_yaw = doll['pose']
        length, width, *_ = doll['size_m']
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r) or not scan.range_min <= r <= scan.range_max:
                continue
            angle = scan.angle_min + i * scan.angle_increment + yaw
            hit_x, hit_y = tf.translation.x + r * math.cos(angle), tf.translation.y + r * math.sin(angle)
            dx, dy = hit_x - x, hit_y - y
            if (abs(dx * math.cos(doll_yaw) + dy * math.sin(doll_yaw)) <= length / 2 + .02
                    and abs(-dx * math.sin(doll_yaw) + dy * math.cos(doll_yaw)) <= width / 2 + .02):
                return hit_x, hit_y
        return None

    def on_record(self, message):
        if self.clock is not None:
            self.records.append((self.now_s(), message.reference_source, message.reason))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def kerb_hold(probe, settings, settings_path, trace):
    view = json.loads(settings_path.with_name(settings['course_view']).read_text())
    manifest = view['scene_manifest']
    doll, = manifest['pedestrians']
    crossing = manifest['intermediate']['crosswalk']
    line = near_edge(view['index']['crosswalks'][crossing])
    zone_id = next(cw['zone'] for cw in view['snapshot']['crosswalks'] if cw['id'] == crossing)
    polygon = next(z['polygon'] for z in view['snapshot']['zones'] if z['id'] == zone_id)
    xmin, xmax = min(p[0] for p in polygon), max(p[0] for p in polygon)
    ymin, ymax = min(p[1] for p in polygon), max(p[1] for p in polygon)

    def contact():
        msg = probe.zones
        if not (probe.envelope(msg, ObservationMeta.SOURCE_FUSED) and len(msg.meta.inputs) == 2
                and any(z.zone_id == zone_id and z.occupancy == ZoneState.OCCUPIED for z in msg.zones)):
            return None
        scan_stamp = msg.meta.inputs[-1].stamp
        hit = probe.scan_contact(scan_stamp, doll)
        if hit and xmin <= hit[0] <= xmax and ymin <= hit[1] <= ymax:
            return {'zone_id': zone_id, 'zone_stamp_s': seconds(msg.header.stamp),
                    'scan_stamp_s': seconds(scan_stamp), 'contact_map_m': hit}
        return None

    probe.await_condition(lambda: probe.held() and probe.truth_pose and contact(), 60,
                          'measured kerb hold with matching LiDAR contact')
    started = probe.now_s()
    evidence = contact()
    profile = settings['profile']

    def short_of_line():
        pose = probe.truth_pose.pose
        yaw = yaw_of(pose.orientation)
        c, s = math.cos(line['yaw']), math.sin(line['yaw'])
        position = (pose.position.x - line['x']) * c + (pose.position.y - line['y']) * s
        heading = yaw - line['yaw']
        front = max(profile['footprint_front'] * math.cos(heading),
                    -profile['footprint_rear'] * math.cos(heading))
        return -position - front - profile['footprint_half_width'] * abs(math.sin(heading))

    margins = [short_of_line()]

    def maintained_hold():
        if not probe.held():
            raise RuntimeError('Kerb hold lost measured standstill before operator Stop')
        margins.append(short_of_line())
        return probe.now_s() >= started + 1.0

    probe.await_condition(maintained_hold, 15, 'sustained kerb hold')
    speeds = [(stamp, speed) for stamp, valid, speed in probe.motion_samples
              if started <= stamp <= probe.now_s() and valid]
    if not speeds or min(margins) <= 0 or any(abs(speed) > probe.standstill_speed for _, speed in speeds):
        raise RuntimeError('Kerb probe did not remain at measured standstill short of the crosswalk')
    trace.update(evidence, hold_start_s=started, hold_end_s=probe.now_s(),
                 standstill_samples=speeds, min_line_margin_m=min(margins), refusal_reason=probe.mission.reason)
    stop_from_other_client(probe)


def verify_nominal_evidence(probe, settings, settings_path, trace):
    if probe.localization_faults:
        raise RuntimeError(f'Route localization degraded: {probe.localization_faults}')
    view = json.loads(settings_path.with_name(settings['course_view']).read_text())
    bay_id = view['scene_manifest']['parking']['bay']
    phases = {phase: stamp for stamp, phase, _ in probe.phases}
    required = {'positioning', 'reversing_into_bay', 'parked'}
    if not required <= phases.keys() or not probe.green_samples:
        raise RuntimeError('Missing successful camera signal or parking transitions')
    stop_since = None
    dwell_end = None
    for stamp, valid, speed in probe.motion_samples:
        if not phases['positioning'] <= stamp < phases['reversing_into_bay']:
            continue
        if not valid or abs(speed) > probe.standstill_speed:
            stop_since = dwell_end = None
        elif stop_since is None:
            stop_since = stamp
        elif stamp - stop_since >= settings['limits']['standstill_dwell_s']:
            dwell_end = stop_since + settings['limits']['standstill_dwell_s']
    rear_free = [stamp for name, state, coverage, stamp in probe.bay_samples
                 if dwell_end is not None and name == bay_id and state == BayState.FREE and coverage == 1.0
                 and dwell_end <= stamp <= phases['reversing_into_bay']
                 and phases['reversing_into_bay'] - stamp <= settings['limits']['sensor_timeout_s']]
    if not rear_free:
        raise RuntimeError('No fresh assigned-bay LiDAR Free after measured positioning dwell')
    clear_zones = {name for name, state, coverage, *_ in probe.zone_samples
                   if state == ZoneState.CLEAR and coverage == 1.0}
    required_zones = {'z_cw_junction_south', 'z_cw_east_road', 'z_rb1_ring',
                      'z_junction_north_exit', 'z_bottom_road_conflict'}
    if not required_zones <= clear_zones:
        raise RuntimeError(f'Missing LiDAR-certified clear zones: {required_zones - clear_zones}')
    trace.update(phase_transitions=probe.phases, green_samples=probe.green_samples,
                 clear_zones=sorted(clear_zones), parking_dwell_end_s=dwell_end,
                 assigned_bay=bay_id, assigned_bay_free_stamp_s=max(rear_free))


def trial(probe, case, destination, trace):
    probe.await_condition(lambda: probe.authority and probe.clock and probe.control.service_is_ready()
                          and probe.drive.server_is_ready(), 45, 'controls and clock')
    probe.await_condition(lambda: probe.authority.ready, 60, 'intermediate Ready')
    settings_path, = destination.glob('*/session.json')
    settings = json.loads(settings_path.read_text())
    if settings['task'] != 'intermediate' or settings['intermediate_case'] != case:
        raise RuntimeError('Observed session does not match intermediate scenario')
    truth_off = not settings['truth_observer']['enabled']
    if truth_off:
        trace['publisher_endpoints'] = probe.verify_truth_off_graph(settings)
    probe.standstill_speed = settings['limits']['standstill_speed_mps']
    trace.update(session_id=settings['session_id'], record=str(settings_path.parent))
    arm = probe.apply('arm')
    if not arm.accepted:
        raise RuntimeError(f'Arm rejected: {arm.reason}')
    probe.await_condition(lambda: probe.authority.armed and probe.progress is not None
                          and probe.progress.status == RouteProgress.LOCALISED, 15, 'localised route after Arm')
    if truth_off:
        def matching_snap():
            progress = probe.progress
            return progress.snaps_accepted > 0 and any(
                m.landmark_id == progress.correction_landmark_id and m.header.stamp == progress.correction_stamp
                and probe.envelope(m, ObservationMeta.SOURCE_CAMERA) for m in probe.landmarks)

        probe.await_condition(matching_snap, 5, 'matching CAM landmark stamp for accepted post-Arm snap')
        trace.update(snap_landmark_id=probe.progress.correction_landmark_id,
                     snap_stamp_s=seconds(probe.progress.correction_stamp),
                     snaps_accepted=probe.progress.snaps_accepted)
    trace.update(arm_id=arm.arm_id, start_s=probe.now_s())
    goal = probe.start(arm.arm_id)
    if not goal.accepted:
        raise RuntimeError('Intermediate Start rejected')
    if case == 'lane_dropout':
        # B8: freeze the lane camera's node on the road to the ring, then resume it.
        log = destination / 'launch.log'
        probe.await_condition(lambda: probe.progress.route_s_m >= 4.5, 120, 'route position 4.5 m')
        before = [r for r in probe.records if r[1] == 'lane_tracker']
        pid = child_pid(log, 'lane_perception')
        os.kill(pid, signal.SIGSTOP)
        stopped = probe.now_s()
        try:
            probe.wait_sim(3.0)
        finally:
            os.kill(pid, signal.SIGCONT)
        resumed = probe.now_s()
        probe.await_condition(
            lambda: any(r[0] > resumed and r[1] == 'lane_tracker' for r in probe.records),
            60, 'lane steering after the resume')
        during = [r for r in probe.records if stopped < r[0] < resumed]
        trace.update(lane_dropout_s=[stopped, resumed],
                     lane_before=bool(before),
                     fallback_reason=next((r[2] for r in during if r[1] == 'course_reference'), ''))
        if not before:
            raise RuntimeError('No lane steering before the dropout')
        if 'Lane observation stale' not in trace['fallback_reason']:
            raise RuntimeError(f"No stale-lane fallback during the dropout: {trace['fallback_reason']!r}")
    kerb_truth_off = truth_off and case == 'kerb_pedestrian'
    if kerb_truth_off:
        probe.hold_phase = HOLD_PHASE[case]
        kerb_hold(probe, settings, settings_path, trace)
    elif case in HOLD_PHASE:
        probe.hold_phase = HOLD_PHASE[case]
        probe.await_condition(probe.held, HOLD_WAIT_S.get(case, 60), f'{probe.hold_phase} hold')
        trace['hold_start_s'] = probe.now_s()
        trace['run_id'] = probe.mission.identity.run_id
        if case in ('crosswalk', 'kerb_pedestrian'):
            clear = settings['truth_observer']['parameters']['occupied_until_s']
            if trace['hold_start_s'] > clear - 2.0:
                raise RuntimeError('Crosswalk hold began too late for the scheduled crossing')
        probe.wait_sim(1.0)
        if not probe.held():
            raise RuntimeError('Hold did not remain at measured standstill')
        trace['hold_end_s'] = probe.now_s()
    expected = 2 if kerb_truth_off else 1
    if case == 'bypass_blocked':
        # The refusal holds in front of the post with its reason; nothing passes it. Stop ends the run.
        trace['refusal_reason'] = probe.mission.reason
        probe.wait_sim(5.0)
        if not probe.held():
            raise RuntimeError('Refused bypass did not remain at measured standstill')
        trace['hold_end_s'] = probe.now_s()
        stop_from_other_client(probe)
        expected = 2
    probe.await_condition(lambda: probe.result is not None, 600, 'terminal intermediate result',
                          stall_s=90)
    result = probe.result
    trace.update(run_id=result.identity.run_id, outcome=result.outcome,
                 result_s=seconds(result.header.stamp), reason=result.reason)
    if result.outcome != expected or result.identity.session_id != settings['session_id']:
        raise RuntimeError(f'Unexpected intermediate result {result.outcome}: {result.reason}')
    result_future = goal.get_result_async()
    probe.await_condition(result_future.done, 10, 'intermediate action result')
    action_result = result_future.result().result
    if action_result.outcome != expected or action_result.run_id != result.identity.run_id:
        raise RuntimeError('Action result differs from recorded result')
    probe.wait_sim(1.0)
    if truth_off and probe.result_count != 1:
        raise RuntimeError('Expected exactly one terminal mission result')
    if truth_off and case == 'nominal':
        verify_nominal_evidence(probe, settings, settings_path, trace)
    if probe.authority.armed or probe.authority.permitted or abs(probe.motion.speed_mps) > probe.standstill_speed:
        raise RuntimeError('Terminal run did not remain neutral')


def main():
    return run_smoke(__doc__, CASES, 'intermediate', 'intermediate_case', trial, IntermediateProbe)


if __name__ == '__main__':
    raise SystemExit(main())
