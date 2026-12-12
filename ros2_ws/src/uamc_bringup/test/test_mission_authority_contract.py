"""Cross-node ROS 2 contract tests wiring real practice_mission and motion_authority."""

from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
from uuid import uuid4

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, TransformStamped
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from uamc_interfaces.action import DrivePractice
from uamc_interfaces.msg import (
    AuthorityStatusV2,
    AuthorizedDriveV2,
    BackendStatus,
    BasicStateV2,
    CourseFeatures,
    DriveRequestV2,
    LaneObservation,
    MissionStatusV2,
    MotionFeedback,
    ObservationMeta,
    RecorderStatus,
    SourceRef,
    StoppingAssessmentV2,
    TaskState,
    ZoneObservation,
    ZoneState,
)
from uamc_interfaces.srv import ArmAuthority, StopAuthority
import yaml

from uamc_bringup.effective_session import load
from uamc_bringup.tracker_params import load_trackers
from uamc_sim.practice_scene import practice_scene


LASER_X_M = 0.105
SIM_STEP_NS = 25_000_000  # 25 ms sim time per 20 ms wall tick (~1.25x real time)
WALL_STEP_S = 0.020


def make_time(ns: int) -> Time:
    return Time(sec=int(ns // 1_000_000_000), nanosec=int(ns % 1_000_000_000))


def time_to_ns(stamp: Time) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def build_scan_ranges(post_center_y: float = -0.112) -> list[float]:
    count = 960
    angle_min = -math.pi
    angle_increment = 2.0 * math.pi / (count - 1)
    ranges = [float('inf')] * count
    for beam in range(count):
        bearing = angle_min + beam * angle_increment
        cos_b = math.cos(bearing)
        sin_b = math.sin(bearing)
        if cos_b <= 0.0 or sin_b >= 0.0:
            continue
        near = max((0.785 - LASER_X_M) / cos_b, (post_center_y + 0.007) / sin_b)
        far = min((0.815 - LASER_X_M) / cos_b, (post_center_y - 0.007) / sin_b)
        if near <= far:
            ranges[beam] = float(near)
    return ranges


OBSTACLE_IN_PATH_RANGES = build_scan_ranges(-0.112)


def load_basic_parameters(session_id: str) -> dict:
    sim_share = Path(get_package_share_directory('uamc_sim'))
    bringup_share = Path(get_package_share_directory('uamc_bringup'))
    profile = yaml.safe_load((sim_share / 'config/profile.yaml').read_text())
    limits = yaml.safe_load((bringup_share / 'config/practice_limits.yaml').read_text())
    basic_scene = practice_scene('basic', sim_share)
    effective = load(
        profile,
        None,
        limits,
        {'task': 'basic_heat', 'obstacle': 'in_path', 'camera': True, 'lidar': True},
        basic_scene=basic_scene,
        trackers=load_trackers(bringup_share / 'config/trackers.yaml'),
    )
    params = effective.parameters(session_id=session_id)
    params['task'] = effective.task
    return params


# The session's IDs of the intersection and crosswalk conflict areas (the Basic scene names them).
CONFLICT_ZONE_IDS = tuple(
    load_basic_parameters('ids')[f'course_{area}_zone_id'] for area in ('intersection', 'crosswalk'))


def stop_process(proc: subprocess.Popen) -> None:
    if proc.poll() is not None:
        return
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=5.0)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=2.0)


@contextmanager
def running_nodes(tmp_path: Path):
    domain_id = os.environ.get('ROS_DOMAIN_ID', '83')
    session_id = f'basic-contract-{uuid4().hex[:12]}'
    backend_id = f'sim-backend-{uuid4().hex[:12]}'
    recorder_path = str(tmp_path / 'bag')
    params = load_basic_parameters(session_id)

    params_file = tmp_path / 'basic_params.yaml'
    params_file.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))

    ros_log_dir = tmp_path / 'ros_logs'
    ros_log_dir.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = domain_id
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    env['ROS_LOG_DIR'] = str(ros_log_dir)

    authority_exe = Path(get_package_prefix('uamc_authority')) / 'lib/uamc_authority/motion_authority'
    mission_exe = Path(get_package_prefix('uamc_mission')) / 'lib/uamc_mission/practice_mission'
    assert authority_exe.is_file(), f'Missing executable: {authority_exe}'
    assert mission_exe.is_file(), f'Missing executable: {mission_exe}'

    auth_log = (tmp_path / 'motion_authority.log').open('w')
    mission_log = (tmp_path / 'practice_mission.log').open('w')
    procs: list[subprocess.Popen] = []
    try:
        procs.append(subprocess.Popen(
            [str(authority_exe), '--ros-args', '--params-file', str(params_file)],
            env=env, stdout=auth_log, stderr=subprocess.STDOUT,
        ))
        procs.append(subprocess.Popen(
            [str(mission_exe), '--ros-args', '--params-file', str(params_file)],
            env=env, stdout=mission_log, stderr=subprocess.STDOUT,
        ))
        yield {
            'domain_id': int(domain_id),
            'session_id': session_id,
            'backend_id': backend_id,
            'recorder_path': recorder_path,
            'procs': procs,
            'tmp_path': tmp_path,
        }
    finally:
        for proc in reversed(procs):
            stop_process(proc)
        auth_log.close()
        mission_log.close()


def conflict_zones(stamp, intersection, crosswalk):
    """The LiDAR check of the two Basic conflict areas as /perception/zones carries it: the
    session's zone IDs, an area present only when observed, inputs (camera image, scan)."""
    zones = ZoneObservation()
    zones.header.stamp = stamp
    zones.header.frame_id = 'base_link'
    zones.meta.source = ObservationMeta.SOURCE_LIDAR
    zones.meta.inputs = [SourceRef(stamp=stamp), SourceRef(stamp=stamp)]
    zones.meta.valid = True
    for zone_id, (observed, occupancy) in zip(CONFLICT_ZONE_IDS, (intersection, crosswalk)):
        if observed:
            zones.zones.append(ZoneState(
                zone_id=zone_id, occupancy=occupancy, confidence=1.0, coverage=1.0))
    return zones


class ContractHarness:
    def __init__(self, context: rclpy.Context, session_id: str, backend_id: str, recorder_path: str):
        self.context = context
        self.session_id = session_id
        self.backend_id = backend_id
        self.recorder_path = recorder_path
        self.node = rclpy.create_node('contract_test_harness', context=context)

        self.lock = threading.RLock()
        self.authority_status: AuthorityStatusV2 | None = None
        self.basic_state: TaskState | None = None
        self.mission_status: MissionStatusV2 | None = None
        self.mission_result: MissionStatusV2 | None = None
        self.latest_authorized: AuthorizedDriveV2 | None = None
        self.authorized_history: list[tuple[int, float, float]] = []

        self.sim_ns = 1_000_000_000
        self.last_scan_stamp = make_time(self.sim_ns)
        self.prev_scan_stamp: Time | None = None
        self.motion_speed_mps = 0.0
        self.stop_line_observed = True
        self.stop_line_distance_m = 0.50
        self.crosswalk_observed = False
        self.crosswalk_distance_m = 0.50
        self.intersection_observed = True
        self.intersection_coverage = ZoneState.CLEAR
        self.crosswalk_occ_observed = False
        self.crosswalk_coverage = ZoneState.CLEAR
        self.unbound_coverage = StoppingAssessmentV2.CLEAR
        self.unbound_contact_m = 0.85
        self.freeze_course_and_scan = False

        clock_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        tf_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        result_qos = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.clock_pub = self.node.create_publisher(Clock, '/clock', clock_qos)
        self.tf_static_pub = self.node.create_publisher(TFMessage, '/tf_static', tf_qos)
        self.backend_pub = self.node.create_publisher(BackendStatus, '/sim/backend', 10)
        self.recorder_pub = self.node.create_publisher(RecorderStatus, '/session/recorder', 10)
        self.motion_pub = self.node.create_publisher(MotionFeedback, '/feedback/motion', 10)
        self.lane_pub = self.node.create_publisher(LaneObservation, '/perception/lane', 10)
        self.course_pub = self.node.create_publisher(CourseFeatures, '/perception/course_features', 10)
        self.occupancy_pub = self.node.create_publisher(ZoneObservation, '/perception/zones', 10)
        self.stopping_pub = self.node.create_publisher(StoppingAssessmentV2, '/perception/stopping', 10)
        self.scan_pub = self.node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)

        self.node.create_subscription(AuthorityStatusV2, '/authority/status', self._on_authority, 10)
        self.node.create_subscription(TaskState, '/mission/task_state', self._on_basic_state, 10)
        self.node.create_subscription(MissionStatusV2, '/mission/status', self._on_mission_status, 10)
        self.node.create_subscription(
            MissionStatusV2, '/mission/result', self._on_mission_result, result_qos)
        self.node.create_subscription(
            AuthorizedDriveV2, '/drive/authorized', self._on_authorized, 10)
        self.node.create_subscription(DriveRequestV2, '/drive/request', self._on_drive_request, 10)

        self.arm_client = self.node.create_client(ArmAuthority, '/authority/arm')
        self.stop_client = self.node.create_client(StopAuthority, '/authority/stop')
        self.action_client = ActionClient(self.node, DrivePractice, '/mission/drive_practice')

        self.executor = SingleThreadedExecutor(context=context)
        self.executor.add_node(self.node)
        self._spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self._spin_thread.start()

    def close(self) -> None:
        self.executor.shutdown()
        self._spin_thread.join(timeout=2.0)
        self.node.destroy_node()

    def _on_authority(self, msg: AuthorityStatusV2) -> None:
        with self.lock:
            self.authority_status = msg

    def _on_basic_state(self, msg: TaskState) -> None:
        with self.lock:
            self.basic_state = msg

    def _on_mission_status(self, msg: MissionStatusV2) -> None:
        with self.lock:
            self.mission_status = msg

    def _on_mission_result(self, msg: MissionStatusV2) -> None:
        with self.lock:
            self.mission_result = msg

    def _on_authorized(self, msg: AuthorizedDriveV2) -> None:
        with self.lock:
            self.latest_authorized = msg
            self.authorized_history.append((
                time_to_ns(msg.command.header.stamp),
                float(msg.command.drive.speed),
                float(msg.command.drive.steering_angle),
            ))

    def _on_drive_request(self, msg: DriveRequestV2) -> None:
        if msg.source != 'lane_tracker' or msg.identity.session_id != self.session_id or not msg.identity.run_id:
            return
        with self.lock:
            scan_stamp = self.last_scan_stamp
        assessment = StoppingAssessmentV2()
        assessment.header.stamp = scan_stamp
        assessment.header.frame_id = 'base_link'
        assessment.identity = msg.identity
        assessment.request_source.stamp = msg.command.header.stamp
        assessment.lane_source.stamp = msg.lane_source.stamp
        assessment.steering_rad = msg.command.drive.steering_angle
        assessment.coverage = StoppingAssessmentV2.CLEAR
        assessment.horizon_m = 0.85
        assessment.reason = 'Clear swept path'
        self.stopping_pub.publish(assessment)

    def publish_static_tf(self) -> None:
        tf = TransformStamped()
        tf.header.stamp = make_time(self.sim_ns)
        tf.header.frame_id = 'base_link'
        tf.child_frame_id = 'laser_link'
        tf.transform.translation.x = LASER_X_M
        tf.transform.rotation.w = 1.0
        self.tf_static_pub.publish(TFMessage(transforms=[tf]))

    def publish_tick(self, advance_ns: int = SIM_STEP_NS) -> int:
        self.sim_ns += advance_ns
        stamp = make_time(self.sim_ns)

        backend = BackendStatus()
        backend.header.stamp = stamp
        backend.backend_session_id = self.backend_id
        backend.ready = True
        self.backend_pub.publish(backend)

        recorder = RecorderStatus()
        recorder.header.stamp = stamp
        recorder.path = self.recorder_path
        recorder.ready = True
        self.recorder_pub.publish(recorder)

        lane = LaneObservation()
        lane.path.header.stamp = stamp
        lane.path.header.frame_id = 'base_link'
        lane.valid = True
        for i in range(11):
            pose = PoseStamped()
            pose.pose.position.x = 0.20 + 0.10 * i
            pose.pose.position.y = 0.0
            pose.pose.orientation.w = 1.0
            lane.path.poses.append(pose)
        self.lane_pub.publish(lane)

        with self.lock:
            freeze = self.freeze_course_and_scan
            speed = self.motion_speed_mps
            stop_obs = self.stop_line_observed
            stop_dist = self.stop_line_distance_m
            cw_obs = self.crosswalk_observed
            cw_dist = self.crosswalk_distance_m
            int_obs = self.intersection_observed
            int_cov = self.intersection_coverage
            cw_occ_obs = self.crosswalk_occ_observed
            cw_cov = self.crosswalk_coverage
            unbound_cov = self.unbound_coverage
            unbound_contact = self.unbound_contact_m

        if not freeze:
            features = CourseFeatures()
            features.header.stamp = stamp
            features.header.frame_id = 'base_link'
            features.valid = True
            features.stop_line_observed = stop_obs
            features.stop_line_distance_m = stop_dist
            features.crosswalk_observed = cw_obs
            features.crosswalk_distance_m = cw_dist
            self.course_pub.publish(features)

            scan = LaserScan()
            scan.header.stamp = stamp
            scan.header.frame_id = 'laser_link'
            scan.angle_min = -math.pi
            scan.angle_increment = 2.0 * math.pi / 959.0
            scan.range_min = 0.05
            scan.range_max = 12.0
            scan.ranges = OBSTACLE_IN_PATH_RANGES
            self.scan_pub.publish(scan)
            with self.lock:
                occ_stamp = self.prev_scan_stamp or stamp
                self.prev_scan_stamp = stamp
                self.last_scan_stamp = stamp

            if (int_obs or cw_occ_obs) and time_to_ns(occ_stamp) < self.sim_ns:
                self.occupancy_pub.publish(conflict_zones(
                    occ_stamp, (int_obs, int_cov), (cw_occ_obs, cw_cov)))

            unbound = StoppingAssessmentV2()
            unbound.header.stamp = stamp
            unbound.header.frame_id = 'base_link'
            unbound.identity.session_id = self.session_id
            unbound.coverage = unbound_cov
            unbound.horizon_m = 0.85
            if unbound_cov == StoppingAssessmentV2.OCCUPIED:
                unbound.contact_travel_m = unbound_contact
                unbound.nearest_separation_m = unbound_contact
            self.stopping_pub.publish(unbound)

        motion = MotionFeedback()
        motion.header.stamp = stamp
        motion.header.frame_id = 'base_link'
        motion.backend_session_id = self.backend_id
        motion.valid = True
        motion.speed_mps = speed
        self.motion_pub.publish(motion)

        self.clock_pub.publish(Clock(clock=stamp))
        return self.sim_ns

    def wait_until(self, predicate, timeout_s: float, description: str, *, tick: bool = True):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if tick:
                self.publish_tick()
            with self.lock:
                if predicate():
                    return
            time.sleep(WALL_STEP_S)
        with self.lock:
            if predicate():
                return
            auth = self.authority_status
            basic = self.basic_state
            mission = self.mission_status
        raise AssertionError(
            f'Timed out waiting for {description}: '
            f'authority={auth}, basic={basic}, mission={mission}'
        )

    def wait_future(self, future, timeout_s: float, description: str):
        self.wait_until(future.done, timeout_s, description)
        return future.result()

    def arm_and_start_basic(self):
        self.publish_static_tf()
        self.wait_until(
            lambda: (
                self.arm_client.service_is_ready()
                and self.stop_client.service_is_ready()
                and self.action_client.server_is_ready()
                and self.scan_pub.get_subscription_count() >= 2
                and self.motion_pub.get_subscription_count() >= 2
                and self.lane_pub.get_subscription_count() >= 2
                and self.course_pub.get_subscription_count() >= 2
                and self.stopping_pub.get_subscription_count() >= 2
                and self.occupancy_pub.get_subscription_count() >= 1
                and self.authority_status is not None
                and self.authority_status.ready
                and self.basic_state is not None
                and time_to_ns(self.basic_state.header.stamp) >= 1_250_000_000
            ),
            8.0,
            'authority ready, mission DDS discovery, and action/service endpoints',
        )

        arm_req = ArmAuthority.Request(
            session_id=self.session_id,
            expected_revision=self.authority_status.revision,
        )
        arm_resp = self.wait_future(self.arm_client.call_async(arm_req), 4.0, '/authority/arm')
        assert arm_resp.reply.accepted, f'Arm rejected: {arm_resp.reply.reason}'
        arm_id = arm_resp.reply.arm_id
        self.wait_until(
            lambda: self.authority_status is not None and self.authority_status.armed,
            3.0,
            'authority armed',
        )

        # Ensure practice_mission has observed the armed AuthorityStatusV2 and a
        # subsequent MotionFeedback + CrossingOccupancy before DrivePractice goal admission.
        armed_ns = self.sim_ns
        self.wait_until(
            lambda: (
                self.basic_state is not None
                and time_to_ns(self.basic_state.header.stamp) >= armed_ns + 100_000_000
            ),
            3.0,
            'mission clock sync after arm',
        )

        goal = DrivePractice.Goal(
            session_id=self.session_id,
            arm_id=arm_id,
            task='basic_heat',
        )
        goal_handle = self.wait_future(
            self.action_client.send_goal_async(goal), 4.0, 'DrivePractice goal response'
        )
        assert goal_handle.accepted, 'DrivePractice goal rejected'
        return goal_handle

    def drive_to_active_bypass(self) -> int:
        # 1. StopIntersection dwell -> ApproachCrosswalk
        self.wait_until(
            lambda: (
                self.basic_state is not None
                and self.basic_state.phase_id == BasicStateV2.APPROACH_CROSSWALK
            ),
            4.0,
            'BasicStateV2 APPROACH_CROSSWALK',
        )

        # 2. Drive past intersection exit (1.00 m) to 1.04 m, keeping intersection
        # features briefly until clear of prior_conflict_visibility_m_.
        with self.lock:
            self.motion_speed_mps = 0.80
        self.wait_until(
            lambda: self.basic_state is not None and self.basic_state.progress_m >= 0.08,
            3.0,
            'clear of intersection visibility zone',
        )
        with self.lock:
            self.stop_line_observed = False
            self.intersection_observed = False
        self.wait_until(
            lambda: self.basic_state is not None and self.basic_state.progress_m >= 1.04,
            4.0,
            'approach crosswalk progress >= 1.04 m',
        )

        # 3. Stop at crosswalk -> YieldCrosswalk
        with self.lock:
            self.motion_speed_mps = 0.0
            self.crosswalk_observed = True
            self.crosswalk_distance_m = 0.50
            self.crosswalk_occ_observed = True
            self.crosswalk_coverage = ZoneState.CLEAR
        self.wait_until(
            lambda: (
                self.basic_state is not None
                and self.basic_state.phase_id == BasicStateV2.YIELD_CROSSWALK
            ),
            3.0,
            'BasicStateV2 YIELD_CROSSWALK',
        )

        # 4. YieldCrosswalk dwell -> ApproachObstruction
        self.wait_until(
            lambda: (
                self.basic_state is not None
                and self.basic_state.phase_id == BasicStateV2.APPROACH_OBSTRUCTION
            ),
            4.0,
            'BasicStateV2 APPROACH_OBSTRUCTION',
        )
        with self.lock:
            cw_exit_progress = self.basic_state.progress_m
            self.motion_speed_mps = 0.80
        self.wait_until(
            lambda: (
                self.basic_state is not None
                and self.basic_state.progress_m >= cw_exit_progress + 0.08
            ),
            3.0,
            'clear of crosswalk visibility zone',
        )
        with self.lock:
            self.crosswalk_observed = False
            self.crosswalk_occ_observed = False
        self.wait_until(
            lambda: (
                self.basic_state is not None
                and self.basic_state.progress_m >= cw_exit_progress + 1.04
            ),
            4.0,
            'approach obstruction progress >= +1.04 m',
        )

        # 5. Stop in front of obstacle -> WaitBypass -> Bypass
        with self.lock:
            self.motion_speed_mps = 0.0
            self.unbound_coverage = StoppingAssessmentV2.OCCUPIED
            self.unbound_contact_m = 0.45
        self.wait_until(
            lambda: (
                self.basic_state is not None
                and self.basic_state.phase_id == BasicStateV2.WAIT_BYPASS
            ),
            3.0,
            'BasicStateV2 WAIT_BYPASS',
        )
        self.wait_until(
            lambda: (
                self.basic_state is not None
                and self.basic_state.phase_id == BasicStateV2.BYPASS
                and not self.basic_state.hold
                and self.authority_status is not None
                and self.authority_status.permitted
                and self.latest_authorized is not None
                and self.latest_authorized.command.drive.speed > 0.0
            ),
            5.0,
            'active BYPASS with authority permitted',
        )
        with self.lock:
            self.motion_speed_mps = 0.05
            return self.sim_ns


@contextmanager
def harness_for(tmp_path: Path):
    with running_nodes(tmp_path) as info:
        ctx = rclpy.Context()
        rclpy.init(args=None, context=ctx, domain_id=info['domain_id'])
        harness = ContractHarness(
            ctx,
            session_id=info['session_id'],
            backend_id=info['backend_id'],
            recorder_path=info['recorder_path'],
        )
        try:
            yield harness
        finally:
            harness.close()
            if ctx.ok():
                ctx.shutdown()


def test_sustained_basic_bypass_past_freshness_window(tmp_path):
    with harness_for(tmp_path) as harness:
        harness.arm_and_start_basic()
        bypass_start_ns = harness.drive_to_active_bypass()

        # Sustain BYPASS for >= 0.70 s of sim time (we advance 0.85 s), well past
        # MotionAuthority's 0.35 s sensor_timeout_s freshness window.
        target_ns = bypass_start_ns + 850_000_000
        post_window_ns = bypass_start_ns + 400_000_000
        saw_nonzero_after_window = False

        while harness.sim_ns < target_ns:
            now_ns = harness.publish_tick()
            with harness.lock:
                auth = harness.authority_status
                basic = harness.basic_state
                authorized = harness.latest_authorized
            assert auth is not None
            assert auth.armed, f'Authority disarmed during bypass: {auth.reason} / {auth.revoked_reason}'
            assert not auth.faulted, f'Authority faulted during bypass: {auth.reason}'
            assert auth.permitted, f'Authority withdrew permission during bypass: {auth.reason}'
            assert basic is not None and basic.phase_id == BasicStateV2.BYPASS, f'Left BYPASS: {basic}'
            if now_ns >= post_window_ns and authorized is not None:
                if time_to_ns(authorized.command.header.stamp) >= post_window_ns and authorized.command.drive.speed > 0.0:
                    saw_nonzero_after_window = True
            time.sleep(WALL_STEP_S)

        assert saw_nonzero_after_window, 'Expected non-zero /drive/authorized speed past 0.35 s window'


def test_sensor_freeze_during_bypass_causes_safe_fault(tmp_path):
    with harness_for(tmp_path) as harness:
        harness.arm_and_start_basic()
        harness.drive_to_active_bypass()

        with harness.lock:
            harness.freeze_course_and_scan = True

        harness.wait_until(
            lambda: (
                harness.authority_status is not None
                and harness.authority_status.faulted
                and not harness.authority_status.permitted
                and not harness.authority_status.armed
                and harness.latest_authorized is not None
                and harness.latest_authorized.command.drive.speed == 0.0
            ),
            4.0,
            'authority safe fault on frozen course_features and scan',
        )
        with harness.lock:
            auth = harness.authority_status
            authorized = harness.latest_authorized
        assert auth.faulted is True
        assert auth.permitted is False
        assert auth.revoked_outcome == DrivePractice.Result.FAULTED
        assert authorized.command.drive.speed == 0.0


def test_direct_authority_stop_agrees_across_action_and_result(tmp_path):
    with harness_for(tmp_path) as harness:
        goal_handle = harness.arm_and_start_basic()

        # Advance to active driving (APPROACH_CROSSWALK with permitted == True).
        harness.wait_until(
            lambda: (
                harness.basic_state is not None
                and harness.basic_state.phase_id == BasicStateV2.APPROACH_CROSSWALK
                and harness.authority_status is not None
                and harness.authority_status.permitted
                and harness.latest_authorized is not None
                and harness.latest_authorized.command.drive.speed > 0.0
            ),
            4.0,
            'active driving with permitted == True',
        )

        result_future = goal_handle.get_result_async()
        stop_resp = harness.wait_future(
            harness.stop_client.call_async(StopAuthority.Request(session_id=harness.session_id)),
            3.0,
            '/authority/stop',
        )
        assert stop_resp.reply.accepted, f'Stop rejected: {stop_resp.reply.reason}'

        wrapped_result = harness.wait_future(result_future, 4.0, 'DrivePractice result after Stop')
        harness.wait_until(
            lambda: (
                harness.mission_result is not None
                and harness.authority_status is not None
                and not harness.authority_status.permitted
                and not harness.authority_status.armed
                and harness.latest_authorized is not None
                and harness.latest_authorized.command.drive.speed == 0.0
            ),
            4.0,
            'neutral authority and /mission/result after Stop',
        )

        with harness.lock:
            auth = harness.authority_status
            authorized = harness.latest_authorized
            mission_result = harness.mission_result

        assert not auth.permitted
        assert not auth.armed
        assert authorized.command.drive.speed == 0.0
        assert wrapped_result.result.outcome == DrivePractice.Result.CANCELLED
        assert wrapped_result.result.outcome == 2
        assert mission_result.outcome == DrivePractice.Result.CANCELLED
        assert mission_result.outcome == 2
        assert mission_result.identity.run_id == wrapped_result.result.run_id
