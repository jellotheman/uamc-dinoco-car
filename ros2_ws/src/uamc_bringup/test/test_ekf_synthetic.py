"""Run the installed robot_localization ekf_node on synthetic motion.

The filter gets exactly the parameters physical_sensors.launch.py builds from
config/physical_vehicle.yaml (the launch's own ekf_parameters()), and the profile's static
base_link -> imu_link transform comes from robot_state_publisher running the profile URDF, as
in the launch. The test publishes best-effort /imu/data_raw (sensor axes, rotated through the
profile mount) and /wheel/twist like the bridge does, stamped with the current ROS time, for a
standstill, a straight line and a circle in each direction. It checks the filtered pose against
the analytic path at the odometry's own stamp. Each case runs a fresh ekf_node.

The sensor frame is mounted at yaw -pi/2, a rotation about z, so base yaw rate maps onto the
sensor z axis with the same sign. The test still derives the sensor-axis vector from the
profile's rpy, and a last case mounts the IMU upside down to show the filter turns the other
way (a wrong mount sign would not be caught otherwise).

Runs on its own ROS domain (CMake sets ROS_DOMAIN_ID and LOCALHOST discovery).
"""

import ctypes
import importlib.util
import math
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from geometry_msgs.msg import TwistWithCovarianceStamped
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data,
)
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
import yaml

from uamc_bringup.physical_profile import load_path, static_tf_urdf


BRINGUP = Path(__file__).resolve().parents[1]
PROFILE = BRINGUP / 'config/physical_vehicle.yaml'
DEFAULT_DOMAIN = '86'

IMU_HZ = 50.0
WHEEL_HZ = 100.0
GRAVITY = 9.81
MOTION_S = 3.0
# Wheel noise as the bridge builds it: unused axes 1e6, forward sigma 0.01 + 0.03 |v|.
UNUSED_VARIANCE = 1.0e6

# Tolerances, compared at the odometry stamp against the analytic path from the moment the
# motion starts. The filter follows a step in speed or yaw rate within three or four samples,
# so it trails the ideal path by about v * 10 ms. Measured on this machine (ROS 2 Jazzy,
# robot_localization 3.8.3): worst error 1.2 cm and 0.007 rad over the cases. The bounds
# leave about 4x on top of that for scheduling jitter on a loaded machine and still sit far
# below any real fault: a sign or axis error moves yaw by radians, a dropped wheel or gyro
# stream moves position by metres, a speed scale error above about 1.5 % exceeds 5 cm at 3 m.
POSITION_TOL_M = 0.05
YAW_TOL_RAD = 0.04
STANDSTILL_TOL = 1.0e-3


def load_launch():
    spec = importlib.util.spec_from_file_location(
        'physical_sensors', BRINGUP / 'launch/physical_sensors.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def rotation_from_rpy(roll, pitch, yaw):
    """URDF fixed-axis rpy: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def into_sensor_axes(rotation, vector):
    """Express a base_link vector in the sensor frame: v_sensor = R^T v_base."""
    return [sum(rotation[row][col] * vector[row] for row in range(3)) for col in range(3)]


def yaw_of(quaternion):
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z))


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def analytic_pose(v, omega, t):
    """Pose after t seconds of constant v and yaw rate omega from the origin."""
    if abs(omega) < 1e-9:
        return v * t, 0.0, 0.0
    theta = omega * t
    radius = v / omega
    return radius * math.sin(theta), radius * (1.0 - math.cos(theta)), theta


class Rig:
    """Publishes synthetic sensor streams and records what the filter publishes."""

    def __init__(self, context, profile, imu_rpy):
        self.node = rclpy.create_node('ekf_synthetic_rig', context=context)
        self.executor = SingleThreadedExecutor(context=context)
        self.executor.add_node(self.node)
        self.rotation = rotation_from_rpy(*imu_rpy)
        noise = profile['imu_noise']
        wheel = profile['wheel']
        self.gyro_var = [s * s for s in noise['gyro_sigma_rad_s']]
        self.accel_var = [s * s for s in noise['accel_sigma_m_s2']]
        self.wheel_sigma = (wheel['speed_sigma_mps'], wheel['speed_relative_sigma'])
        self.v = 0.0
        self.omega = 0.0
        self.published = {'imu': 0, 'wheel': 0}
        self.imu_pub = self.node.create_publisher(Imu, '/imu/data_raw', qos_profile_sensor_data)
        self.wheel_pub = self.node.create_publisher(
            TwistWithCovarianceStamped, '/wheel/twist', qos_profile_sensor_data)
        self.odom = []
        self.tf_edges = []
        self.static_edges = []
        self.node.create_subscription(
            Odometry, profile['localization']['odometry_topic'],
            self.odom.append, QoSProfile(depth=100))
        self.node.create_subscription(
            TFMessage, '/tf', lambda m: self.tf_edges.extend(m.transforms), QoSProfile(depth=100))
        self.node.create_subscription(
            TFMessage, '/tf_static', lambda m: self.static_edges.extend(m.transforms),
            QoSProfile(
                depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST))
        self.node.create_timer(1.0 / IMU_HZ, self.publish_imu)
        self.node.create_timer(1.0 / WHEEL_HZ, self.publish_wheel)

    def now(self):
        return self.node.get_clock().now().to_msg()

    def publish_imu(self):
        msg = Imu()
        msg.header.stamp = self.now()
        msg.header.frame_id = 'imu_link'
        msg.orientation_covariance[0] = -1.0
        gyro = into_sensor_axes(self.rotation, [0.0, 0.0, self.omega])
        accel = into_sensor_axes(self.rotation, [0.0, 0.0, GRAVITY])
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = gyro
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = accel
        for i in range(3):
            msg.angular_velocity_covariance[i * 4] = self.gyro_var[i]
            msg.linear_acceleration_covariance[i * 4] = self.accel_var[i]
        self.imu_pub.publish(msg)
        self.published['imu'] += 1

    def publish_wheel(self):
        msg = TwistWithCovarianceStamped()
        msg.header.stamp = self.now()
        msg.header.frame_id = 'base_link'
        msg.twist.twist.linear.x = self.v
        for i in range(6):
            msg.twist.covariance[i * 7] = UNUSED_VARIANCE
        sigma = self.wheel_sigma[0] + self.wheel_sigma[1] * abs(self.v)
        msg.twist.covariance[0] = sigma * sigma
        self.wheel_pub.publish(msg)
        self.published['wheel'] += 1

    def spin_until(self, condition, timeout_s, what):
        deadline = time.monotonic() + timeout_s
        while not condition():
            if time.monotonic() > deadline:
                raise AssertionError(f'timed out after {timeout_s} s waiting for {what}')
            self.executor.spin_once(timeout_sec=0.01)

    def shutdown(self):
        self.executor.shutdown()
        self.node.destroy_node()


def die_with_parent():
    """Linux: SIGKILL the child if the test process dies, so no filter outlives a crash."""
    ctypes.CDLL('libc.so.6').prctl(1, signal.SIGKILL)  # PR_SET_PDEATHSIG


class Process:
    def __init__(self, command, env, log_path):
        self.log_path = log_path
        self.log = log_path.open('w')
        self.proc = subprocess.Popen(
            command, env=env, stdout=self.log, stderr=subprocess.STDOUT,
            preexec_fn=die_with_parent)

    def alive(self):
        return self.proc.poll() is None

    def stop(self):
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait(timeout=2.0)
        self.log.close()

    def tail(self, lines=30):
        return '\n'.join(self.log_path.read_text().splitlines()[-lines:])


@pytest.fixture(scope='module')
def profile():
    return load_path(PROFILE)


@pytest.fixture(scope='module')
def executables():
    try:
        localization = Path(get_package_prefix('robot_localization'))
        state_publisher = Path(get_package_prefix('robot_state_publisher'))
    except PackageNotFoundError as error:
        pytest.skip(f'{error}: robot_localization or robot_state_publisher is not installed '
                    '(rosdep install --from-paths ros2_ws/src)')
    return (localization / 'lib/robot_localization/ekf_node',
            state_publisher / 'lib/robot_state_publisher/robot_state_publisher')


@pytest.fixture(scope='module')
def environment():
    env = dict(os.environ)
    env.setdefault('ROS_DOMAIN_ID', DEFAULT_DOMAIN)
    env.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    env.pop('ROS_STATIC_PEERS', None)
    return env


@pytest.fixture(scope='module')
def ros_context(environment):
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = environment['ROS_AUTOMATIC_DISCOVERY_RANGE']
    context = Context()
    context.init(domain_id=int(environment['ROS_DOMAIN_ID']))
    yield context
    context.try_shutdown()


class Stack:
    """robot_state_publisher with the profile URDF; ekf_node per case."""

    def __init__(self, profile, executables, environment, work, imu_rpy=None):
        self.profile = profile
        self.ekf_exe, self.rsp_exe = executables
        self.environment = environment
        self.work = work
        self.imu_rpy = imu_rpy
        self.launch = load_launch()
        self.processes = []

    def urdf(self):
        profile = self.profile
        if self.imu_rpy is not None:
            profile = {**profile, 'mounts': {
                **profile['mounts'],
                'imu_link': {**profile['mounts']['imu_link'], 'rpy': list(self.imu_rpy)}}}
        return static_tf_urdf(profile)

    def start_static_tf(self):
        params = self.work / 'static_tf.yaml'
        params.write_text(yaml.safe_dump(
            {'static_tf': {'ros__parameters': {'robot_description': self.urdf()}}}))
        self.processes.append(Process(
            [str(self.rsp_exe), '--ros-args', '-r', '__node:=static_tf',
             '--params-file', str(params)],
            self.environment, self.work / 'static_tf.log'))

    def start_ekf(self, name):
        localization = self.profile['localization']
        params = self.work / f'{name}.yaml'
        params.write_text(yaml.safe_dump({'ekf_filter_node': {
            'ros__parameters': self.launch.ekf_parameters(localization)}}))
        ekf = Process(
            [str(self.ekf_exe), '--ros-args', '-r', '__node:=ekf_filter_node',
             '-r', f"odometry/filtered:={localization['odometry_topic']}",
             '--params-file', str(params)],
            self.environment, self.work / f'{name}.log')
        self.processes.append(ekf)
        return ekf

    def stop(self, process=None):
        for proc in ([process] if process else reversed(self.processes)):
            proc.stop()
            if proc in self.processes:
                self.processes.remove(proc)


def run_case(profile, executables, environment, ros_context, tmp_path, name, v, omega,
             imu_rpy=None):
    """Fresh ekf_node, settle at standstill, then drive (v, omega) for MOTION_S seconds.

    Returns the odometry messages, /tf edges and the rig. Odometry from t0 on is returned
    with t0 so callers compare at each message's own stamp.
    """
    stack = Stack(profile, executables, environment, tmp_path, imu_rpy)
    mount_rpy = imu_rpy if imu_rpy is not None else profile['mounts']['imu_link']['rpy']
    rig = Rig(ros_context, profile, mount_rpy)
    ekf = None
    try:
        stack.start_static_tf()
        rig.spin_until(
            lambda: any(t.child_frame_id == 'imu_link' for t in rig.static_edges), 15.0,
            '/tf_static base_link -> imu_link')
        ekf = stack.start_ekf(name)
        # Standstill stream until the filter is up and has subscribed to both sensors.
        rig.spin_until(
            lambda: ekf.alive() and rig.imu_pub.get_subscription_count() >= 1
            and rig.wheel_pub.get_subscription_count() >= 1 and len(rig.odom) >= 5,
            20.0, 'ekf_node to subscribe and publish odometry')
        assert ekf.alive(), ekf.tail()
        rig.node.get_logger().info(f'{name}: filter up')
        rig.v, rig.omega = v, omega
        t0 = stamp_s(rig.now())
        rig.odom.clear()
        rig.tf_edges.clear()
        rig.spin_until(
            lambda: rig.odom and stamp_s(rig.odom[-1].header.stamp) >= t0 + MOTION_S,
            MOTION_S + 10.0, f'{MOTION_S} s of odometry')
        assert ekf.alive(), ekf.tail()
        rig.publishers_info = {
            topic: rig.node.get_publishers_info_by_topic(topic)
            for topic in ('/imu/data_raw', '/wheel/twist')}
        rig.subscriptions_info = {
            topic: rig.node.get_subscriptions_info_by_topic(topic)
            for topic in ('/imu/data_raw', '/wheel/twist')}
        rig.ekf_log = ekf.tail(60)
        return t0, rig, rig.odom[:], rig.tf_edges[:]
    except AssertionError as error:
        tails = '\n'.join(f'--- {p.log_path.name} ---\n{p.tail()}' for p in stack.processes)
        raise AssertionError(f'{error}\n{tails}') from None
    finally:
        rig.v = rig.omega = 0.0
        stack.stop()
        rig.shutdown()


def check_outputs(profile, rig, odom, tf_edges):
    """Frames, /tf edge, covariances and QoS: identical for every motion."""
    assert odom, 'no odometry'
    for msg in odom:
        assert msg.header.frame_id == 'odom'
        assert msg.child_frame_id == 'base_link'
        for covariance, size in ((msg.pose.covariance, 6), (msg.twist.covariance, 6)):
            assert len(covariance) == 36
            assert all(math.isfinite(c) for c in covariance)
            assert all(covariance[i * size + i] >= 0.0 for i in range(size))
    edges = [(t.header.frame_id, t.child_frame_id) for t in tf_edges]
    assert ('odom', 'base_link') in edges, f'odom -> base_link missing from /tf: {set(edges)}'
    # The filter owns exactly odom -> base_link: there is no map frame anywhere.
    frames = {frame for edge in edges for frame in edge}
    frames |= {frame for t in rig.static_edges for frame in (t.header.frame_id, t.child_frame_id)}
    assert 'map' not in frames, frames
    assert {e for e in edges} == {('odom', 'base_link')}, set(edges)
    # QoS: both synthetic publishers are best-effort and the filter's subscriptions matched
    # them (the data reached it, or the pose below would not move).
    for topic in ('/imu/data_raw', '/wheel/twist'):
        ours = [i for i in rig.publishers_info[topic] if i.node_name == 'ekf_synthetic_rig']
        assert ours and all(
            i.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT for i in ours)
        theirs = [i for i in rig.subscriptions_info[topic] if i.node_name == 'ekf_filter_node']
        assert theirs, f'ekf_filter_node never subscribed to {topic}'
    # The static transform is the profile's mount: base_link -> imu_link, yaw -pi/2.
    mount = [t for t in rig.static_edges if t.child_frame_id == 'imu_link']
    assert mount and mount[0].header.frame_id == 'base_link'
    profile_yaw = profile['mounts']['imu_link']['rpy'][2]
    assert abs(profile_yaw + math.pi / 2) < 1e-6
    assert abs(yaw_of(mount[0].transform.rotation) - profile_yaw) < 1e-6
    # The filter publishes at its configured frequency (odometry is predicted to now).
    stamps = [stamp_s(m.header.stamp) for m in odom]
    rate = (len(stamps) - 1) / (stamps[-1] - stamps[0])
    assert 0.8 * profile['localization']['frequency'] <= rate <= 1.2 * profile['localization']['frequency']
    # Stamps move forward and are never in the future (predict_to_current_time: stamped now).
    assert all(b >= a for a, b in zip(stamps, stamps[1:]))
    assert stamps[-1] <= stamp_s(rig.now()) + 0.01


def settled(odom, t0):
    """Odometry from half a second after the motion started: the filter has caught up."""
    return [m for m in odom if stamp_s(m.header.stamp) >= t0 + 0.5]


def check_path(odom, t0, v, omega):
    assert len(odom) > 50
    worst = {'xy': 0.0, 'yaw': 0.0}
    for msg in settled(odom, t0):
        t = stamp_s(msg.header.stamp) - t0
        x, y, yaw = analytic_pose(v, omega, t)
        pose = msg.pose.pose
        position_error = math.hypot(pose.position.x - x, pose.position.y - y)
        yaw_error = (yaw_of(pose.orientation) - yaw + math.pi) % (2 * math.pi) - math.pi
        worst['xy'] = max(worst['xy'], position_error)
        worst['yaw'] = max(worst['yaw'], abs(yaw_error))
    assert worst['xy'] <= POSITION_TOL_M, worst
    assert worst['yaw'] <= YAW_TOL_RAD, worst
    return worst


def test_standstill_stays_at_origin(profile, executables, environment, ros_context, tmp_path):
    t0, rig, odom, tf_edges = run_case(
        profile, executables, environment, ros_context, tmp_path, 'standstill', 0.0, 0.0)
    check_outputs(profile, rig, odom, tf_edges)
    for msg in odom:
        assert abs(msg.pose.pose.position.x) < STANDSTILL_TOL
        assert abs(msg.pose.pose.position.y) < STANDSTILL_TOL
        assert abs(yaw_of(msg.pose.pose.orientation)) < STANDSTILL_TOL
        assert abs(msg.twist.twist.linear.x) < STANDSTILL_TOL
        assert abs(msg.twist.twist.angular.z) < STANDSTILL_TOL


def test_straight_line_follows_wheel_speed(
        profile, executables, environment, ros_context, tmp_path):
    t0, rig, odom, tf_edges = run_case(
        profile, executables, environment, ros_context, tmp_path, 'straight', 1.0, 0.0)
    check_outputs(profile, rig, odom, tf_edges)
    check_path(odom, t0, 1.0, 0.0)
    last = odom[-1].pose.pose
    assert last.position.x > 2.9  # about v * t = 3 m: the best-effort wheel data arrived
    assert abs(last.position.y) < 0.02


def test_left_circle_follows_gyro_and_wheel(
        profile, executables, environment, ros_context, tmp_path):
    t0, rig, odom, tf_edges = run_case(
        profile, executables, environment, ros_context, tmp_path, 'left', 0.5, 0.5)
    check_outputs(profile, rig, odom, tf_edges)
    check_path(odom, t0, 0.5, 0.5)
    last = odom[-1].pose.pose
    assert last.position.y > 0.4  # turned left: positive yaw, y rises
    assert yaw_of(last.orientation) > 1.2


def test_right_circle_follows_gyro_and_wheel(
        profile, executables, environment, ros_context, tmp_path):
    t0, rig, odom, tf_edges = run_case(
        profile, executables, environment, ros_context, tmp_path, 'right', 0.5, -0.5)
    check_outputs(profile, rig, odom, tf_edges)
    check_path(odom, t0, 0.5, -0.5)
    last = odom[-1].pose.pose
    assert last.position.y < -0.4
    assert yaw_of(last.orientation) < -1.2


def test_mount_orientation_changes_turn_direction(
        profile, executables, environment, ros_context, tmp_path):
    """Sensitivity check: the same sensor-axis data against a flipped mount turns the other way.

    The IMU is published for a mount of yaw -pi/2 (the profile) but the static transform
    claims roll pi as well, so the filter rotates the gyro z the wrong way round. If the
    filter ignored the transform the turn would still follow the data and this would fail.
    """
    flipped = list(profile['mounts']['imu_link']['rpy'])
    flipped[0] = math.pi

    # Data are generated for the profile mount; the transform the filter sees is flipped.
    stack = Stack(profile, executables, environment, tmp_path, imu_rpy=flipped)
    rig = Rig(ros_context, profile, profile['mounts']['imu_link']['rpy'])
    ekf = None
    try:
        stack.start_static_tf()
        rig.spin_until(
            lambda: any(t.child_frame_id == 'imu_link' for t in rig.static_edges), 15.0,
            '/tf_static base_link -> imu_link')
        ekf = stack.start_ekf('flipped')
        rig.spin_until(
            lambda: ekf.alive() and rig.imu_pub.get_subscription_count() >= 1
            and rig.wheel_pub.get_subscription_count() >= 1 and len(rig.odom) >= 5,
            20.0, 'ekf_node to subscribe and publish odometry')
        rig.v, rig.omega = 0.5, 0.5
        t0 = stamp_s(rig.now())
        rig.spin_until(
            lambda: rig.odom and stamp_s(rig.odom[-1].header.stamp) >= t0 + 2.0, 12.0,
            '2 s of odometry')
        assert yaw_of(rig.odom[-1].pose.pose.orientation) < -0.5
    finally:
        rig.v = rig.omega = 0.0
        stack.stop()
        rig.shutdown()
