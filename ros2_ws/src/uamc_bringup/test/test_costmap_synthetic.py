"""Run the installed nav2_costmap_2d node on synthetic odometry and LiDAR scans.

The node gets the parameters that physical_sensors.launch.py's plan() hands to its costmap
child, and the static base_link -> laser_link transform comes from robot_state_publisher
running the URDF plan() hands to its static_tf child, both built from
config/physical_vehicle.yaml through the launch's snapshot path (plan() with a recording node
factory, so nothing but the process start is bypassed). The test publishes odom -> base_link
at 50 Hz with the current ROS time, and a /scan with the RPLIDAR C1's shape (720 rays, range
0.15 to 16 m, best-effort sensor QoS) stamped 0.1 s in the past, as a driver stamps a scan
that finished a moment ago. It reads /local_costmap/costmap (reliable, transient local) and
/local_costmap/published_footprint.

One node run serves every case, in file order, because the node needs several seconds to
configure and activate. The last case moves odom, so it must stay last.

The test forces its own ROS domain and localhost-only discovery for itself and every child,
whatever the environment says, so it can never reach a live graph. CMake registers the same
domain, which test_cmake_registers_the_same_domain checks.
"""

import ctypes
import importlib.util
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import threading
import time

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from geometry_msgs.msg import PolygonStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data,
)
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster
import yaml

from uamc_bringup.physical_profile import load_path


BRINGUP = Path(__file__).resolve().parents[1]
PROFILE = BRINGUP / 'config/physical_vehicle.yaml'
# The test's own ROS domain: the one ament_cmake_ros's isolated runner picked for this run
# (so parallel tests never meet), or 87 when the file is run by hand.
DOMAIN = os.environ.get('ROS_DOMAIN_ID') or '87'

TF_HZ = 50.0
SCAN_HZ = 10.0
SCAN_AGE_S = 0.1
RAYS = 720
RANGE_MIN_M = 0.15
RANGE_MAX_M = 16.0
LETHAL = 100
UNKNOWN = -1
INSCRIBED = 99  # nav2 grid scale: anything at or above this is inscribed or lethal

# The test obstacle is 0.6 m ahead of base_link, a +-0.05 rad sector of the scan.
OBSTACLE_X_M = 0.6
OBSTACLE_HALF_ANGLE_RAD = 0.05
# Position tolerance of the marked cell: one cell plus 2 cm for the beam sector, rounding of
# the range to a cell and the stamp-to-pose lookup. Measured margins are in the test results.
POSITION_TOL_M = 0.07
MOVE_M = 1.0
STARTUP_TIMEOUT_S = 60.0
SETTLE_TIMEOUT_S = 15.0


def load_launch():
    spec = importlib.util.spec_from_file_location(
        'physical_sensors', BRINGUP / 'launch/physical_sensors.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def die_with_parent():
    """Linux: SIGKILL the child if the test process dies, so no node outlives a crash."""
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

    def tail(self, lines=40):
        return '\n'.join(self.log_path.read_text().splitlines()[-lines:])


def forced_environment(base):
    """Environment of every child: this test's own domain, localhost only, whatever `base` says."""
    env = dict(base)
    env['ROS_DOMAIN_ID'] = DOMAIN
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    env.pop('ROS_STATIC_PEERS', None)
    env.pop('ROS_LOCALHOST_ONLY', None)
    return env


@pytest.fixture(scope='module')
def profile():
    return load_path(PROFILE)


@pytest.fixture(scope='module')
def executables():
    try:
        costmap = Path(get_package_prefix('nav2_costmap_2d'))
        state_publisher = Path(get_package_prefix('robot_state_publisher'))
    except PackageNotFoundError as error:
        # A missing declared dependency is a broken install, not a reason to skip the evidence
        # (marking, clearing, unknown space and the window) this test provides.
        pytest.fail(f'{error}: nav2_costmap_2d and robot_state_publisher are exec '
                    'dependencies of uamc_bringup (rosdep install --from-paths ros2_ws/src)')
    return (costmap / 'lib/nav2_costmap_2d/nav2_costmap_2d',
            state_publisher / 'lib/robot_state_publisher/robot_state_publisher')


@pytest.fixture(scope='module')
def environment():
    return forced_environment(os.environ)


@pytest.fixture(scope='module')
def ros_context(environment):
    # rclpy reads the discovery range from this process's environment when the context starts.
    saved = {key: os.environ.get(key) for key in (
        'ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_STATIC_PEERS', 'ROS_LOCALHOST_ONLY')}
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = environment['ROS_AUTOMATIC_DISCOVERY_RANGE']
    os.environ.pop('ROS_STATIC_PEERS', None)
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    context = Context()
    context.init(domain_id=int(DOMAIN))
    yield context
    context.try_shutdown()
    for key, value in saved.items():
        if value is None:
            os.environ.pop(key, None)
        else:
            os.environ[key] = value


def test_domain_is_forced_whatever_the_caller_has_set(ros_context):
    hostile = {'ROS_DOMAIN_ID': '5', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET',
               'ROS_STATIC_PEERS': '10.0.0.7', 'ROS_LOCALHOST_ONLY': '0', 'PATH': '/bin'}
    env = forced_environment(hostile)
    assert env == {'ROS_DOMAIN_ID': DOMAIN, 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
                   'PATH': '/bin'}
    assert ros_context.get_domain_id() == int(DOMAIN)


def test_cmake_registers_the_test_on_an_isolated_domain():
    # The domain comes from the isolated runner, not from a number pinned in CMake: a pinned
    # one is shared by every checkout and run on the machine that pins the same number.
    registration = re.search(
        r'ament_add_ros_isolated_pytest_test\(costmap_synthetic_test[^)]*\)',
        (BRINGUP / 'CMakeLists.txt').read_text(), re.DOTALL)
    assert registration and 'ROS_DOMAIN_ID' not in registration.group(0)


class Recorder:
    """Stands in for launch_ros Node: keeps what plan() would start."""

    def __init__(self):
        self.nodes = {}

    def __call__(self, **kwargs):
        self.nodes[kwargs['name']] = kwargs
        return kwargs


def yaw_quaternion(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class Rig:
    """Publishes odom -> base_link and /scan, and records the costmap's outputs.

    It spins in its own thread, so the 50 Hz transform keeps flowing between test steps. The
    test thread changes `mode` and `base_x` and reads the latest messages; each is a single
    attribute assignment or lookup, which is atomic.
    """

    def __init__(self, context):
        self.node = rclpy.create_node('costmap_synthetic_rig', context=context)
        self.executor = SingleThreadedExecutor(context=context)
        self.executor.add_node(self.node)
        self.base_x = 0.0
        self.mode = None  # None: no scan is published
        self.scans = 0
        self.grid = None
        self.grid_count = 0
        self.footprint = None
        self.tf = TransformBroadcaster(self.node)
        self.scan_pub = self.node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.node.create_subscription(
            OccupancyGrid, '/local_costmap/costmap', self.on_grid,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST))
        self.node.create_subscription(
            PolygonStamped, '/local_costmap/published_footprint', self.on_footprint,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        self.node.create_timer(1.0 / TF_HZ, self.publish_tf)
        self.node.create_timer(1.0 / SCAN_HZ, self.publish_scan)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def on_grid(self, msg):
        self.grid = msg
        self.grid_count += 1

    def on_footprint(self, msg):
        self.footprint = msg

    def publish_tf(self):
        msg = TransformStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        msg.transform.translation.x = self.base_x
        msg.transform.rotation.w = 1.0
        self.tf.sendTransform(msg)

    def publish_scan(self):
        mode = self.mode
        if mode is None:
            return
        increment = 2.0 * math.pi / RAYS
        msg = LaserScan()
        msg.header.frame_id = 'laser_link'
        msg.header.stamp = (
            self.node.get_clock().now() - rclpy.duration.Duration(seconds=SCAN_AGE_S)).to_msg()
        msg.angle_min = -math.pi
        msg.angle_max = -math.pi + increment * (RAYS - 1)
        msg.angle_increment = increment
        msg.scan_time = 1.0 / SCAN_HZ
        msg.time_increment = msg.scan_time / RAYS
        msg.range_min = RANGE_MIN_M
        msg.range_max = RANGE_MAX_M
        # Everything is "no return" (inf) except the sector straight ahead of the car. The
        # laser frame is yawed by pi, so the car's forward direction is the +-pi ray.
        background = float('inf')
        ahead = {'inf': float('inf'), 'far': 5.0,
                 'obstacle': OBSTACLE_X_M - self.laser_x}.get(mode)
        ranges = [background] * RAYS
        for i in range(RAYS):
            angle = msg.angle_min + i * increment
            if math.pi - abs(angle) < OBSTACLE_HALF_ANGLE_RAD:
                ranges[i] = ahead
        msg.ranges = ranges
        self.scan_pub.publish(msg)
        self.scans += 1

    laser_x = 0.0  # set from the profile before the first scan

    def wait_for(self, condition, timeout_s, what):
        deadline = time.monotonic() + timeout_s
        while True:
            value = condition()
            if value:
                return value
            if time.monotonic() > deadline:
                raise AssertionError(f'timed out after {timeout_s} s waiting for {what}')
            time.sleep(0.05)

    def fresh_grid(self, what='a costmap'):
        """The next grid published after this call."""
        start = self.grid_count
        self.wait_for(lambda: self.grid_count > start + 1 and self.grid, SETTLE_TIMEOUT_S, what)
        return self.grid

    def cell(self, x, y, grid=None):
        """Cost at odom (x, y), or None outside the window."""
        grid = grid or self.grid
        info = grid.info
        col = math.floor((x - info.origin.position.x) / info.resolution)
        row = math.floor((y - info.origin.position.y) / info.resolution)
        if not (0 <= col < info.width and 0 <= row < info.height):
            return None
        return grid.data[row * info.width + col]

    def shutdown(self):
        self.executor.shutdown()
        self.thread.join(timeout=2.0)
        self.node.destroy_node()


def lethal_centres(grid):
    info = grid.info
    return [(info.origin.position.x + (i % info.width + 0.5) * info.resolution,
             info.origin.position.y + (i // info.width + 0.5) * info.resolution)
            for i, value in enumerate(grid.data) if value == LETHAL]


class Session:
    """The costmap and static-tf processes as plan() configures them, plus the rig."""

    def __init__(self, profile, executables, environment, ros_context, work):
        costmap_exe, rsp_exe = executables
        recorder = Recorder()
        load_launch().plan(
            PROFILE, work / 'records', {}, find_package=lambda _name: '', make_node=recorder)
        costmap = recorder.nodes['local_costmap']
        static_tf = recorder.nodes['static_tf']
        assert costmap['namespace'] == '/local_costmap'
        self.profile = profile
        self.parameters = costmap['parameters'][0]
        self.processes = []
        self.rig = None
        try:
            self.rig = Rig(ros_context)
            self.rig.laser_x = profile['mounts']['laser_link']['xyz'][0]
            # The node blocks in configure until odom -> base_link arrives, so the rig is up first.
            static_params = work / 'static_tf.yaml'
            static_params.write_text(yaml.safe_dump(
                {'static_tf': {'ros__parameters': static_tf['parameters'][0]}}))
            self.processes.append(Process(
                [str(rsp_exe), '--ros-args', '-r', '__node:=static_tf',
                 '--params-file', str(static_params)],
                environment, work / 'static_tf.log'))
            node_params = work / 'costmap.yaml'
            node_params.write_text(yaml.safe_dump({
                f"{costmap['namespace']}/{costmap['name']}": {
                    'ros__parameters': self.parameters}}))
            self.costmap = Process(
                [str(costmap_exe), '--ros-args', '-r', f"__node:={costmap['name']}",
                 '-r', f"__ns:={costmap['namespace']}", '--params-file', str(node_params)],
                environment, work / 'costmap.log')
            self.processes.append(self.costmap)
        except BaseException:
            self.stop()
            raise

    def stop(self):
        for process in reversed(self.processes):
            process.stop()
        if self.rig is not None:
            self.rig.shutdown()

    def wait_active(self):
        rig = self.rig

        def ready():
            assert self.costmap.alive(), f'costmap exited:\n{self.costmap.tail()}'
            return rig.grid is not None and rig.footprint is not None

        try:
            rig.wait_for(ready, STARTUP_TIMEOUT_S, 'the first costmap')
        except AssertionError as error:
            raise AssertionError(f'{error}\n{self.costmap.tail()}') from None


@pytest.fixture(scope='module')
def session(profile, executables, environment, ros_context, tmp_path_factory):
    work = tmp_path_factory.mktemp('costmap_synthetic')
    started = Session(profile, executables, environment, ros_context, work)
    try:
        started.wait_active()
        # Before the first scan nothing has been observed. Keep the grids from this window.
        started.rig.wait_for(lambda: started.rig.grid_count >= 2, 10.0, 'two grids')
        started.unscanned_grid = started.rig.grid
        started.unscanned_scans = started.rig.scans
        yield started
    finally:
        started.stop()


def mark_and_wait(rig, expected_x, timeout_s=SETTLE_TIMEOUT_S):
    rig.mode = 'obstacle'
    rig.wait_for(lambda: rig.cell(expected_x, 0.0) == LETHAL, timeout_s, 'the lethal cell')
    return rig.fresh_grid()


def cell_centres(grid):
    info = grid.info
    for index, value in enumerate(grid.data):
        yield (info.origin.position.x + (index % info.width + 0.5) * info.resolution,
               info.origin.position.y + (index // info.width + 0.5) * info.resolution, value)


def test_unobserved_space_is_unknown(session, profile):
    # nav2 sets the cells under the footprint free whatever the sensors have seen, so before
    # the first scan everything else is -1 and the car's own outline reads 0.
    grid = session.unscanned_grid
    assert session.unscanned_scans == 0
    assert grid.header.frame_id == 'odom'
    assert grid.info.width == grid.info.height == 120
    fp = profile['footprint']
    pad = profile['local_costmap']['footprint_padding_m']
    cell = grid.info.resolution
    outside = inside = 0
    for x, y, value in cell_centres(grid):
        under = (-fp['rear'] - pad - cell <= x <= fp['front'] + pad + cell
                 and abs(y) <= fp['left'] + pad + cell)
        if under:
            assert value in (UNKNOWN, 0), (x, y, value)
            inside += value == 0
        else:
            assert value == UNKNOWN, (x, y, value)
            outside += 1
    assert inside > 0 and outside > 12000


def test_a_return_ahead_marks_a_lethal_cell_at_its_odom_position(session):
    rig = session.rig
    grid = mark_and_wait(rig, OBSTACLE_X_M)
    centres = lethal_centres(grid)
    assert centres
    error = min(math.hypot(x - OBSTACLE_X_M, y) for x, y in centres)
    # The sector is +-0.05 rad at 0.39 m from the laser, about 4 cm wide.
    assert error <= POSITION_TOL_M, (error, centres)
    assert max(abs(y) for _, y in centres) <= 0.06, centres
    assert len(centres) <= 8, centres
    print(f'marked {len(centres)} lethal cells, nearest to x={OBSTACLE_X_M} is {error:.3f} m')


def test_cells_under_the_footprint_are_free_of_the_cars_own_body(session, profile):
    rig = session.rig
    grid = mark_and_wait(rig, OBSTACLE_X_M)
    fp = profile['footprint']
    pad = profile['local_costmap']['footprint_padding_m']
    values = []
    step = grid.info.resolution
    x = -fp['rear']
    while x <= fp['front']:
        y = -fp['right']
        while y <= fp['left']:
            values.append(rig.cell(x, y, grid))
            y += step
        x += step
    assert values and None not in values
    # Marked inflation from the obstacle 0.6 m ahead cannot reach: the nose is 0.3 m away
    # with a 0.25 m inflation radius, so the whole body area must be below inscribed.
    assert max(values) < INSCRIBED, sorted(set(values))
    assert LETHAL not in values
    print(f'footprint cell values: {sorted(set(values))} (pad {pad})')


def test_a_far_return_clears_the_cell(session):
    rig = session.rig
    mark_and_wait(rig, OBSTACLE_X_M)
    rig.mode = 'far'  # a finite return beyond the raytrace range
    rig.wait_for(lambda: rig.cell(OBSTACLE_X_M, 0.0) == 0, SETTLE_TIMEOUT_S, 'a cleared cell')
    assert rig.cell(OBSTACLE_X_M, 0.0) == 0


def test_a_no_return_ray_clears_the_cell(session):
    # The C1 convention for "no return" is checked on the car (A5 T5). The costmap is
    # configured with inf_is_valid, so an inf ray must clear like a long one.
    rig = session.rig
    mark_and_wait(rig, OBSTACLE_X_M)
    rig.mode = 'inf'
    rig.wait_for(lambda: rig.cell(OBSTACLE_X_M, 0.0) == 0, SETTLE_TIMEOUT_S, 'a cleared cell')
    assert LETHAL not in rig.grid.data


def test_the_published_footprint_is_the_profile_outline_with_padding(session, profile):
    # nav2 publishes the padded outline in the global frame (odom), at the current pose. The
    # car has not moved yet, so odom and base_link coincide.
    fp = profile['footprint']
    pad = profile['local_costmap']['footprint_padding_m']
    message = session.rig.footprint
    assert message.header.frame_id == 'odom'
    got = sorted((round(p.x, 4), round(p.y, 4)) for p in message.polygon.points)
    want = sorted((round(x, 4), round(y, 4)) for x, y in [
        (-fp['rear'] - pad, -fp['right'] - pad), (fp['front'] + pad, -fp['right'] - pad),
        (fp['front'] + pad, fp['left'] + pad), (-fp['rear'] - pad, fp['left'] + pad)])
    assert got == want


def test_the_window_follows_odom_and_keeps_what_it_marked(session):
    rig = session.rig
    grid = mark_and_wait(rig, OBSTACLE_X_M)
    origin_before = grid.info.origin.position.x
    rig.mode = None  # no scan while the car "moves", so the old return cannot be re-seen
    rig.wait_for(lambda: rig.cell(OBSTACLE_X_M, 0.0) == LETHAL, 5.0, 'a steady grid')
    rig.base_x = MOVE_M
    moved = rig.wait_for(
        lambda: rig.grid.info.origin.position.x - origin_before > 0.9 * MOVE_M and rig.grid,
        SETTLE_TIMEOUT_S, 'the window to move')
    shift = moved.info.origin.position.x - origin_before
    assert abs(shift - MOVE_M) <= 1.5 * moved.info.resolution, shift  # nav2 snaps the origin down a cell
    # The obstacle stays where it was marked in odom, and space the window has just reached
    # (beyond the old right edge at x = 2.95) is unobserved.
    assert rig.cell(OBSTACLE_X_M, 0.0, moved) == LETHAL
    assert rig.cell(3.5, 0.0, moved) == UNKNOWN
    print(f'window shifted {shift:.3f} m for a {MOVE_M} m move')
