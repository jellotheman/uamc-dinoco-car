"""Sim-only traffic light scheduler.

Reads the lamp visual ids from the world's scene info once Gazebo is up,
switches lamps with the `visual_config` service on the manifest's schedule and
publishes the lit state on `/sim/signal_truth` (`SignalObservation`, source
TRUTH). Nothing that drives reads it; the sim truth observer and the scorer do.

Switching a lamp is a service call that takes a few tenths of a second, so it
runs on a worker thread. The published state is the state that has been
applied (what the camera will show from the next frame), with `state_since` the
sim time the change was confirmed; before the first change it is UNKNOWN.
"""
import json
import queue
import threading

import rclpy
from rclpy.node import Node
from uamc_interfaces.msg import ObservationMeta, SignalObservation, SignalState
from uamc_sim_guard import require_simulation

from uamc_sim.course_world import COLOURS, LAMP_OFF, lamp_visual, signal_model
from uamc_sim.light_schedule import parse_schedule, SignalBank

TOPIC = '/sim/signal_truth'
SOURCE_ID = 'sim_light_scheduler'
STATE_CODES = {None: SignalState.UNKNOWN, 'red': SignalState.RED,
               'yellow': SignalState.YELLOW, 'green': SignalState.GREEN}
LIT = {'red': (1.0, 0.0, 0.0), 'yellow': (1.0, 1.0, 0.0), 'green': (0.0, 1.0, 0.0)}


def lamp_colours(colour, lit):
    """(ambient/diffuse rgb, emissive rgb) of a lamp."""
    if lit:
        return LIT[colour], LIT[colour]
    return LAMP_OFF[colour], (0.0, 0.0, 0.0)


class GzLamps:
    """Lamp control through gz-transport (python bindings from the ROS gz vendor packages)."""

    def __init__(self, world, signal_ids, timeout_ms=3000):
        from gz.transport13 import Node as GzNode
        self._node = GzNode()
        self._world = world
        self._timeout = timeout_ms
        self._signals = list(signal_ids)
        self._ids = {}
        self._lit = {}

    def resolve(self):
        """Look the lamp visual ids up; False while the world is not ready."""
        from gz.msgs10.empty_pb2 import Empty
        from gz.msgs10.scene_pb2 import Scene
        ok, scene = self._node.request(
            f'/world/{self._world}/scene/info', Empty(), Empty, Scene, self._timeout)
        if not ok:
            return False
        found = {}
        for model in scene.model:
            for link in model.link:
                for visual in link.visual:
                    found[(model.name, visual.name)] = visual.id
        ids = {}
        for sid in self._signals:
            for colour in COLOURS:
                key = (signal_model(sid), lamp_visual(colour))
                if key not in found:
                    return False
                ids[(sid, colour)] = found[key]
        self._ids = ids
        return True

    def show(self, signal_id, state):
        """Light `state`'s lamp of the head and darken the others; True when applied."""
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.visual_pb2 import Visual
        done = True
        for colour in COLOURS:
            lit = colour == state
            if self._lit.get((signal_id, colour)) == lit:
                continue
            rgb, emissive = lamp_colours(colour, lit)
            request = Visual()
            request.id = self._ids[(signal_id, colour)]
            request.name = lamp_visual(colour)
            for field, value in ((request.material.ambient, rgb), (request.material.diffuse, rgb),
                                 (request.material.emissive, emissive)):
                field.r, field.g, field.b, field.a = (*value, 1.0)
            ok, reply = self._node.request(
                f'/world/{self._world}/visual_config', request, Visual, Boolean, self._timeout)
            if ok and reply.data:
                self._lit[(signal_id, colour)] = lit
            else:
                done = False
        return done


class LightScheduler(Node):
    def __init__(self):
        super().__init__('sim_light_scheduler')
        self.declare_parameter('session_file', '')
        self.declare_parameter('snapshot_json', '')
        self.declare_parameter('scene_manifest', '')
        require_simulation('sim light scheduler', self.get_parameter('session_file').value,
                           self.get_parameter('use_sim_time').value)
        snapshot = json.load(open(self.get_parameter('snapshot_json').value))
        manifest = json.load(open(self.get_parameter('scene_manifest').value))
        schedules = {sid: parse_schedule(spec) for sid, spec in manifest['signals'].items()}
        movements = {s['id']: [m['id'] for m in s['movements']] for s in snapshot['signals']}
        self.bank = SignalBank(schedules, movements)
        self.lamps = GzLamps(manifest['world'], movements)
        self.lock = threading.Lock()
        self.requests = queue.Queue()
        self.start_s = None
        self.stopping = False
        self.publisher = self.create_publisher(SignalObservation, TOPIC, 10)
        self.create_timer(0.05, self.tick)
        self.create_timer(0.1, self.publish)
        self.worker = threading.Thread(target=self.work, daemon=True)
        self.worker.start()

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def work(self):
        while not self.stopping and not self.lamps.resolve():
            threading.Event().wait(0.5)
        with self.lock:
            self.start_s = self.now_s()
        self.get_logger().info('Lamp entities found; light schedules started')
        while not self.stopping:
            try:
                signal_id, state = self.requests.get(timeout=0.2)
            except queue.Empty:
                continue
            while not self.stopping and not self.lamps.show(signal_id, state):
                threading.Event().wait(0.2)
            with self.lock:
                self.bank.confirm(signal_id, state, self.now_s() - self.start_s)

    def tick(self):
        with self.lock:
            if self.start_s is None:
                return
            for change in self.bank.tick(self.now_s() - self.start_s):
                self.requests.put(change)

    def publish(self):
        with self.lock:
            start = self.start_s
            rows = self.bank.applied()
        message = SignalObservation()
        message.header.stamp = self.get_clock().now().to_msg()
        message.meta.source = ObservationMeta.SOURCE_TRUTH
        message.meta.source_id = SOURCE_ID
        message.meta.valid = start is not None
        message.meta.reason = '' if start is not None else 'lamps not resolved yet'
        for movement_id, signal_id, state, since in rows:
            item = SignalState()
            item.movement_id = movement_id
            item.signal_id = signal_id
            item.state = STATE_CODES[state]
            item.confidence = 1.0 if state else 0.0
            if state is not None:
                stamp = rclpy.time.Time(seconds=start + since).to_msg()
                item.state_since = stamp
            message.signals.append(item)
        self.publisher.publish(message)

    def stop(self):
        self.stopping = True


def main():
    rclpy.init()
    node = LightScheduler()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
