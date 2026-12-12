"""A camera looking straight down at the course floor in a running Gazebo world (T8g; test/smoke only).

It checks what the live renderer shows, which `topdown` (reading the SDF) cannot: texture orientation,
tile seams and the paint's brightness. A static camera model is spawned at a height above a course
point, one frame is read over gz-transport (no ROS bridge needed), and its bright paint is compared
with the organiser's drawing on the same ground grid (`topdown.paint_agreement`).

The camera's pose is roll 0, pitch +90 deg, yaw +90 deg, so the image is a map: up is course +y, right
is course +x. A pinhole camera over flat ground maps pixels to ground linearly, `2 h tan(hfov / 2) / W`
metres per pixel.
"""
import math
import threading

import numpy as np

from uamc_sim import topdown

HEIGHT_M = 2.0
HFOV_RAD = 1.0
SIZE_PX = 1024
MODEL_PREFIX = 'floor_check_'


def ground_grid(x, y, height_m=HEIGHT_M, hfov_rad=HFOV_RAD, size_px=SIZE_PX):
    """The course-frame grid the camera's image covers, one grid pixel per image pixel."""
    half = height_m * math.tan(hfov_rad / 2)
    return topdown.Grid(x - half, y - half, x + half, y + half, 2000.0 * half / size_px)


def camera_sdf(name, x, y, topic, height_m=HEIGHT_M, hfov_rad=HFOV_RAD, size_px=SIZE_PX):
    return f'''<sdf version="1.9"><model name="{name}"><static>true</static>
<pose>{x:.6f} {y:.6f} {height_m:.6f} 0 {math.pi / 2:.9f} {math.pi / 2:.9f}</pose>
<link name="link"><sensor name="camera" type="camera"><topic>{topic}</topic><update_rate>5</update_rate>
<always_on>true</always_on><camera><horizontal_fov>{hfov_rad:.9f}</horizontal_fov>
<image><width>{size_px}</width><height>{size_px}</height><format>R8G8B8</format></image>
<clip><near>0.1</near><far>{height_m * 3:.3f}</far></clip></camera></sensor></link></model></sdf>'''


class FloorCamera:
    """Spawn downward cameras into the running world and read one frame from each."""

    def __init__(self, world='practice'):
        from gz.transport13 import Node as GzNode
        self.node = GzNode()
        self.world = world

    def spawn(self, name, x, y, topic):
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.entity_factory_pb2 import EntityFactory
        request = EntityFactory()
        request.sdf = camera_sdf(name, x, y, topic)
        ok, reply = self.node.request(f'/world/{self.world}/create', request, EntityFactory, Boolean, 5000)
        if not (ok and reply.data):
            raise RuntimeError(f'Could not spawn {name}')

    def remove(self, name):
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.entity_pb2 import Entity
        request = Entity()
        request.name = name
        request.type = Entity.MODEL
        self.node.request(f'/world/{self.world}/remove', request, Entity, Boolean, 5000)

    def frame(self, topic, timeout_s=30.0, skip=2):
        """BGR image of the topic's (skip + 1)-th frame: the first frames can predate the textures."""
        from gz.msgs10.image_pb2 import Image
        done = threading.Event()
        frames = []

        def on_image(message):
            if done.is_set():
                return
            frames.append(message)
            if len(frames) > skip:
                done.set()
        if not self.node.subscribe(Image, topic, on_image):
            raise RuntimeError(f'Cannot subscribe to {topic}')
        try:
            if not done.wait(timeout_s):
                raise TimeoutError(f'No image on {topic} after {timeout_s} s')
        finally:
            self.node.unsubscribe(topic)
        message = frames[-1]
        rgb = np.frombuffer(message.data, np.uint8).reshape(message.height, message.width, 3)
        return rgb[:, :, ::-1].copy()

    def look(self, label, x, y):
        """(image, grid) of the floor around course point (x, y)."""
        name, topic = MODEL_PREFIX + label, f'/uamc/floor_check/{label}'
        self.spawn(name, x, y, topic)
        try:
            return self.frame(topic), ground_grid(x, y)
        finally:
            self.remove(name)


def agreement(image, grid, asset=None):
    return topdown.paint_agreement(topdown.paint_mask(image), topdown.drawn_mask(grid, asset))
