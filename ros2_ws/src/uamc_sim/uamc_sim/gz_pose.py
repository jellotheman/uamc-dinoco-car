"""Moving the simulated car with Gazebo's set_pose service (test and smoke scripts only)."""
import math


class GzPose:
    """set_pose through gz-transport, fast enough to move the car in small steps."""

    def __init__(self, world='practice'):
        from gz.transport13 import Node as GzNode
        self.node = GzNode()
        self.service = f'/world/{world}/set_pose'

    def __call__(self, x, y, yaw, z=0.052):
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.pose_pb2 import Pose
        request = Pose()
        request.name = 'uamc'
        request.position.x, request.position.y, request.position.z = x, y, z
        request.orientation.z, request.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        ok, reply = self.node.request(self.service, request, Pose, Boolean, 1000)
        if not (ok and reply.data):
            raise RuntimeError('set_pose failed')
