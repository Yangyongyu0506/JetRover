"""Initialize Cartographer pure localization from a map-frame pose."""

import math

from cartographer_ros_msgs.msg import StatusCode, TrajectoryStates
from cartographer_ros_msgs.srv import FinishTrajectory, GetTrajectoryStates
from cartographer_ros_msgs.srv import StartTrajectory, TrajectoryQuery
from geometry_msgs.msg import Pose, PoseWithCovarianceStamped
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def planar(pose):
    """Validate a ROS pose and extract x, y and heading for the 2D trajectory."""
    p, q = pose.position, pose.orientation
    if not all(map(math.isfinite, (p.x, p.y, p.z, q.x, q.y, q.z, q.w))):
        raise ValueError('Non-finite pose')
    if abs(math.hypot(q.x, q.y, q.z, q.w) - 1.) > 1.e-3:
        raise ValueError('Expected a unit quaternion')
    return p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def relative_pose(reference, target):
    """Return inverse(map_T_reference) * map_T_target in Cartographer's frame."""
    x, y, yaw = reference
    dx, dy = target[0] - x, target[1] - y
    c, s = math.cos(yaw), math.sin(yaw)
    result = Pose()
    result.position.x = c * dx + s * dy
    result.position.y = -s * dx + c * dy
    result.orientation.z = math.sin((target[2] - yaw) / 2)
    result.orientation.w = math.cos((target[2] - yaw) / 2)
    return result


class InitialPose(Node):
    """Serialize requests so only one live localization trajectory owns the sensors."""

    def __init__(self):
        """Retain the latest pose while the frozen graph and services load."""
        super().__init__('cartographer_initial_pose')
        self.directory = self.declare_parameter('configuration_directory', '').value
        self.basename = self.declare_parameter('configuration_basename', '').value
        self.pending = None
        self.active = None
        # Service completions must run while the timer awaits their futures.
        group = MutuallyExclusiveCallbackGroup()
        self.services = {
            srv: self.create_client(srv, name, callback_group=group)
            for srv, name in (
                (GetTrajectoryStates, 'get_trajectory_states'),
                (TrajectoryQuery, 'trajectory_query'),
                (FinishTrajectory, 'finish_trajectory'),
                (StartTrajectory, 'start_trajectory'),
            )
        }
        self.create_subscription(PoseWithCovarianceStamped, 'initialpose', self.receive, 1)
        self.create_timer(0.1, self.initialize)
        self.get_logger().info('Waiting for /initialpose in map')

    def receive(self, msg):
        """Ignore invalid input without interrupting an existing trajectory."""
        if msg.header.frame_id != 'map':
            self.get_logger().error('Expected /initialpose in map')
            return
        try:
            self.pending = planar(msg.pose.pose)
        except ValueError as error:
            self.get_logger().error(str(error))

    async def call(self, srv, **fields):
        """Check the Cartographer status in addition to transport success."""
        response = await self.services[srv].call_async(srv.Request(**fields))
        if response.status.code != StatusCode.OK:
            raise RuntimeError(f'{srv.__name__}: {response.status.message}')
        return response

    async def initialize(self):
        """Start relative to a frozen trajectory, replacing only our previous one."""
        if self.pending is None or not all(c.service_is_ready() for c in self.services.values()):
            return
        target, self.pending = self.pending, None
        try:
            states = (await self.call(GetTrajectoryStates)).trajectory_states
            pairs = dict(zip(states.trajectory_id, states.trajectory_state))
            frozen = [i for i, state in pairs.items() if state == TrajectoryStates.FROZEN]
            live = [i for i, state in pairs.items() if state == TrajectoryStates.ACTIVE]
            if not frozen or any(i != self.active for i in live):
                raise RuntimeError('Expected a frozen map with no other active trajectory')
            # StartTrajectory uses time zero, which selects the first global node
            # of the reference trajectory, not necessarily the map origin.
            ref = min(frozen)
            nodes = (await self.call(TrajectoryQuery, trajectory_id=ref)).trajectory
            if not nodes or nodes[0].header.frame_id != 'map':
                raise RuntimeError('Missing frozen trajectory poses in map')
            pose = relative_pose(planar(nodes[0].pose), target)
            if self.active in live:
                await self.call(FinishTrajectory, trajectory_id=self.active)
                self.active = None
            result = await self.call(
                StartTrajectory, configuration_directory=self.directory,
                configuration_basename=self.basename, use_initial_pose=True,
                relative_to_trajectory_id=ref, initial_pose=pose)
            self.active = result.trajectory_id
            self.get_logger().info(f'Localizing trajectory {self.active} on frozen graph {ref}')
        except (RuntimeError, ValueError) as error:
            self.get_logger().error(f'Failed to set /initialpose: {error}')


def main(args=None):
    """Run the initial pose adapter."""
    rclpy.init(args=args)
    node = InitialPose()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
