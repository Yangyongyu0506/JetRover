"""ROS 2 shadow odometry. The serial driver remains the only chassis TF authority."""

from functools import partial
import gc
import json
from math import cos, isfinite, sin
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import yaml

from .offline import TOPICS
from .online import OnlineFusion
from .stream import EXTRINSICS, HEALTH, SCAN


def config(package):
    return Path(get_package_share_directory(package))/'config'


def odometry(raw, row):
    """Publish the corrected pose and the instantaneous, unmodified chassis velocity."""
    out = Odometry()
    out.header, out.child_frame_id = raw.header, raw.child_frame_id
    p = out.pose.pose
    p.position.x, p.position.y = float(row['adaptive_x']), float(row['adaptive_y'])
    p.orientation.z, p.orientation.w = sin(row['adaptive_yaw']/2), cos(row['adaptive_yaw']/2)
    # Engineering priors only. A delayed pose correction is not a velocity impulse.
    out.pose.covariance = raw.pose.covariance
    out.twist = raw.twist
    return out


class FusionNode(Node):
    def __init__(self):
        super().__init__('adaptive_odometry')

        def path(key, default):
            value = self.declare_parameter(key, str(default)).value
            return Path(value or default).expanduser()

        policy = path('config', config('ugv_localization')/'adaptive.yaml')
        cfg = yaml.safe_load(policy.read_text())
        rectified = path('rectified', config('ugv_oak')/cfg['camera']/'rectified.json')
        settings = path('settings', config('ugv_vins')/'vio.yaml')
        laser = self.declare_parameter('laser_offset_ms', float(cfg['first_ray_laser_ms'])).value
        if not isfinite(laser):
            raise ValueError('Expected finite laser_offset_ms')
        cfg['first_ray_laser_ms'] = laser
        self.engine = OnlineFusion(cfg, rectified, settings)
        self.output = self.create_publisher(Odometry, 'odom/fused', 5)
        self.diagnostics = self.create_publisher(String, 'odom/fusion_status', 5)
        topics = {topic: Odometry for topic in TOPICS}
        topics.update({SCAN: LaserScan, HEALTH: String, EXTRINSICS: TFMessage})
        latched = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # At 50 Hz this absorbs a short burst without expanding the 250 ms age gate.
        chassis = QoSProfile(depth=12, reliability=ReliabilityPolicy.BEST_EFFORT)
        profiles = {EXTRINSICS: latched, '/odom/raw': chassis}
        for topic, kind in topics.items():
            qos = profiles.get(topic, qos_profile_sensor_data)
            self.create_subscription(kind, topic.lstrip('/'), partial(self.receive, topic), qos)
        self.create_timer(.2, self.report)
        # Complete lazy imports and collect startup objects before the first 20 ms cycle.
        odometry(Odometry(), dict(adaptive_x=0., adaptive_y=0., adaptive_yaw=0.))
        gc.collect()
        self.get_logger().info(
            f'Shadow fusion enabled, no TF. LD06 first ray {laser:+g} ms, '
            f'VINS {cfg["offset_ms"]["vins"]:+g} ms, td {self.engine.stream.td:.9f} s')

    def receive(self, topic, msg):
        row = self.engine.receive(topic, msg, self.get_clock().now().nanoseconds)
        if row is not None:
            self.output.publish(odometry(msg, row))

    def report(self):
        status = self.engine.status(self.get_clock().now().nanoseconds)
        self.diagnostics.publish(String(data=json.dumps(status, allow_nan=False,
                                                       separators=(',', ':'))))
        if status['base']['reason'] in ('missing', 'stale'):
            self.get_logger().warning('Waiting for fresh chassis odometry. No extrapolation.',
                                      throttle_duration_sec=5.)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = FusionNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
