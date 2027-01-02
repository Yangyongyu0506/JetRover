#!/usr/bin/env python3
"""Supply zero wheel angles for visualization when encoder angles are unavailable."""

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState


def main(args=None):
    rclpy.init(args=args)
    node = Node('wheel_rest_pose')
    try:
        names = node.declare_parameter('wheel_joints', Parameter.Type.STRING_ARRAY).value
        pose = JointState(name=list(names), position=[0.0] * len(names))
        publisher = node.create_publisher(JointState, 'joint_states', 1)

        def publish():
            pose.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(pose)

        # Continuous joints use /tf, so late subscribers need fresh timestamps.
        node.create_timer(0.1, publish)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
