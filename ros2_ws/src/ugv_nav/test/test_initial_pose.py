"""Check the frame conversion used by Cartographer's start_trajectory service."""

import math
import unittest

from geometry_msgs.msg import Pose, PoseWithCovarianceStamped
import rclpy
from ugv_nav.cartographer_initial_pose import InitialPose, planar, relative_pose


class InitialPoseTest(unittest.TestCase):
    """Cover maps whose frozen trajectory did not start at the origin."""

    def test_wait_for_map_pose(self):
        """Construct the real adapter and queue only valid map-frame poses."""
        rclpy.init(args=[])
        self.addCleanup(rclpy.try_shutdown)
        node = InitialPose()
        self.addCleanup(node.destroy_node)
        pose = PoseWithCovarianceStamped()
        pose.pose.pose.orientation.w = 1.
        pose.header.frame_id = 'odom'
        node.receive(pose)
        self.assertIsNone(node.pending)
        pose.header.frame_id = 'map'
        node.receive(pose)
        self.assertEqual(node.pending, (0., 0., 0.))
        self.assertIsNone(node.active)

    def test_reference_frame(self):
        """Rotate translation into the reference axes and wrap the yaw."""
        result = relative_pose((2., -1., math.pi / 2), (3., 2., -math.pi))
        for value, expected in zip(planar(result), (3., -1., math.pi / 2)):
            self.assertAlmostEqual(value, expected)

    def test_identity(self):
        """Start at the reference pose even if the map origin is offset."""
        reference = (8., -1., -1.3)
        self.assertEqual(planar(relative_pose(reference, reference)), (0., 0., 0.))

    def test_invalid_pose(self):
        """Reject non-finite positions and malformed orientation quaternions."""
        pose = Pose()
        pose.orientation.w = 0.
        with self.assertRaises(ValueError):
            planar(pose)
        pose.orientation.w = 1.
        pose.position.y = math.nan
        with self.assertRaises(ValueError):
            planar(pose)
