"""Validate assumptions shared by both Rover localization experiments."""

from pathlib import Path
import unittest

import yaml


class ProfileTest(unittest.TestCase):
    """Check interface and geometry constraints across Nav2 plugins."""

    def setUp(self):
        """Load the same YAML used by the navigation launch files."""
        path = Path(__file__).resolve().parents[1] / 'config' / 'nav2.yaml'
        self.data = yaml.safe_load(path.read_text())

    def test_frames(self):
        """Use only the public odometry interface and require a user pose."""
        amcl = self.data['amcl']['ros__parameters']
        self.assertFalse(amcl['set_initial_pose'])
        self.assertTrue(amcl['always_reset_initial_pose'])
        self.assertEqual(amcl['base_frame_id'], 'base_footprint')
        self.assertEqual(amcl['odom_frame_id'], 'odom')
        self.assertEqual(amcl['global_frame_id'], 'map')
        self.assertEqual(amcl['scan_topic'], '/scan')
        for node in ('bt_navigator', 'velocity_smoother'):
            self.assertEqual(self.data[node]['ros__parameters']['odom_topic'], '/odom')

    def test_costmaps(self):
        """Match physical clearance, inflation and the controller's cost model."""
        local = self.data['local_costmap']['local_costmap']['ros__parameters']
        glob = self.data['global_costmap']['global_costmap']['ros__parameters']
        self.assertEqual((glob['global_frame'], local['global_frame']), ('map', 'odom'))
        self.assertTrue(glob['static_layer']['map_subscribe_transient_local'])
        self.assertEqual(local['obstacle_layer'], glob['obstacle_layer'])
        self.assertEqual(local['inflation_layer'], glob['inflation_layer'])
        for grid in (glob, local):
            self.assertEqual(grid['robot_base_frame'], 'base_footprint')
            self.assertEqual(grid['robot_radius'] + grid['footprint_padding'], .19)
            self.assertEqual(grid['obstacle_layer']['scan']['topic'], '/scan')
        rpp = self.data['controller_server']['ros__parameters']['FollowPath']
        layer = local['inflation_layer']
        self.assertEqual(rpp['inflation_cost_scaling_factor'], layer['cost_scaling_factor'])
        self.assertLessEqual(rpp['cost_scaling_dist'], layer['inflation_radius'])

    def test_navigation(self):
        """Keep Humble BT IDs and constrain the controller to the drive limits."""
        planner = self.data['planner_server']['ros__parameters']
        control = self.data['controller_server']['ros__parameters']
        smoother = self.data['velocity_smoother']['ros__parameters']
        self.assertEqual(planner['planner_plugins'], ['GridBased'])
        self.assertFalse(planner['GridBased']['allow_unknown'])
        self.assertLessEqual(planner['GridBased']['tolerance'],
                             control['general_goal_checker']['xy_goal_tolerance'])
        self.assertEqual(control['controller_plugins'], ['FollowPath'])
        rpp = control['FollowPath']
        self.assertTrue(rpp['use_collision_detection'])
        self.assertLessEqual(rpp['desired_linear_vel'], smoother['max_velocity'][0])
        self.assertLessEqual(rpp['rotate_to_heading_angular_vel'], smoother['max_velocity'][2])
        self.assertEqual(smoother['max_velocity'][1], 0.)
        self.assertEqual(smoother['min_velocity'][1], 0.)
        self.assertGreaterEqual(smoother['smoothing_frequency'], control['controller_frequency'])
