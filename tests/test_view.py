"""Offline RViz point-cloud, camera-axis and fixed goal-altitude checks."""
import sys
import unittest
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

PACKAGE = Path(__file__).resolve().parents[1] / 'src/front_arc_fly'
sys.path.insert(0, str(PACKAGE))
from frontarc.control import Control, Limits, stationary
from frontarc.planner import Pose
from frontarc.poly_solver import Poly5Solver
from frontarc.visual import depth_to_map, nearest_pose, trajectory_points


def pose(z=5., yaw=0.):
    return Pose(np.array([8., -2., z]), np.zeros(3),
                Rotation.from_euler('z', yaw, degrees=True).as_matrix())


class View(unittest.TestCase):
    projection = [2., 0., 1., 0., 0., 2., 1., 0., 0., 0., 1., 0.]

    def test_camera_axes_and_valid_samples(self):
        depth = np.array([[0., 2., np.nan], [2., 2., 2.], [np.inf, 2., 9.]])
        points = depth_to_map(depth, self.projection, pose(), 0., np.zeros(3), stride=1)
        np.testing.assert_allclose(points, [[10, -2, 6], [10, -1, 5], [10, -2, 5],
                                            [10, -3, 5], [10, -2, 4]])
        with self.assertRaises(ValueError):
            depth_to_map(depth, np.zeros(12), pose(), 0., np.zeros(3))

    def test_downward_pitch_and_rotated_mount(self):
        depth = np.zeros((3, 3))
        depth[1, 1] = 2.
        points = depth_to_map(depth, self.projection, pose(yaw=90), 30., [.1, .2, -.1], stride=1)
        np.testing.assert_allclose(points, [[7.8, -1.9 + np.sqrt(3), 3.9]], atol=1e-7)

    def test_848_depth_sampling_and_timestamps(self):
        points = depth_to_map(np.full((480, 848), 2.), self.projection, pose(), 0., np.zeros(3))
        self.assertEqual(points.shape, (6360, 3))
        history = [(2., pose()), (2.07, pose(z=4.95))]
        self.assertIs(nearest_pose(history, 2.06, .1), history[1][1])
        self.assertIsNone(nearest_pose(history, 2.2, .1))
        self.assertIsNone(nearest_pose([], 2., .1))

    def test_path_shows_planned_height_profile(self):
        start, end = np.array([8., -2., 5.]), np.array([9., -2., 5.1])
        poly = Poly5Solver(*stationary(start), *stationary(end), 2.5)
        samples = trajectory_points(poly)
        self.assertEqual(samples.shape, (64, 3))
        np.testing.assert_allclose(samples[[0, -1]], [start, end])
        self.assertGreater(samples[32, 2], 5.)

    def test_live_goals_reuse_takeoff_height_even_after_drift(self):
        c = Control(Limits(), True)
        c.odometry(pose(5.06), 1.)
        c.state(True, True, 'OFFBOARD', 1.)
        c.air(True, 1.)
        for height in (None, np.nan, 1.):
            with self.assertRaises(ValueError):
                c.start(1., flight_z=height)
        c.start(1., flight_z=5.)  # ground map z=4
        for x in [7., 8.1, 11.1]:
            with self.assertRaises(ValueError):
                c.set_goal(np.array([x, -2., 0.]), 1.01, planar=True)
        c.set_goal(np.array([9., -2., 0.]), 1.01, planar=True)
        np.testing.assert_allclose(c.goal, [9., -2., 5.])
        with self.assertRaises(ValueError):
            c.set_goal(np.array([10., -2., 0.]), 1.02, planar=True)
        c.odometry(pose(4.94), 1.05)
        c.hold('test')
        c.set_goal(np.array([10., -2., 0.]), 1.06, planar=True)
        np.testing.assert_allclose(c.goal, [10., -2., 5.])

    def test_display_topics_and_qos(self):
        config = yaml.safe_load((PACKAGE/'config/frontarc.rviz').read_text())['Visualization Manager']
        self.assertEqual(config['Global Options']['Fixed Frame'], 'map')
        self.assertEqual(config['Views']['Current']['Target Frame'], 'frontarc_center')
        goals = [t['Topic']['Value'] for t in config['Tools'] if t['Class'].endswith('/SetGoal')]
        self.assertEqual(goals, ['/goal_pose'])
        displays = {d['Topic']['Value']: d for d in config['Displays'] if 'Topic' in d and d['Enabled']}
        cloud = displays['/frontarc/depth_points']
        self.assertEqual(cloud['Topic']['Reliability Policy'], 'Best Effort')
        self.assertEqual(cloud['Color Transformer'], 'AxisColor')
        self.assertEqual(cloud['Decay Time'], 2)
        path = displays['/frontarc/best_traj_visual']
        self.assertEqual(path['Color Transformer'], 'FlatColor')
        self.assertEqual(path['Topic']['Reliability Policy'], 'Reliable')
        self.assertIn('/frontarc/markers', displays)
        image = displays['/camera/camera/depth/image_rect_raw']
        self.assertEqual(image['Class'], 'front_arc_fly/DepthImage')
        self.assertEqual(image['Topic']['Reliability Policy'], 'Best Effort')


if __name__ == '__main__':
    unittest.main()
