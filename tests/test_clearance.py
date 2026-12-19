"""D455 geometry and planner guard tests without ROS, Gazebo or a GPU."""
from pathlib import Path
import sys
from types import SimpleNamespace as Obj
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

PACKAGE = Path(__file__).resolve().parents[1] / 'src/front_arc_fly'
sys.path.insert(0, str(PACKAGE))
from frontarc.clearance import Blocked, DepthClearance
from frontarc.control import Control, Limits, stationary
from frontarc.planner import FrontArcPlanner, Pose


class Clearance(unittest.TestCase):
    def setUp(self):
        self.pose = Pose(np.array([0., 0., 1.]), np.zeros(3), np.eye(3))
        self.start = stationary(self.pose.position)
        self.goal = np.array([2.75, 0., 1.])
        self.planner = FrontArcPlanner(PACKAGE / 'models/lattice.npz', 1., 0.)
        self.nominal = self.planner.polynomial(self.start, stationary(self.goal), self.goal)
        self.projection = np.array([[447., 0., 423.5, 0.], [0., 447., 239.5, 0.], [0., 0., 1., 0.]])
        self.guard = DepthClearance(Limits(), 0., [.18, 0., .02])
        self.empty = np.full((480, 848), 6., dtype=np.float32)
        self.pillar = self.empty.copy()
        self.pillar[:, 374:474] = 1.15

    def observe(self, depth, generation=1):
        self.guard.observe(depth, self.projection, self.pose, self.pose.position, self.goal, generation)

    def segment(self, y=0.):
        end = stationary([2.75, y, 1.])
        return self.guard.segment(self.nominal, self.pose, self.start, self.goal, end, 1.)

    def test_clear_flight_keeps_network_primitive(self):
        self.observe(self.empty)
        path, aim = self.segment()
        self.assertIs(path, self.nominal)
        np.testing.assert_equal(aim, self.goal)

    def test_pillar_is_in_map_and_detour_respects_preferred_side(self):
        for sign in (-1, 1):
            self.observe(self.pillar, sign)
            self.assertLess(self.guard.gaps(np.array([1.33, 0.])), .04)
            self.assertFalse(self.guard.clear(self.nominal))
            path, aim = self.segment(sign)
            self.assertGreater(sign * aim[1], self.guard.required)
            # Initial heading is outside the turn cone, so rotate in place.
            np.testing.assert_allclose(path.get_position(1.), self.pose.position)
            for end in (self.pose.position, self.goal):
                approach = np.linspace(end[:2], aim[:2], 500)
                self.assertGreater(self.guard.gaps(approach).min(), self.guard.required)

    def test_remember_pillar_only_for_the_active_goal(self):
        self.observe(self.pillar)
        _, bend = self.segment(1.)
        self.observe(self.empty)
        self.assertFalse(self.guard.clear(self.nominal))
        np.testing.assert_equal(self.segment(-1.)[1], bend)
        self.observe(self.empty, generation=2)
        self.assertIs(self.segment()[0], self.nominal)

    def test_detour_brakes_at_the_same_bend_across_predictions(self):
        self.observe(self.pillar)
        _, aim = self.segment(1.)
        yaw = np.arctan2(aim[1], aim[0])
        self.pose = Pose(self.pose.position, np.zeros(3), Rotation.from_euler('z', yaw).as_matrix())
        self.observe(self.empty)
        path, _ = self.segment(1.)
        self.assertAlmostEqual(np.linalg.norm(path.get_velocity(path.duration / 2)), .6)
        initial = np.array([path.get_position(.5), path.get_velocity(.5), path.get_acceleration(.5)])
        updated, _ = self.guard.segment(self.nominal, self.pose, initial, self.goal,
                                        stationary(self.goal), 1.5)
        self.assertAlmostEqual(updated.duration, path.duration - .5)
        np.testing.assert_allclose(updated.get_position(updated.duration), aim, atol=1e-6)
        np.testing.assert_allclose(updated.get_velocity(updated.duration), 0., atol=1e-6)

    def test_thin_return_between_columns_survives_sampling(self):
        depth = self.empty.copy()
        depth[:, 423] = 1.15
        self.observe(depth)
        self.assertFalse(self.guard.clear(self.nominal))

    def test_hole_along_the_path_cannot_be_treated_as_free_space(self):
        depth = self.empty.copy()
        depth[205:275, 380:468] = 0.
        self.observe(depth)
        self.assertGreater(self.guard.valid.mean(), .95)
        with self.assertRaisesRegex(Blocked, 'missing depth'):
            self.segment()

    def test_no_route_holds_without_moving(self):
        ctrl = Control(Limits(), live=False)
        ctrl.odometry(self.pose, 1.)
        ctrl.start(1.)
        ctrl.set_goal(self.goal, 1.)
        self.observe(np.full_like(self.empty, 1.3), ctrl.generation)
        ctrl.accept(self.planner, ctrl.generation, stationary(self.goal), 1., 1.01,
                    clearance=self.guard)
        self.assertEqual((ctrl.stage, ctrl.reason), ('HOLD', 'no clear detour'))
        np.testing.assert_equal(ctrl.reference, self.start)
        self.assertIsNone(ctrl.goal)

    def test_stop_if_vehicle_or_goal_inside_margin(self):
        for i, depth in enumerate((.38, 2.40)):
            self.observe(np.full_like(self.empty, depth), i)
            with self.assertRaisesRegex(Blocked, 'too close'):
                self.segment()

    def test_require_matching_d455_calibration(self):
        header = Obj(frame_id='camera_depth_optical_frame')
        msg = Obj(header=header, width=848, height=480, step=1696, is_bigendian=False,
                  encoding='16UC1', data=np.full((480, 848), 6000, np.uint16).tobytes())
        info = Obj(header=header, width=848, height=480, p=self.projection)
        for calibration in [None, Obj(**dict(vars(info), width=640)),
                            Obj(**dict(vars(info), header=Obj(frame_id='color'))),
                            Obj(**dict(vars(info), p=np.zeros(12)))]:
            with self.assertRaisesRegex(ValueError, 'D455'):
                self.planner.predict(None, msg, self.pose, self.start, self.goal, .65,
                                     clearance=self.guard, calibration=calibration,
                                     origin=self.pose.position, generation=1)


if __name__ == '__main__':
    unittest.main()
