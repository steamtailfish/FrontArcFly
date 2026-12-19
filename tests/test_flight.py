import sys
from pathlib import Path
from types import SimpleNamespace as Obj
import unittest
import numpy as np
import yaml
from scipy.spatial.transform import Rotation

PACKAGE = Path(__file__).resolve().parents[1] / 'src/front_arc_fly'
sys.path.insert(0, str(PACKAGE))
from frontarc.clearance import DepthClearance
from frontarc.control import Control, Limits, stationary
from frontarc.planner import Pose, FrontArcPlanner, from_mavros, prepare_depth, decode_depth_image
from frontarc.engine import SHAPES

MODELS = PACKAGE / 'models'


def image(data, encoding='16UC1', padding=0):
    return Obj(encoding=encoding, height=data.shape[0], width=data.shape[1] - padding,
               is_bigendian=int(data.dtype.byteorder == '>'), step=data.strides[0],
               data=data.tobytes())


def pose(x=0):
    return Pose(np.array([x, 0., 1.]), np.zeros(3), np.eye(3))


class Sensors(unittest.TestCase):
    def test_body_flu_to_map_enu(self):
        msg = Obj(header=Obj(frame_id='map'), child_frame_id='base_link',
                  pose=Obj(pose=Obj(position=Obj(x=1, y=2, z=3),
                                    orientation=Obj(x=0, y=0, z=0.707107, w=0.707107))),
                  twist=Obj(twist=Obj(linear=Obj(x=1, y=0, z=0))))
        np.testing.assert_allclose(from_mavros(msg).velocity, [0, 1, 0], atol=1e-6)
        msg.pose.pose.orientation.w = np.nan
        with self.assertRaises(ValueError):
            from_mavros(msg)
        msg.child_frame_id = 'map'
        with self.assertRaises(ValueError):
            from_mavros(msg)

    def test_depth_units_stride_endian(self):
        a = image(np.full((96, 162), 2500, dtype='>u2'), padding=2)
        b = image(np.full((96, 160), 2.5, dtype=np.float32), '32FC1')
        np.testing.assert_equal(decode_depth_image(a), 2.5)
        np.testing.assert_equal(prepare_depth(a, 0.65), prepare_depth(b, 0.65))
        a.data = b''
        with self.assertRaises(ValueError):
            prepare_depth(a, 0.65)

    def test_invalid_center(self):
        d = np.ones((96, 160), dtype=np.float32)
        d[32:64, 52:108] = np.inf
        with self.assertRaises(ValueError):
            prepare_depth(image(d, '32FC1'), 0.65)

    def test_config(self):
        config = yaml.safe_load((PACKAGE/'config/orin_nx.yaml').read_text())
        params = {**config['/**']['ros__parameters'], **config['frontarc']['ros__parameters']}
        for name in ('odom_topic', 'depth_topic', 'pitch_angle_deg', 'camera_info_topic', 'camera_offset_flu'):
            params.pop(name)
        self.assertEqual(Limits(**params), Limits())
        with self.assertRaises(ValueError):
            Limits(speed=float('nan'))

    def test_shapes(self):
        with np.load(MODELS/'reference.npz') as ref:
            self.assertEqual({k: v.shape for k, v in ref.items()}, SHAPES)


class Flight(unittest.TestCase):
    def setUp(self):
        self.planner = FrontArcPlanner(MODELS/'lattice.npz', 1., 0.)
        self.c = Control(Limits(), True)
        self.c.odometry(pose(), 1)
        self.goal = np.array([1.5, 0., 1.])

    def enter(self):
        self.c.state(True, True, 'OFFBOARD', 1)
        self.c.air(True, 1)
        self.c.start(1, flight_z=1.)
        self.assertEqual(self.c.stage, 'HOLD')

    def test_idle_and_interlocks(self):
        self.assertIsNone(self.c.tick(1))
        for armed, airborne, mode in [(False, True, 'OFFBOARD'), (True, False, 'OFFBOARD'),
                                      (True, True, 'POSCTL')]:
            self.c.state(True, armed, mode, 1)
            self.c.air(airborne, 1)
            with self.assertRaises(ValueError):
                self.c.start(1)

    def test_reject_goals_and_fix_altitude(self):
        self.enter()
        for x, z in [(0, 1), (-1, 1), (3.1, 1), (1, 2), (np.nan, 1)]:
            with self.assertRaises(ValueError):
                self.c.set_goal(np.array([x, 0., z]), 1.02)
        self.c.set_goal(np.array([1., 0., 0.]), 1.02, planar=True)
        self.assertAlmostEqual(self.c.goal[2], 1.)

    def test_keep_steady_takeoff_height_through_planner_handoff(self):
        self.c.state(True, True, 'OFFBOARD', 1)
        self.c.air(True, 1)
        self.c.start(1, flight_z=1.05)
        self.assertAlmostEqual(self.c.reference[0, 2], 1.05)
        self.assertAlmostEqual(self.c.pose.position[2], 1.)
        self.c.hold('operator hold')
        self.assertAlmostEqual(self.c.reference[0, 2], 1.)

    def test_old_future_after_cancel(self):
        self.enter()
        self.c.set_goal(self.goal, 1.02)
        token = self.c.generation
        self.c.hold('cancel')
        self.c.set_goal(self.goal, 1.03)
        self.c.accept(self.planner, token, stationary(self.goal), 1.02, 1.04)
        self.assertIsNone(self.c.poly)

    def test_rviz_primitive_ends_level_with_nonzero_network_pitch(self):
        self.enter()
        self.c.set_goal(self.goal, 1.01, planar=True)
        end = np.array([[4., 1., 3.], [0., 0., .3], [0., 0., .1]])
        self.c.accept(self.planner, self.c.generation, end, 1.01, 1.02)
        poly = self.c.poly
        self.assertGreater(poly.get_position(poly.duration)[1], 0.)
        np.testing.assert_allclose(poly.get_position(np.linspace(0., poly.duration, 60)[:, None])[:, 2], 1.)
        self.assertEqual(end[0, 2], 3.)

    def test_camera_loss_latches_hold(self):
        self.enter()
        self.c.set_goal(self.goal, 1.02)
        self.c.accept(self.planner, self.c.generation, stationary(self.goal), 1.02, 1.04)
        self.assertEqual(self.c.stage, 'TRACK')
        for now in [1.06, 1.16, 1.26]:
            self.c.odometry(pose(), now)
            self.assertIsNotNone(self.c.tick(now))
        self.assertEqual(self.c.stage, 'HOLD')
        self.assertIsNone(self.c.goal)
        self.assertIsNone(self.c.tick(1.5))

    def test_pilot_takeover_and_odom_reset(self):
        self.enter()
        self.c.state(True, True, 'POSCTL', 1.05)
        self.assertIsNone(self.c.tick(1.06))
        self.enter()
        self.c.odometry(pose(0.5), 1.07)
        self.assertIsNone(self.c.tick(1.08))

    def test_odom_stale(self):
        self.enter()
        self.c.tick(1.12)
        self.assertIsNone(self.c.tick(1.21))
        self.assertEqual(self.c.stage, 'IDLE')

    def test_plan_rejected(self):
        self.enter()
        self.c.set_goal(self.goal, 1.02)
        self.c.accept(self.planner, self.c.generation, np.full((3, 3), np.nan), 1.02, 1.04)
        self.assertEqual(self.c.stage, 'HOLD')
        self.assertIsNone(self.c.goal)

    def test_goal_plane(self):
        self.enter()
        self.c.set_goal(np.array([.4, 0., 1.]), 1.02)
        self.c.odometry(pose(.25), 1.04)
        self.c.odometry(Pose(np.array([.41, .31, 1.]), np.zeros(3), np.eye(3)), 1.06)
        self.c.tick(1.07)
        self.assertEqual(self.c.reason, 'passed goal plane')

    def test_dead_heartbeat(self):
        self.enter()
        for i in range(1, 28):
            now = 1 + i * .1
            self.c.odometry(pose(), now)
            self.c.tick(now)
        self.assertEqual(self.c.stage, 'IDLE')
        self.assertEqual(self.c.reason, 'stale MAVROS state')

    def test_live_mode_does_not_resume(self):
        self.enter()
        self.c.air(False, 1.02)
        self.c.air(True, 1.03)
        self.c.state(True, True, 'OFFBOARD', 1.04)
        self.assertIsNone(self.c.tick(1.05))

    def test_real_onnx(self):
        try:
            import onnxruntime as ort
        except ImportError:
            self.skipTest('development test uses ONNX Runtime')
        session = ort.InferenceSession(str(MODELS/'frontarc.onnx'), providers=['CPUExecutionProvider'])
        def run(depth, obs):
            return session.run(None, {'depth': depth, 'obs': obs})
        with np.load(MODELS/'reference.npz') as ref:
            for actual, key in zip(run(ref['depth'], ref['obs']), ['endstate', 'score']):
                np.testing.assert_allclose(actual, ref[key], atol=1e-5, rtol=1e-4)
        for distance, depth in [(1., 5.), (1.5, 8.), (2., 12.), (2.5, 3.)]:
            with self.subTest(distance=distance, depth=depth):
                self.c = Control(Limits(), True)
                self.c.odometry(pose(), 1)
                self.goal = np.array([distance, 0., 1.])
                self.rollout(run, depth)

    def rollout(self, run, depth):
        self.enter()
        self.c.set_goal(self.goal, 1.01)
        frame = image(np.full((480, 848), int(depth * 1000), np.uint16))
        frame.header = Obj(frame_id='camera_depth_optical_frame')
        info = Obj(header=frame.header, width=848, height=480,
                   p=[447., 0., 423.5, 0., 0., 447., 239.5, 0., 0., 0., 1., 0.])
        guard = DepthClearance(self.c.limits, 0., np.zeros(3))
        for i in range(1, 1001):
            now = 1 + i * 0.02
            # Ideal reference follower, not PX4 dynamics.
            p, v, _ = self.c.reference
            self.c.odometry(Pose(p, v, Rotation.from_euler('z', self.c.yaw).as_matrix()), now)
            self.c.air(True, now)
            self.c.state(True, True, 'OFFBOARD', now)
            self.assertIsNotNone(self.c.tick(now))
            if self.c.goal is None:
                break
            if i % 3 == 1:
                end = self.planner.predict(run, frame, self.c.pose, self.c.reference, self.goal, .65,
                                           calibration=info, clearance=guard, origin=self.c.origin,
                                           generation=self.c.generation)
                self.c.accept(self.planner, self.c.generation, end, now, now, clearance=guard)
        print('Ideal follower:', self.c.reason, self.c.pose.position, 'elapsed', now-1)
        if depth == 3:
            self.assertEqual(self.c.stage, 'HOLD')
            self.assertEqual(self.c.reason, 'vehicle or goal too close to obstacle')
            np.testing.assert_array_equal(self.c.pose.position, self.c.origin)
        else:
            self.assertEqual(self.c.reason, 'arrived')


if __name__ == '__main__':
    unittest.main()
