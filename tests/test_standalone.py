"""Deterministic, no ROS graph and no hardware. Verify manual handoffs and failure paths."""
import ast
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

import numpy as np

PACKAGE = Path(__file__).resolve().parents[1] / 'src/front_arc_fly'
sys.path.insert(0, str(PACKAGE))
from frontarc.flight import AIR, ASCENDING, DESCENDING, GROUND, UNKNOWN, POSITION, VERTICAL_RATE
from frontarc.flight import Feedback, Relay, Target
from frontarc.planner import Pose
from takeoff import Takeoff
from land import Land
from goal import map_goal
from frontarc.control import Control, Limits


class Standalone(unittest.TestCase):
    def setUp(self):
        self.f, self.r = Feedback(), Relay()
        self.f.mode = 'POSCTL'
        self.f.connected = True
        self.t = 0.
        self.z = 4.0  # floor deliberately not map z=0
        self.update()

    def update(self, dz=0., speed=0., landed=GROUND, packet=True):
        self.t += 0.02
        self.z += dz
        self.f.state_at = self.t
        self.f.motion(Pose(np.array([0., 0., self.z]), np.array([0., 0., speed]),
                           np.eye(3)), self.t)
        if packet:
            self.f.landing(landed, self.t)

    def prepare(self):
        for _ in range(160):
            self.update()
            self.r.tick(self.f, self.t)
        self.assertEqual(self.r.stage, 'READY')
        self.assertFalse(self.f.armed)
        self.f.mode = 'OFFBOARD'  # pilot
        self.update()
        self.r.tick(self.f, self.t)
        self.assertEqual(self.r.stage, 'HOLD')

    def hover(self):
        self.prepare()
        self.r.acquire('takeoff', self.f, self.t)
        self.update()
        self.r.accept(Target.hold(self.f.pose, ground=True), self.f, self.t)
        self.r.tick(self.f, self.t)
        self.f.armed = True
        for i in range(100):
            self.update(.02 if i < 50 else 0., landed=AIR)
            self.r.accept(Target.hold(self.f.pose), self.f, self.t)
            self.r.tick(self.f, self.t)
        self.release()

    def release(self):
        for _ in range(10):
            self.update(landed=AIR)
            self.r.tick(self.f, self.t)
        self.assertEqual(self.r.stage, 'HOLD')
        self.assertIsNone(self.r.role)
        np.testing.assert_array_equal(self.r.target.velocity, 0)

    def test_settled_takeoff_keeps_height_but_interrupted_climb_holds_current_z(self):
        for speed, expected in ((0., 5.), (.25, 4.95)):
            with self.subTest(speed=speed):
                self.setUp()
                self.prepare()
                self.r.acquire('takeoff', self.f, self.t)
                self.update()
                self.r.accept(Target.hold(self.f.pose, ground=True), self.f, self.t)
                self.r.tick(self.f, self.t)
                self.f.armed = True
                for i in range(135):
                    self.update(.01 if i < 95 else 0., .25 if i < 95 else speed, AIR)
                    target = Target.hold(self.f.pose)
                    target.position[2] = min(5., self.z + .10)
                    target.velocity[2] = speed
                    self.r.accept(target, self.f, self.t)
                    self.r.tick(self.f, self.t)
                self.release()
                self.assertAlmostEqual(self.r.target.position[2], expected)

    def test_independent_process_sequence(self):
        self.prepare()
        takeoff = Takeoff(1.)
        takeoff.begin(self.f, self.t)
        self.r.acquire('takeoff', self.f, self.t)
        requests = []
        for i in range(500):
            if i == 20:
                self.f.armed = True
            climbing = 21 <= i < 221
            self.update(0.005 if climbing else 0., 0.25 if climbing else 0.,
                        GROUND if i < 20 else ASCENDING if i < 50 else AIR)
            if takeoff.finished(self.f, self.t):
                break
            target, action = takeoff.step(self.f, self.t)
            if action is not None:
                requests.append(action)
            self.r.accept(target, self.f, self.t)
            ref = self.r.tick(self.f, self.t)
            self.assertIsNotNone(ref)
            if not self.f.armed:
                self.assertEqual(ref.mask, VERTICAL_RATE)
                self.assertEqual(ref.velocity[2], 0.)
            self.assertLessEqual(ref.position[2], 5.)
        else:
            self.fail('takeoff never finished')
        self.assertEqual(requests, [True])
        self.release()
        self.assertAlmostEqual(self.r.flight_z, 5.)
        self.r.acquire('planner', self.f, self.t)
        self.update(landed=AIR)
        self.r.accept(Target.hold(self.f.pose), self.f, self.t)
        self.assertEqual(self.r.tick(self.f, self.t).mask, POSITION)
        with self.assertRaises(ValueError):
            self.r.acquire('land', self.f, self.t)
        self.release()
        land = Land()
        land.begin(self.f, self.t)
        self.r.acquire('land', self.f, self.t)
        for i in range(250):
            falling = i < 125
            self.update(-.008 if falling else 0., -.4 if falling else 0.,
                        DESCENDING if falling else GROUND, i % 25 == 0)
            target, action = land.step(self.f, self.t)
            self.r.accept(target, self.f, self.t)
            self.assertEqual(self.r.tick(self.f, self.t).mask, VERTICAL_RATE)
            if action is not None:
                self.assertGreaterEqual(i, 175)
                self.assertIs(action, False)
                requests.append(action)
        self.assertEqual(requests, [True, False])
        self.f.armed = False
        self.assertTrue(land.finished(self.f, self.t))
        self.assertIsNone(self.r.tick(self.f, self.t))
        self.assertEqual(self.r.stage, 'STOP')

    def test_ground_motion_before_switch_requires_full_new_prestream(self):
        for steps, stage in [(70, 'PRESTREAM'), (160, 'READY')]:
            with self.subTest(stage=stage):
                self.r = Relay()
                for _ in range(steps):
                    self.update()
                    self.r.tick(self.f, self.t)
                self.assertEqual(self.r.stage, stage)
                self.update(dz=.1, speed=.25)
                self.assertIsNone(self.r.tick(self.f, self.t))
                self.assertEqual(self.r.stage, 'WAIT')
                self.assertIsNone(self.r.target)
                self.update(dz=.1, speed=.25)
                self.assertIsNone(self.r.tick(self.f, self.t))
                for _ in range(45):
                    self.update()
                    self.assertIsNone(self.r.tick(self.f, self.t))
                for _ in range(95):
                    self.update()
                    self.r.tick(self.f, self.t)
                self.assertEqual(self.r.stage, 'PRESTREAM')
                for _ in range(20):
                    self.update()
                    target = self.r.tick(self.f, self.t)
                self.assertEqual(self.r.stage, 'READY')
                self.assertIsNone(self.r.role)
                np.testing.assert_allclose(target.position, self.f.pose.position)
                np.testing.assert_array_equal(target.velocity, 0.)

    def test_startup_waits_for_valid_attitude_and_full_stationary_interval(self):
        self.f = Feedback()
        self.f.mode, self.f.connected = 'POSCTL', True
        self.f.invalid_motion('Invalid odometry')
        self.assertIsNone(self.r.tick(self.f, self.t))
        self.assertEqual((self.r.stage, self.r.reason), ('WAIT', 'Invalid odometry'))
        for _ in range(45):
            self.update()
            self.assertIsNone(self.r.tick(self.f, self.t))
        self.prepare()

    def test_invalid_pose_after_startup_still_latches(self):
        self.f.invalid_motion('Invalid odometry')
        self.update()
        self.assertIsNone(self.r.tick(self.f, self.t))
        self.assertEqual((self.r.stage, self.r.reason), ('STOP', 'Invalid odometry'))
        for _ in range(160):
            self.update()
            self.assertIsNone(self.r.tick(self.f, self.t))
        self.assertEqual(self.r.stage, 'STOP')

    def test_ground_odom_jump_still_latches_stop(self):
        for _ in range(160):
            self.update()
            self.r.tick(self.f, self.t)
        self.update(dz=.6, speed=.3)
        self.assertIsNone(self.r.tick(self.f, self.t))
        self.assertEqual(self.r.stage, 'STOP')
        self.assertIn('jump', self.r.reason)

    def test_movement_before_takeoff_requires_restart(self):
        self.prepare()
        self.update(speed=.3)
        self.assertIsNone(self.r.tick(self.f, self.t))
        self.assertEqual(self.r.stage, 'STOP')
        with self.assertRaises(ValueError):
            self.r.acquire('takeoff', self.f, self.t)

    def test_early_offboard_does_not_arm(self):
        for _ in range(70):
            self.update()
            self.r.tick(self.f, self.t)
        self.f.mode = 'OFFBOARD'
        self.update()
        self.assertIsNone(self.r.tick(self.f, self.t))
        with self.assertRaises(ValueError):
            self.r.acquire('takeoff', self.f, self.t)

    def test_cannot_takeoff_in_position_or_air(self):
        with self.assertRaises(ValueError):
            Takeoff(1).begin(self.f, self.t)
        self.hover()
        with self.assertRaises(ValueError):
            Takeoff(1).begin(self.f, self.t)

    def test_height_invalid(self):
        self.assertEqual(Takeoff().height, 1.)
        for height in (-1, 0, 0.2, float('nan'), 2., float('inf')):
            with self.assertRaises(ValueError):
                Takeoff(height)

    def test_one_arm_only_and_never_climb_without_heartbeat(self):
        self.prepare()
        cmd = Takeoff(.8)
        cmd.begin(self.f, self.t)
        for i in range(299):
            self.update()
            ref, request = cmd.step(self.f, self.t)
            self.assertIs(request, True if not i else None)
            self.assertEqual(ref.velocity[2], 0.)
        self.update()
        self.update()
        with self.assertRaisesRegex(ValueError, 'timeout'):
            cmd.step(self.f, self.t)

    def test_single_ground_message_never_disarms(self):
        self.hover()
        cmd = Land()
        cmd.begin(self.f, self.t)
        for i in range(90):
            self.update(dz=-.2 if i == 0 else 0., landed=GROUND, packet=i == 0)
            self.assertIsNone(cmd.step(self.f, self.t)[1])
        self.update(landed=AIR)
        self.assertIsNone(cmd.step(self.f, self.t)[1])
        self.update(landed=UNKNOWN)
        with self.assertRaises(ValueError):
            cmd.step(self.f, self.t)

    def test_no_disarm_before_descent(self):
        self.hover()
        cmd = Land()
        cmd.begin(self.f, self.t)
        for _ in range(100):
            self.update(landed=GROUND)
            self.assertIsNone(cmd.step(self.f, self.t)[1])

    def test_motion_never_disarms(self):
        self.hover()
        cmd = Land()
        cmd.begin(self.f, self.t)
        for _ in range(100):
            self.update(dz=-.005, speed=-.3, landed=GROUND)
            self.assertIsNone(cmd.step(self.f, self.t)[1])

    def test_pilot_takeover_latched(self):
        self.hover()
        cmd = Land()
        cmd.begin(self.f, self.t)
        self.f.mode = 'POSCTL'
        with self.assertRaises(ValueError):
            cmd.step(self.f, self.t)
        self.assertIsNone(self.r.tick(self.f, self.t))
        self.f.mode = 'OFFBOARD'
        self.assertIsNone(self.r.tick(self.f, self.t))

    def test_landing_timeout_no_disarm(self):
        self.hover()
        cmd = Land()
        cmd.begin(self.f, self.t)
        for _ in range(1101):
            self.update(landed=AIR)
        with self.assertRaisesRegex(ValueError, 'no ground'):
            cmd.step(self.f, self.t)

    def test_auto_disarm_without_rearming(self):
        self.hover()
        cmd = Land()
        cmd.begin(self.f, self.t)
        self.f.armed = False
        self.assertFalse(cmd.finished(self.f, self.t))
        self.update(landed=GROUND)
        self.assertTrue(cmd.finished(self.f, self.t))
        self.assertIsNone(self.r.tick(self.f, self.t))

    def test_invalid_input_mask_and_stale_odom(self):
        self.hover()
        self.r.acquire('planner', self.f, self.t)
        with self.assertRaises(ValueError):
            self.r.accept(Target.hold(self.f.pose, ground=True), self.f, self.t+.01)
        self.assertIsNone(self.r.tick(self.f, self.t+.3))
        self.assertEqual(self.r.stage, 'STOP')

    def test_relative_goal_uses_new_measurement_at_each_command(self):
        ctrl = Control(Limits(), live=False)
        def measure(x, t):
            ctrl.odometry(Pose(np.array([x, -2., 1.7]), np.zeros(3), np.eye(3)), t)
        measure(8., 0.)
        ctrl.start(0.)
        offset = [1., 0., 0.]
        first = map_goal(ctrl.pose, relative=offset)
        ctrl.set_goal(first, 0.)
        for i in range(1, 4):
            measure(8. + .25 * i, .04 * i)
            ctrl.tick(.04 * i)
        self.assertEqual(ctrl.reason, 'arrived')
        np.testing.assert_allclose(first, [9., -2., 1.7])
        second = map_goal(ctrl.pose, relative=offset)
        ctrl.set_goal(second, .13)
        np.testing.assert_allclose(ctrl.goal, [9.75, -2., 1.7])
        np.testing.assert_allclose(ctrl.origin, [8., -2., 1.7])
        ctrl.hold('test')
        with self.assertRaisesRegex(ValueError, 'bounds'):
            ctrl.set_goal(map_goal(ctrl.pose, relative=[2.5, 0., 0.]), .14)

    def test_goal_frames_keep_heading_distinct_from_map(self):
        pose = Pose(np.array([4., 2., 3.]), np.zeros(3),
                    np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]]))
        np.testing.assert_allclose(map_goal(pose, forward=1.), [4., 3., 3.])
        np.testing.assert_allclose(map_goal(pose, relative=[1., -.5, .1]), [5., 1.5, 3.1])
        np.testing.assert_allclose(map_goal(pose, enu=[1., 0., 1.]), [1., 0., 1.])
        with self.assertRaises(ValueError):
            map_goal(pose, relative=[float('nan'), 0., 0.])

    def test_bringup_has_no_flight_programs(self):
        root = ET.parse(PACKAGE / 'launch/bringup.launch.xml').getroot()
        self.assertEqual(root.find("arg[@name='bridge']").get('default'), 'true')
        self.assertEqual([n.get('exec') for n in root.iter('node')], ['setpoint_bridge.py'])
        bridge = root.find('node')
        self.assertEqual(bridge.get('args'), '--live')
        self.assertEqual(bridge.get('if'), '$(var bridge)')
        includes = {n.get('file'): {a.get('name'): a.get('value') for a in n.findall('arg')}
                    for n in root.iter('include')}
        self.assertEqual(len(includes), 2)
        self.assertEqual(includes['$(find-pkg-share mavros)/launch/px4.launch']['fcu_url'],
                         '/dev/ttyACM0:921600')
        self.assertEqual(includes['$(find-pkg-share mavros)/launch/px4.launch']['namespace'], '/mavros')
        camera = includes['$(find-pkg-share realsense2_camera)/launch/rs_launch.py']
        self.assertEqual(camera['depth_module.depth_profile'], '848x480x30')
        self.assertEqual(camera['enable_depth'], 'true')
        for key in ('enable_color', 'enable_gyro', 'enable_accel', 'align_depth.enable', 'pointcloud.enable'):
            self.assertEqual(camera[key], 'false')
        self.assertEqual('/{camera_namespace}/{camera_name}/depth/image_rect_raw'.format(**camera),
                         '/camera/camera/depth/image_rect_raw')

    def test_fastdds_profile_is_scoped_to_the_camera_writer(self):
        root = ET.parse(PACKAGE / 'launch/bringup.launch.xml').getroot()
        groups = [g for g in root.findall('group') if g.find('set_env') is not None]
        self.assertEqual(len(groups), 1)
        group = groups[0]
        self.assertEqual(group.get('scoped'), 'true')
        self.assertIn('realsense2_camera', group.find('include').get('file'))
        env = group.find('set_env')
        self.assertEqual(env.get('name'), 'FASTRTPS_DEFAULT_PROFILES_FILE')
        self.assertEqual(env.get('value'), '$(find-pkg-share front_arc_fly)/config/depth_fastdds.xml')
        profile = ET.parse(PACKAGE / 'config/depth_fastdds.xml').getroot()
        desc = profile.find('.//{*}transport_descriptor')
        self.assertEqual(desc.findtext('{*}type'), 'SHM')
        self.assertGreaterEqual(int(desc.findtext('{*}segment_size')), 4 * 848 * 480 * 2)
        participant = profile.find("{*}participant[@is_default_profile='true']")
        self.assertEqual(participant.findtext('.//{*}userTransports/{*}transport_id'),
                         desc.findtext('{*}transport_id'))

    def test_separate_entry_points(self):
        for name in ('goal.py', 'takeoff.py', 'land.py', 'setpoint_bridge.py', 'frontarc_node.py',
                     'frontarc_view.py'):
            self.assertTrue((PACKAGE / name).stat().st_mode & 0o111)
            self.assertIn('require_conda()', (PACKAGE / name).read_text())
            self.assertIn(name, (PACKAGE / 'CMakeLists.txt').read_text())
        for path in PACKAGE.rglob('*.py'):
            source = path.read_text()
            ast.parse(source)
            self.assertNotIn('SetMode', source)
            self.assertNotIn('set_mode', source)
            if path.name != 'vertical_io.py':
                self.assertNotIn('CommandBool', source)
            if path.name in ('takeoff.py', 'land.py', 'setpoint_bridge.py'):
                self.assertNotIn('frontarc.engine', source)


if __name__ == '__main__':
    unittest.main()
