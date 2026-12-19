"""Drive an isolated PX4 instance and the README executables, observe only on ROS."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import csv
import json
import os
import re
import shutil
import signal
import subprocess as sp
import sys
from time import monotonic, sleep
from xml.etree import ElementTree as ET

import cv2
import numpy as np
from PIL import ImageGrab
import rclpy
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State, ExtendedState
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray
import yaml

from isolation import isolated
from scene import create_world, MOUNT, PX4, SCENE
from verify import require, verify

BUILD = PX4 / 'build/px4_sitl_default'
BIN = BUILD / 'bin'
HERE = Path(__file__).resolve().parent


def overlay():
    prefix = Path(get_package_prefix('front_arc_fly')).resolve()
    require(prefix.parent == Path('/tmp'), 'Missing disposable package overlay')
    share = prefix / 'share/front_arc_fly'
    # Keep both launches, all three independent flight programs and the actual relay.
    path = share / 'launch/bringup.launch.xml'
    launch = ET.parse(path)
    url = launch.find(".//arg[@name='fcu_url']")
    require(url.get('value') == '/dev/ttyACM0:921600', 'Check MAVROS launch')
    url.set('value', 'udp://:14540@127.0.0.1:14580')
    camera = next(g for g in launch.findall('group')
                  if 'realsense2_camera' in g.find('include').get('file'))
    include = camera.find('include')
    require(include.find("arg[@name='depth_module.depth_profile']").get('value') == '848x480x30',
            'Check simulated depth profile')
    camera.remove(include)
    ET.SubElement(camera, 'executable', cmd=str(HERE / 'build/gazebo_bridge'), output='screen')
    launch.write(path)
    config = share / 'config/orin_nx.yaml'
    values = yaml.safe_load(config.read_text())
    values['/**']['ros__parameters']['camera_offset_flu'] = list(MOUNT)
    config.write_text(yaml.safe_dump(values, sort_keys=False))
    # Limit software rendering and lower its scheduling priority. Keep the
    # simulated camera at 30 Hz and leave the flight nodes and timeouts alone.
    view = share / 'config/frontarc.rviz'
    view.write_text(view.read_text().replace('Frame Rate: 20', 'Frame Rate: 5'))
    planner_launch = share / 'launch/orin.launch.py'
    planner_launch.write_text(planner_launch.read_text().replace(
        "executable='rviz2',", "executable='rviz2', prefix='nice -n 8',"))
    entry = prefix / 'lib/front_arc_fly/frontarc_node.py'
    entry.unlink()
    shutil.copyfile(HERE / 'cpu_sitl.py', entry)
    entry.chmod(0o755)
    return float(values['frontarc']['ros__parameters']['obstacle_clearance'])


def ready_view():
    # DDS endpoints can be ready before RViz's first paint. Look for both the
    # cyan vehicle arrow and the coloured cloud ahead of it in the map pane.
    deadline = monotonic() + 10.
    while monotonic() < deadline:
        windows = sp.run(['xdotool', 'search', '--onlyvisible', '--name', 'RViz'],
                         text=True, stdout=sp.PIPE).stdout.splitlines()
        if windows:
            before = ImageGrab.grab()
            rgb = np.asarray(before.convert('RGB'))
            pixels = cv2.inRange(rgb, (0, 175, 175), (75, 255, 255))
            _, _, stats, _ = cv2.connectedComponentsWithStats(pixels)
            arrows = [(x, y+h//2) for x, y, w, h, _ in stats
                      if 700 < x < 1100 and 300 < y < 650 and 12 <= w <= 30 and 3 <= h <= 20]
            if len(arrows) == 1:
                x, y = arrows[0]
                ahead = rgb[100:830, x+50:1370]
                if np.count_nonzero(np.ptp(ahead, axis=2) > 100) > 60:
                    sp.run(['xdotool', 'windowfocus', '--sync', windows[-1]], check=True, timeout=2)
                    before.save('hover.png')
                    return x, y
        sleep(.2)
    ImageGrab.grab().save('not_ready.png')
    raise RuntimeError('Cannot locate RViz vehicle arrow and cloud, see not_ready.png')


def click_goal(x, y):
    # Actual RViz2 toolbar and viewport on a 1440 x 960 virtual X11 screen.
    x += round(2.75 * 70)  # TopDownOrtho scale in frontarc.rviz
    sp.run(['xdotool', 'mousemove', '340', '42', 'click', '1', 'sleep', '0.2',
            'mousemove', str(x), str(y), 'mousedown', '1', 'sleep', '0.1',
            'mousemove', str(x+45), str(y), 'sleep', '0.12', 'mouseup', '1'], check=True, timeout=3)


class Flight:
    def __init__(self):
        self.procs = {}
        self.times = {}
        self.bridge = self.planner = self.mode = ''
        self.armed = self.landed = self.still_since = None
        self.goals, self.markers = [], []
        self.clouds = self.flying_clouds = self.trajectories = 0
        self.out = Path('odometry.csv').open('w', buffering=1)
        self.trace = csv.writer(self.out)
        self.trace.writerow(['time', 'x', 'y', 'z', 'mode', 'armed', 'landed', 'bridge', 'planner',
                             'yaw_rad', 'age_s'])
        self.node = rclpy.create_node('frontarc_sitl_observer')
        for kind, topic, callback in (
                (State, '/mavros/state', self.state),
                (ExtendedState, '/mavros/extended_state', lambda m: setattr(self, 'landed', m.landed_state)),
                (Odometry, '/mavros/local_position/odom', self.odom),
                (String, '/frontarc/bridge_status', lambda m: setattr(self, 'bridge', m.data)),
                (String, '/frontarc/status', lambda m: setattr(self, 'planner', m.data)),
                (PoseStamped, '/goal_pose', lambda m: self.goals.append(m.pose.position)),
                (PointCloud2, '/frontarc/depth_points', self.cloud),
                (PointCloud2, '/frontarc/best_traj_visual', self.trajectory),
                (MarkerArray, '/frontarc/markers', self.marker)):
            self.node.create_subscription(kind, topic, callback, qos_profile_sensor_data)

    def state(self, msg):
        if msg.armed and not self.armed:
            require('takeoff' in self.times and 'armed' not in self.times, 'Unexpected arming')
            self.times['armed'] = monotonic()
        if self.armed and not msg.armed:
            require('land' in self.times, 'Unexpected disarm')
            self.times['disarm_feedback'] = monotonic()
        if msg.armed:
            require(msg.mode == 'OFFBOARD', 'Lost Offboard in flight')
        self.mode, self.armed = msg.mode, msg.armed

    def odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        v = msg.twist.twist.linear
        if np.linalg.norm([v.x, v.y, v.z]) > .10:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = monotonic()
        yaw = np.arctan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        age = (self.node.get_clock().now().nanoseconds*1e-9 - msg.header.stamp.sec
               - msg.header.stamp.nanosec*1e-9)
        self.trace.writerow([monotonic(), p.x, p.y, p.z, self.mode, self.armed, self.landed,
                             self.bridge.partition(' ')[0], self.planner.partition(' ')[0], yaw, age])

    def cloud(self, msg):
        if msg.header.frame_id == 'map' and msg.width > 100:
            self.clouds += 1
            if (('track' in self.times and 'arrived' not in self.times) or
                    ('blocked' in self.times and 'settled' not in self.times)):
                self.flying_clouds += 1

    def trajectory(self, msg):
        if msg.header.frame_id == 'map' and msg.width == 64:
            self.trajectories += 1

    def marker(self, msg):
        for m in msg.markers:
            if m.id == 2 and m.action == m.ADD:
                self.markers.append(m.pose.position)

    def mark(self, step):
        self.times[step] = monotonic()
        print(f'{step}: {self.bridge} | {self.planner}', flush=True)
        Path('events.json').write_text(json.dumps(self.times, indent=2))

    def wait(self, check, timeout, reason, one_shot=None):
        deadline = monotonic() + timeout
        while monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.025)
            for name, proc in self.procs.items():
                if proc.poll() is not None and (name != one_shot or proc.returncode):
                    raise RuntimeError(f'{name} exited ({proc.returncode}), see {name}.log')
            if self.bridge.startswith('STOP') and not (
                    'land' in self.times and 'PX4 disarmed' in self.bridge):
                raise RuntimeError(self.bridge)
            if check():
                return
        raise RuntimeError(f'Timeout waiting for {reason}: {self.bridge} | {self.planner}')

    def start(self, name, *cmd, **kwargs):
        print('+', *cmd, flush=True)
        with open(name + '.log', 'wb') as log:
            self.procs[name] = sp.Popen(cmd, stdout=log, stderr=sp.STDOUT, start_new_session=True,
                                        stdin=sp.DEVNULL, **kwargs)

    def run(self, name, *cmd, timeout=12):
        self.start(name, *cmd)
        self.wait(lambda: self.procs[name].poll() is not None, timeout, name, name)
        require(self.procs.pop(name).returncode == 0, name + ' failed')
        return Path(name + '.log').read_text()

    def check_vision(self, step):
        result = self.run(step, BIN / 'px4-listener', 'estimator_status_flags', '-n', '1')
        for flag in ('cs_ev_pos', 'cs_ev_hgt', 'cs_ev_vel', 'cs_ev_yaw',
                     'cs_gnss_pos', 'cs_gnss_vel', 'cs_gps_hgt'):
            value = '(true|1)' if flag.startswith('cs_ev') else '(false|0)'
            require(re.search(rf'\b{flag}:\s*{value}\b', result, re.I), f'Unexpected {flag}, see {step}.log')

    def ground_station(self):
        # The default X500 requires a ground station. Keep the PX4 data-link
        # failsafe active and send only a heartbeat on its local GCS port.
        sys.path.append('/opt/cpu-test')
        from pymavlink import mavutil
        self.gcs = mavutil.mavlink_connection('udpout:127.0.0.1:18570', source_system=255,
                                              source_component=190)
        mav = mavutil.mavlink

        def heartbeat():
            self.gcs.mav.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID,
                                        0, 0, mav.MAV_STATE_ACTIVE)

        heartbeat()
        self.node.create_timer(1., heartbeat)

    def fly(self, centre_margin):
        create_world('world.sdf')
        self.start('gazebo', 'gz', 'sim', '-r', '-s', '--headless-rendering', '-v', '3',
                   str(Path('world.sdf').resolve()), env=dict(os.environ, EGL_PLATFORM='surfaceless'))
        # Apply vision fusion only to this disposable PX4 instance.
        env = dict(os.environ, PX4_GZ_STANDALONE='1', PX4_GZ_WORLD='default',
                   PX4_SYS_AUTOSTART='4005', PX4_SIM_MODEL='gz_x500_vision', PX4_GZ_MODEL_NAME='frontarc',
                   PX4_PARAM_EKF2_EV_CTRL='15', PX4_PARAM_EKF2_EV_DELAY='0', PX4_PARAM_EKF2_HGT_REF='3',
                   PX4_PARAM_EKF2_GPS_CTRL='0', PX4_PARAM_SYS_HAS_GPS='0')
        self.start('px4', BIN / 'px4', '-d', BUILD / 'etc', '-w', '/tmp/px4-flight', env=env)
        self.wait(lambda: 'Startup script returned successfully' in Path('px4.log').read_text(),
                  55, 'PX4 startup')
        self.ground_station()
        self.start('bringup', 'ros2', 'launch', 'front_arc_fly', 'bringup.launch.xml')
        self.wait(lambda: self.mode and self.armed is False and self.landed == 1, 30, 'PX4 on ground')
        # Let MAVROS synchronize with the fresh SITL clock before the pilot acts.
        sync_start = monotonic()
        self.wait(lambda: monotonic() - sync_start > 4., 6, 'MAVROS startup')
        self.run('position', BIN / 'px4-commander', 'mode', 'posctl')
        self.run('echo', 'ros2', 'topic', 'echo', '/mavros/local_position/odom', 'nav_msgs/msg/Odometry',
                 '--field', 'pose.pose.position', '--qos-reliability', 'best_effort', '--once')
        self.wait(lambda: self.bridge.startswith('READY') and Path('frames.csv').exists()
                  and Path('frames.csv').stat().st_size > 500,
                  30, 'relay READY and D455 frames')
        self.mark('ready')
        self.check_vision('vision')
        self.wait(lambda: monotonic() - self.times['ready'] > .6, 2, 'stationary position')
        # A simulated pilot uses the PX4 console, never a flight code mode service.
        self.run('offboard', BIN / 'px4-commander', 'mode', 'offboard')
        self.wait(lambda: self.bridge.startswith('HOLD') and self.mode == 'OFFBOARD', 8, 'Offboard')
        self.mark('takeoff')
        self.run('takeoff', 'ros2', 'run', 'front_arc_fly', 'takeoff.py', '--arm', timeout=34)
        self.wait(lambda: self.bridge.startswith('HOLD') and self.armed and self.landed == 2, 6, 'hover')
        self.mark('hover')
        self.start('planner', 'ros2', 'launch', 'front_arc_fly', 'orin.launch.py', 'live:=true')
        self.wait(lambda: self.planner.startswith('HOLD') and 'depth=ok' in self.planner and self.clouds >= 18,
                  30, 'FrontArc and point cloud')
        if os.environ.get('FRONTARC_RECORD') == '1':
            self.start('record', 'nice', '-n', '8', 'ffmpeg', '-nostdin', '-loglevel', 'error',
                       '-f', 'x11grab', '-framerate', '5', '-video_size', '1440x960',
                       '-i', os.environ['DISPLAY'], '-c:v', 'libx264', '-threads', '1',
                       '-preset', 'ultrafast', '-crf', '21', '-pix_fmt', 'yuv420p',
                       '-movflags', '+faststart', 'rviz.mp4')
        self.check_vision('vision_hover')
        # Keep receiving telemetry during the visual checks and mouse gesture.
        with ThreadPoolExecutor(max_workers=1) as pool:
            view = pool.submit(ready_view)
            self.wait(view.done, 14, 'RViz rendering')
            xy = view.result()
            require(self.planner.startswith('HOLD') and 'depth=ok' in self.planner,
                    'Hover or depth lost before RViz click')
            self.mark('click')
            click = pool.submit(click_goal, *xy)
            self.wait(click.done, 5, 'RViz click')
            click.result()
        if SCENE == 'blocked':
            self.wait(lambda: self.goals and self.planner.startswith('HOLD (no clear detour)'),
                      5, 'blocked route rejected')
            self.mark('blocked')
        else:
            self.wait(lambda: self.goals and self.markers and self.trajectories > 1
                      and self.planner.startswith('TRACK'), 5, 'clicked goal and path')
            self.mark('track')
            ImageGrab.grab().save('track.png')
            self.wait(lambda: monotonic() - self.times['track'] > 5., 7, 'tracking')
            ImageGrab.grab().save('avoid.png')
            self.wait(lambda: self.planner.startswith('HOLD'), 22, 'arrival')
            require(self.planner.startswith('HOLD (arrived)'), 'Flight interrupted: ' + self.planner)
            self.mark('arrived')
        held = 'blocked' if SCENE == 'blocked' else 'arrived'
        self.wait(lambda: self.still_since and monotonic() - self.still_since > 1.
                  and monotonic() - self.times[held] > 2., 10, 'stable hover')
        self.mark('settled')
        require(self.flying_clouds >= 8, 'Missing point cloud after RViz click')
        ImageGrab.grab().save(held + '.png')
        self.check_vision('vision_settled')
        result = self.run('release', 'ros2', 'service', 'call', '/frontarc/release', 'std_srvs/srv/Trigger', '{}')
        require('success=True' in result, 'Planner release rejected')
        self.wait(lambda: self.bridge.startswith('HOLD') and self.armed and self.landed == 2
                  and self.planner.startswith('IDLE (operator released control)')
                  and 'depth=paused' in self.planner, 6, 'planner released and relay HOLD')
        self.mark('land')
        self.run('land', 'ros2', 'run', 'front_arc_fly', 'land.py', '--disarm-on-ground', timeout=35)
        self.wait(lambda: self.armed is False and self.landed == 1, 5, 'disarm on ground')
        self.mark('disarmed')
        self.run('exit_offboard', BIN / 'px4-commander', 'mode', 'posctl')
        self.wait(lambda: self.mode == 'POSCTL' and self.armed is False and self.landed == 1
                  and 'mode=POSCTL' in self.bridge,
                  6, 'pilot returned to Position')
        self.mark('complete')
        verify(self.times, self.goals, self.markers, self.clouds, self.trajectories,
               self.flying_clouds, centre_margin)

    def close(self):
        self.node.destroy_node()
        self.out.close()
        for proc in reversed(self.procs.values()):
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
        for proc in self.procs.values():
            try:
                proc.wait(timeout=4)
            except sp.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)


if __name__ == '__main__':
    isolated()
    margin = overlay()
    cv2.setNumThreads(1)
    rclpy.init()
    flight = Flight()
    try:
        flight.fly(margin)
    finally:
        flight.close()
        rclpy.try_shutdown()
