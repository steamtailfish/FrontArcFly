"""Real MAVROS and flight commands against a private MAVLink PTY, with ideal vertical motion."""
import math
import os
import subprocess
import sys
import termios
from time import monotonic

import rclpy
from std_msgs.msg import String

from launch_probe import run_probe

# Keep these test-only wheels out of the environment inherited by ROS processes.
sys.path.append('/opt/cpu-test')
from pymavlink.dialects.v20 import common as mav


class SimulatedFCU:
    """Reports a nonzero ground altitude. No device or network transport is opened here."""

    def __init__(self, master):
        self.master = master
        self.link = mav.MAVLink(self, srcSystem=1, srcComponent=1)
        self.offboard = self.armed = False
        self.ground = -0.70  # NED down in metres
        self.down, self.vz = self.ground, 0.0
        self.setpoint = None
        self.received = []
        self.commands = []
        self.touchdown = None
        self.start = self.last = monotonic()
        self.heartbeat = self.odom = 0.0

    def write(self, packet):
        return os.write(self.master, packet)

    def handle(self, msg, now):
        kind = msg.get_type()
        if kind == 'TIMESYNC' and not msg.tc1:
            self.link.timesync_send(int((100 + now - self.start) * 1e9), msg.ts1)
        elif kind == 'SET_POSITION_TARGET_LOCAL_NED':
            assert msg.coordinate_frame == mav.MAV_FRAME_LOCAL_NED and msg.type_mask in (2496, 2500)
            assert abs(msg.x + 2.) < 0.02 and abs(msg.y - 8.) < 0.02
            assert msg.vx == msg.vy == 0 and abs(msg.vz) <= 0.46
            self.setpoint = msg
            self.received.append(now)
        elif kind == 'SET_MODE':
            raise AssertionError('The aircraft mode belongs to the pilot')
        elif kind in ('COMMAND_LONG', 'COMMAND_INT'):
            assert msg.command != mav.MAV_CMD_DO_SET_MODE
            result = mav.MAV_RESULT_UNSUPPORTED
            if msg.command == mav.MAV_CMD_COMPONENT_ARM_DISARM:
                arm = bool(msg.param1)
                assert self.offboard and self.down == self.ground and arm != self.armed
                assert msg.param2 == 0 and now - self.received[-1] < 0.20
                if not arm:
                    assert self.touchdown is not None and now - self.touchdown >= 1.
                self.commands.append(arm)
                self.armed, self.heartbeat = arm, 0.
                result = mav.MAV_RESULT_ACCEPTED
            self.link.command_ack_send(msg.command, result, 0, 0, msg.get_srcSystem(), msg.get_srcComponent())

    def update(self):
        now = monotonic()
        try:
            data = os.read(self.master, 16384)
        except BlockingIOError:
            data = b''
        if data:
            for packet in self.link.parse_buffer(data) or []:
                self.handle(packet, now)
        if self.armed:
            ref = self.setpoint
            self.vz = ref.vz
            if not ref.type_mask & mav.POSITION_TARGET_TYPEMASK_Z_IGNORE:
                self.vz += 3. * (ref.z - self.down)
            before = self.down
            self.down = min(self.ground, self.down + self.vz * (now - self.last))
            if self.down == self.ground:
                self.vz = 0.
                if before < self.ground:
                    self.touchdown = now
        self.last = now
        if now - self.heartbeat >= 0.25:
            self.heartbeat = now
            mode = 6 if self.offboard else 3  # simulated RC, OFFBOARD or POSCTL
            flags = 1 | 16 | 64 | (128 if self.armed else 0)
            self.link.heartbeat_send(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_PX4, flags,
                                     mode << 16, mav.MAV_STATE_ACTIVE if self.armed else mav.MAV_STATE_STANDBY)
            landed = mav.MAV_LANDED_STATE_ON_GROUND if self.ground == self.down else mav.MAV_LANDED_STATE_IN_AIR
            self.link.extended_sys_state_send(0, landed)
        if now - self.odom >= 0.018:
            self.odom = now
            ms = int((100 + now - self.start) * 1000)
            q = math.sqrt(0.5)
            self.link.attitude_quaternion_send(ms, q, 0., 0., q, 0., 0., 0.)
            self.link.local_position_ned_send(ms, -2., 8., self.down, 0., 0., self.vz)


def vertical(node, master, slave, processes):
    peer = SimulatedFCU(master)
    status = ''

    def report(msg):
        nonlocal status
        status = msg.data

    node.create_subscription(String, '/frontarc/bridge_status', report, 1)

    def wait(condition, timeout):
        deadline = monotonic() + timeout
        while not condition():
            if monotonic() > deadline or processes[0].poll() is not None:
                raise RuntimeError(f'Simulated flight stalled: {status}')
            if termios.tcgetattr(slave)[4:6] == [termios.B921600] * 2:
                peer.update()
            rclpy.spin_once(node, timeout_sec=0.005)

    def command(script, option):
        process = subprocess.Popen(['ros2', 'run', 'front_arc_fly', script, option], start_new_session=True)
        processes.append(process)
        wait(lambda: process.poll() is not None, 35)
        assert process.returncode == 0, (script, status)

    wait(lambda: status.startswith('READY '), 35)
    assert len(peer.received) > 50 and not peer.commands
    peer.offboard = True  # Simulate a pilot input only after the bridge is ready.
    wait(lambda: status.startswith('HOLD ') and 'mode=OFFBOARD' in status, 5)
    assert not peer.commands
    command('takeoff.py', '--arm')
    wait(lambda: status.startswith('HOLD ') and 'armed=True landed=2' in status, 5)
    height = peer.ground - peer.down
    assert peer.commands == [True] and abs(height - 1.) < 0.10
    command('land.py', '--disarm-on-ground')
    wait(lambda: status.startswith('STOP ') and 'armed=False landed=1' in status, 5)
    assert peer.commands == [True, False] and peer.down == peer.ground
    print(f'Simulated climb {height:.3f} m, {len(peer.received)} setpoints')


if __name__ == '__main__':
    run_probe('94', [['ros2', 'launch', 'front_arc_fly', 'bringup.launch.xml']], vertical)
    print('PASS: simulated RC, independent takeoff, landing and ground-only disarm over MAVLink PTY')
