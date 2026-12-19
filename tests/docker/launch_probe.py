"""Open the real Humble drivers on a private PTY and check RViz's DDS endpoints."""
import os
from pathlib import Path
import pty
import signal
import subprocess
import tempfile
import termios
import tty
from time import monotonic

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.qos import ReliabilityPolicy


def check(node, _master, slave, processes):
    topics = ('/mavros/state', '/mavros/extended_state', '/mavros/local_position/odom')
    displays = ('/frontarc/depth_points', '/frontarc/best_traj_visual', '/frontarc/markers',
                '/camera/camera/depth/image_rect_raw')
    deadline = monotonic() + 45
    while monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if any(p.poll() is not None for p in processes):
            raise RuntimeError('A launch process exited early')
        if node.count_publishers('/mavros/setpoint_raw/local'):
            raise RuntimeError('bridge:=false must not publish setpoints')
        missing = [t for t in topics if not node.count_publishers(t)]
        missing.extend(t for t in displays if not node.count_subscribers(t))
        if not node.count_subscribers('/mavros/setpoint_raw/local'):
            missing.append('MAVROS setpoint subscriber')
        services = dict(node.get_service_names_and_types())
        for name, service in [('arming', 'CommandBool'), ('command', 'CommandLong')]:
            topic = f'/mavros/cmd/{name}'
            if f'mavros_msgs/srv/{service}' not in services.get(topic, []):
                missing.append(topic)
        if not node.count_publishers('/goal_pose'):
            missing.append('RViz SetGoal')
        if ('camera', '/camera') not in node.get_node_names_and_namespaces():
            missing.append('/camera/camera')
        if not any(p.stat().st_size >= 8 * 1024**2 for p in Path('/dev/shm').glob('fastrtps_*')):
            missing.append('camera Fast DDS shared memory segment')
        if termios.tcgetattr(slave)[4:6] != [termios.B921600] * 2:
            missing.append('serial at 921600')
        if missing:
            continue
        for topic in ('/frontarc/depth_points', '/camera/camera/depth/image_rect_raw'):
            assert any(s.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT
                       for s in node.get_subscriptions_info_by_topic(topic)), topic
        return
    raise RuntimeError(f'Missing endpoints: {missing}')


def run_probe(domain, commands, probe):
    if (not Path('/.dockerenv').exists() or os.listdir('/sys/class/net') != ['lo']
            or Path('/dev/bus/usb').exists() or any(Path('/dev').glob('video*'))
            or os.environ.get('ROS_DOMAIN_ID') != domain or os.environ.get('ROS_LOCALHOST_ONLY') != '1'):
        raise SystemExit('Run in Docker with --network none and no passed-through devices')
    serial = Path('/dev/ttyACM0')
    master, slave = pty.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    serial.symlink_to(os.ttyname(slave))  # Exclusively create a link. Never replace an existing device.
    processes = []
    rclpy.init()
    node = rclpy.create_node('frontarc_launch_probe')
    with tempfile.TemporaryFile() as log:
        try:
            for command in commands:
                processes.append(subprocess.Popen(command, start_new_session=True, stdout=log,
                                                  stderr=subprocess.STDOUT))
            probe(node, master, slave, processes)
        except Exception:
            log.seek(0)
            print(log.read().decode(errors='replace'))
            raise
        finally:
            # ros2 launch forwards SIGINT to its children. Do not signal them twice.
            for process in processes:
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
            for process in processes:
                try:
                    process.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
            node.destroy_node()
            rclpy.try_shutdown()
            serial.unlink()
            os.close(master)
            os.close(slave)
        log.seek(0)
        output = log.read().decode(errors='replace')
        if any(p.returncode for p in processes) or 'Traceback' in output or 'process has died' in output:
            raise RuntimeError(f'Driver or RViz process failed:\n{output}')


if __name__ == '__main__':
    config = Path(get_package_share_directory('front_arc_fly')) / 'config/frontarc.rviz'
    run_probe('92', [
        ['ros2', 'launch', 'front_arc_fly', 'bringup.launch.xml', 'bridge:=false'],
        ['rviz2', '-d', str(config)],
    ], check)
    print('PASS: MAVROS PTY at 921600, no bridge output, camera with 8 MiB SHM, RViz topics and QoS')
