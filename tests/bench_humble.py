#!/usr/bin/env python3
"""Jetson-only end-to-end smoke test. No MAVROS, no setpoint publisher, isolated ROS domain."""
import os
import signal
import subprocess
from time import monotonic

import numpy as np
import rclpy
from mavros_msgs.msg import PositionTarget
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger


def run(node, processes):
    odom = node.create_publisher(Odometry, '/bench/odom', 1)
    depth = node.create_publisher(Image, '/bench/depth', 1)
    calibration = node.create_publisher(CameraInfo, '/bench/info', 1)
    goals = node.create_publisher(PoseStamped, '/goal_pose', 1)
    clouds, paths = [], []
    node.create_subscription(PointCloud2, '/frontarc/depth_points', clouds.append, qos_profile_sensor_data)
    node.create_subscription(PointCloud2, '/frontarc/best_traj_visual', paths.append, 1)
    start = node.create_client(Trigger, '/frontarc/start')
    statuses, commands = [], []
    node.create_subscription(String, '/frontarc/status', lambda m: statuses.append(m.data), 1)
    node.create_subscription(PositionTarget, '/frontarc/preview', commands.append, 1)
    state = Odometry()
    state.header.frame_id, state.child_frame_id = 'map', 'base_link'
    state.pose.pose.orientation.w = 1.0
    state.pose.pose.position.x = 8.0
    state.pose.pose.position.z = 1.0
    image = Image()
    image.width, image.height, image.step = 160, 96, 320
    image.header.frame_id = 'camera_depth_optical_frame'
    info = CameraInfo()
    info.header = image.header
    info.width, info.height = image.width, image.height
    info.p = [80., 0., 80., 0., 0., 80., 48., 0., 0., 0., 1., 0.]
    image.encoding = '16UC1'
    image.data = np.full((96, 160), 8000, dtype='<u2').tobytes()
    sensors = {'odom': True, 'depth': True}

    def send():
        state.header.stamp = image.header.stamp = node.get_clock().now().to_msg()
        if sensors['odom']:
            odom.publish(state)
        if sensors['depth']:
            calibration.publish(info)
            depth.publish(image)

    node.create_timer(1/30, send)

    def wait(condition, label, timeout=5):
        deadline = monotonic() + timeout
        while not condition():
            rclpy.spin_once(node, timeout_sec=0.05)
            if any(p.poll() is not None for p in processes) or monotonic() > deadline:
                raise RuntimeError(f'{label}: {statuses[-1:]}')
            if node.count_publishers('/mavros/setpoint_raw/local'):
                raise RuntimeError('Test requires an isolated domain')

    wait(lambda: statuses and 'depth=ok' in statuses[-1] and start.service_is_ready()
         and goals.get_subscription_count() == 1 and clouds, 'inference readiness', 45)
    assert not commands and 'output=/frontarc/preview' in statuses[-1]
    result = start.call_async(Trigger.Request())
    wait(result.done, 'start')
    assert result.result().success, result.result().message
    wait(lambda: len(commands) > 5, 'preview hover')
    cloud = clouds[-1]
    assert cloud.header.frame_id == 'map' and cloud.point_step == 12
    assert [field.name for field in cloud.fields] == ['x', 'y', 'z']
    points = np.frombuffer(cloud.data, dtype='<f4').reshape(-1, 3)
    np.testing.assert_allclose(points[:, 0], 16.)  # 8 m map origin + 8 m depth
    # Exercise the exact message produced by RViz, including its zero z.
    goal = PoseStamped()
    goal.header.frame_id = 'map'
    goal.header.stamp = node.get_clock().now().to_msg()
    goal.pose.position.x, goal.pose.orientation.w = 9.5, 1.
    goals.publish(goal)
    wait(lambda: paths and commands[-1].velocity.x > 0.01, 'RViz goal and trajectory', 12)
    assert paths[-1].header.frame_id == 'map' and paths[-1].width == 64
    assert commands[-1].type_mask == (64 | 128 | 256 | 2048)  # ignore AX, AY, AZ, yaw rate
    sensors['depth'] = False
    wait(lambda: 'HOLD (no fresh prediction)' in statuses[-1] and
         commands[-1].velocity.x == 0, 'depth watchdog')
    sensors['odom'] = False
    wait(lambda: statuses[-1].startswith('IDLE'), 'odometry watchdog')
    print('PASS: TensorRT, ROS sensors, preview, RViz goal and clouds, camera and odometry watchdogs')


if __name__ == '__main__':
    os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='93')
    rclpy.init()
    node = rclpy.create_node('frontarc_bench')
    if node.count_publishers('/frontarc/status') or node.count_subscribers('/goal_pose'):
        raise SystemExit('Domain 93 is already in use')
    processes = []
    try:
        for name, extra in [('frontarc_node.py', ['-p', 'live:=false']),
                            ('frontarc_view.py', ['-p', 'camera_info_topic:=/bench/info'])]:
            processes.append(subprocess.Popen(
                ['ros2', 'run', 'front_arc_fly', name, '--ros-args', '-p', 'odom_topic:=/bench/odom',
                 '-p', 'depth_topic:=/bench/depth', *extra], start_new_session=True))
        run(node, processes)
    finally:
        for process in processes:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
        for process in processes:
            process.wait(timeout=10)
        node.destroy_node()
        rclpy.shutdown()
