#!/usr/bin/env python3
"""Read-only D455 visualization process. No flight or planner interfaces."""
if __name__ == '__main__':
    from frontarc.runtime import require_conda
    require_conda()

from collections import deque
from time import monotonic

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from tf2_ros import StaticTransformBroadcaster

from frontarc.depth_image import decode_depth_image
from frontarc.planner import from_mavros
from frontarc.visual import depth_to_map, nearest_pose, xyz_cloud


def stamp(msg):
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


class DepthView(Node):
    def __init__(self):
        super().__init__('frontarc_view')

        def param(key, default):
            return self.declare_parameter(key, default).value

        self.pitch = param('pitch_angle_deg', 0.0)
        self.offset = np.array(param('camera_offset_flu', [0.0, 0.0, 0.0]))
        if self.offset.shape != (3,) or not np.isfinite(self.offset).all() or not abs(self.pitch) <= 45:
            raise ValueError('Check D455 mount parameters')
        self.tolerance = param('sync_tolerance', 0.1)
        self.odom_timeout = param('odom_timeout', 0.2)
        self.poses = deque(maxlen=32)
        self.info = None
        self.last_cloud = -np.inf
        self.center = StaticTransformBroadcaster(self)
        self.centered = False
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.cloud = self.create_publisher(PointCloud2, '/frontarc/depth_points', qos)
        self.create_subscription(Odometry, param('odom_topic', '/mavros/local_position/odom'),
                                 self.on_odom, qos)
        self.create_subscription(CameraInfo, param('camera_info_topic', '/camera/camera/depth/camera_info'),
                                 self.on_info, qos)
        self.create_subscription(Image, param('depth_topic', '/camera/camera/depth/image_rect_raw'),
                                 self.on_depth, qos)

    def fresh(self, t):
        return -0.05 <= self.get_clock().now().nanoseconds * 1e-9 - t <= self.odom_timeout

    def on_info(self, msg):
        self.info = msg

    def on_odom(self, msg):
        t = stamp(msg)
        if not self.fresh(t) or (self.poses and t <= self.poses[-1][0]):
            return
        try:
            pose = from_mavros(msg)
        except ValueError:
            self.poses.clear()
            return
        self.poses.append((t, pose))
        if not self.centered:
            # A view anchor only. RViz publishes all goals in the unchanged map frame.
            tf = TransformStamped()
            tf.header.frame_id, tf.header.stamp = 'map', msg.header.stamp
            tf.child_frame_id = 'frontarc_center'
            tf.transform.translation.x, tf.transform.translation.y = map(float, pose.position[:2])
            tf.transform.rotation.w = 1.0
            self.center.sendTransform(tf)
            self.centered = True

    def on_depth(self, msg):
        if not self.cloud.get_subscription_count() or monotonic() - self.last_cloud < 0.12:
            return
        info = self.info
        if (info is None or not msg.header.frame_id or info.header.frame_id != msg.header.frame_id
                or (msg.width, msg.height) != (info.width, info.height)):
            self.get_logger().warning('Waiting for matching D455 depth CameraInfo', throttle_duration_sec=3.0)
            return
        t = stamp(msg)
        pose = nearest_pose(self.poses, t, self.tolerance)
        if pose is None or not self.fresh(t):
            self.get_logger().warning('Waiting for synchronized map odometry', throttle_duration_sec=3.0)
            return
        self.last_cloud = monotonic()
        try:
            points = depth_to_map(decode_depth_image(msg), info.p, pose, self.pitch, self.offset)
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=3.0)
            return
        if len(points):
            self.cloud.publish(xyz_cloud(points, msg.header.stamp))


def main():
    rclpy.init()
    node = DepthView()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
