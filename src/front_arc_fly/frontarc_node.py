#!/usr/bin/env python3
"""Single-thread ROS state machine with one asynchronous TensorRT worker, no frame backlog."""
if __name__ == '__main__':
    from frontarc.runtime import require_conda
    require_conda()

from concurrent.futures import ThreadPoolExecutor
from dataclasses import fields
from pathlib import Path
from time import monotonic

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import ExtendedState, PositionTarget, State
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from visualization_msgs.msg import MarkerArray
from std_msgs.msg import String
from std_srvs.srv import Trigger

from frontarc.clearance import DepthClearance
from frontarc.control import Control, Limits, stationary
from frontarc.engine import Engine
from frontarc.flight import Target
from frontarc.link import acquire, message, wait_for
from frontarc.planner import FrontArcPlanner, from_mavros, xyz
from frontarc.visual import flight_markers, trajectory_points, xyz_cloud


def stamp(msg):
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


class FrontArc(Node):
    def __init__(self, pool):
        super().__init__('frontarc')
        def param(name, default):
            return self.declare_parameter(name, default).value

        self.pool = pool
        self.limits = Limits(**{f.name: param(f.name, f.default) for f in fields(Limits)})
        self.ctrl = Control(self.limits, param('live', False))
        if self.get_parameter('use_sim_time').value:
            raise ValueError('This hardware entry point requires the system clock')
        models = Path(get_package_share_directory('front_arc_fly')) / 'models'
        pitch = param('pitch_angle_deg', 0.0)
        if not np.isfinite(pitch) or abs(pitch) > 45:
            raise ValueError('Check D455 pitch_angle_deg')
        self.planner = FrontArcPlanner(models / 'lattice.npz', self.limits.speed, pitch)
        self.clearance = DepthClearance(self.limits, pitch, param('camera_offset_flu', [0., 0., 0.]))
        self.calibration = None
        path = Path(param('engine', '~/.cache/frontarc/frontarc.engine')).expanduser()
        self.engine = pool.submit(Engine, path, models / 'reference.npz').result()
        self.get_logger().info(f'{self.engine.backend} self-test PASS')
        self.future = None
        self.released = False
        self.odom_stamp = self.image_stamp = self.valid_at = -np.inf
        self.last_status = ''
        self.inference_ms = 0.0
        self.health = 'waiting for odometry and depth'
        self.output = '/frontarc/preview'
        self.pub = None
        if not self.ctrl.live:
            self.pub = self.create_publisher(PositionTarget, self.output, 1)
            if self.pub.topic_name != self.output:
                raise ValueError('Preview remapping is disabled')
        self.status_pub = self.create_publisher(String, '/frontarc/status', 1)
        self.markers = self.create_publisher(MarkerArray, '/frontarc/markers', 1)
        self.trajectory = self.create_publisher(PointCloud2, '/frontarc/best_traj_visual', 1)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, param('odom_topic', '/mavros/local_position/odom'),
                                 self.on_odom, qos)
        self.create_subscription(CameraInfo, param('camera_info_topic', '/camera/camera/depth/camera_info'),
                                 self.on_info, qos)
        self.create_subscription(Image, param('depth_topic', '/camera/camera/depth/image_rect_raw'),
                                 self.on_depth, qos)
        self.create_subscription(State, '/mavros/state', self.on_state, qos)
        self.create_subscription(ExtendedState, '/mavros/extended_state', self.on_air, qos)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_rviz_goal, 1)
        if not self.ctrl.live:
            self.create_subscription(PoseStamped, '/frontarc/goal', self.on_preview_goal, 1)
            self.create_service(Trigger, '/frontarc/start', self.start)
        self.create_service(Trigger, '/frontarc/hold', self.hold)
        self.create_service(Trigger, '/frontarc/release', self.release)
        self.create_timer(0.02, self.tick)
        self.create_timer(0.5, self.report)
        self.create_timer(0.125, self.display)
        if not self.ctrl.live:
            self.get_logger().info('Preview only. Waiting for /frontarc/start')

    def connect_planner(self):
        if not self.ctrl.live:
            return
        wait_for(self, lambda: self.ready() and not self.ctrl.unhealthy(monotonic())
                 and self.ctrl.mode == 'OFFBOARD', 'valid depth and OFFBOARD hover', 10)
        self.pub, flight_z = acquire(self, 'planner')
        self.output = self.pub.topic_name
        if not self.ready():
            raise RuntimeError('depth stale during handoff')
        self.ctrl.start(monotonic(), flight_z=flight_z)

    def age(self, msg):
        return self.get_clock().now().nanoseconds * 1e-9 - stamp(msg)

    def on_state(self, msg):
        if -0.05 <= self.age(msg) <= self.limits.state_timeout:
            self.ctrl.state(msg.connected, msg.armed, msg.mode, monotonic() - max(0, self.age(msg)))

    def on_air(self, msg):
        if -0.05 <= self.age(msg) <= self.limits.state_timeout:
            self.ctrl.air(msg.landed_state == ExtendedState.LANDED_STATE_IN_AIR,
                          monotonic() - max(0, self.age(msg)))

    def on_odom(self, msg):
        age = self.age(msg)
        if not -0.05 <= age <= self.limits.odom_timeout or stamp(msg) <= self.odom_stamp:
            return
        try:
            pose = from_mavros(msg)
        except ValueError as exc:
            self.ctrl.stop(str(exc))
            self.ctrl.pose = None
            return
        self.odom_stamp = stamp(msg)
        self.ctrl.odometry(pose, monotonic() - max(age, 0))

    def on_info(self, msg):
        self.calibration = msg

    def on_depth(self, msg):
        c = self.ctrl
        if self.released or self.future is not None or c.pose is None or stamp(msg) <= self.image_stamp:
            return
        age = self.age(msg)
        if (not -0.05 <= age <= self.limits.plan_timeout or
                abs(stamp(msg) - self.odom_stamp) > self.limits.sync_tolerance):
            self.health = 'check camera/odom stamps'
            return
        self.image_stamp = stamp(msg)
        self.captured = monotonic() - max(age, 0)
        self.token = c.generation
        # Run a non-commanding inference even in IDLE, for bench checks.
        ref = stationary(c.pose.position) if c.reference is None else c.reference
        self.future = self.pool.submit(self.planner.predict, self.engine, msg, c.pose, ref,
                                       c.goal, self.limits.min_valid,
                                       clearance=self.clearance, calibration=self.calibration,
                                       origin=c.origin if c.goal is not None else None, generation=self.token)

    def collect(self, now):
        if self.future is None or not self.future.done():
            return
        future, self.future = self.future, None
        try:
            end = future.result()
        except Exception as exc:
            self.health = str(exc).splitlines()[0][:160] if str(exc) else type(exc).__name__
            self.valid_at = -np.inf
            if self.ctrl.goal is not None:
                self.ctrl.hold('prediction rejected')
            return
        self.valid_at = self.captured
        self.inference_ms = (now - self.captured) * 1000
        self.health = 'ok'
        self.ctrl.accept(self.planner, self.token, end, self.captured, now, clearance=self.clearance)

    def ready(self):
        return monotonic() - self.valid_at <= self.limits.plan_timeout

    def start(self, request, response):
        try:
            if not self.ready():
                raise ValueError('require fresh, valid depth and inference')
            self.ctrl.start(monotonic())
            response.success, response.message = True, self.ctrl.stage
        except ValueError as exc:
            response.success, response.message = False, str(exc)
        return response

    def hold(self, request, response):
        if self.ctrl.stage in ('HOLD', 'PLAN', 'TRACK') and not self.ctrl.unhealthy(monotonic()):
            self.ctrl.hold('operator hold')
            response.success = True
        response.message = self.ctrl.stage
        return response

    def release(self, request, response):
        c = self.ctrl
        if c.stage != 'HOLD' or c.unhealthy(monotonic()) or np.linalg.norm(c.pose.velocity) > 0.12:
            response.message = 'Request hold first and wait for stable hover'
            return response
        c.stop('operator released control')
        # A live process cannot acquire another flight after release. Leave
        # the camera and RViz running, but free inference capacity for landing.
        self.released = c.live
        response.success = True
        response.message = 'Planner idle. Wait for bridge HOLD before running another program.'
        return response

    def on_rviz_goal(self, msg):
        self.on_goal(msg, planar=True)

    def on_preview_goal(self, msg):
        self.on_goal(msg, planar=False)

    def on_goal(self, msg, *, planar):
        try:
            if msg.header.frame_id != 'map' or not -0.05 <= self.age(msg) <= 0.5 or not self.ready():
                raise ValueError('require fresh map goal and valid depth')
            self.ctrl.set_goal(xyz(msg.pose.position), monotonic(), planar=planar)
            self.get_logger().info(f'Accepted map goal {self.ctrl.goal.round(3)}')
        except ValueError as exc:
            self.get_logger().warning(f'Goal rejected: {exc}')

    def display(self):
        c = self.ctrl
        if c.pose is None or monotonic() - c.pose_at > self.limits.odom_timeout:
            return
        stamp_now = self.get_clock().now().to_msg()
        try:
            if self.markers.get_subscription_count():
                self.markers.publish(flight_markers(c, stamp_now, None if self.released else self.ready()))
            if c.poly is not None and self.trajectory.get_subscription_count():
                self.trajectory.publish(xyz_cloud(trajectory_points(c.poly), stamp_now))
        except Exception as exc:
            self.get_logger().warning(f'RViz display failed: {exc}', throttle_duration_sec=5.0)

    def tick(self):
        now = monotonic()
        # Advance the previous polynomial before replacing it, even at 50 Hz inference.
        result = self.ctrl.tick(now)
        self.collect(now)
        if result is None:
            return
        if self.ctrl.live and not self.pub.get_subscription_count():
            self.ctrl.stop('relay released control')
            return
        p, v, _ = self.ctrl.reference
        self.pub.publish(message(self, Target(p, v, self.ctrl.yaw)))

    def report(self):
        c = self.ctrl
        if c.live and c.stage != 'IDLE' and self.count_publishers(self.output) != 1:
            c.stop('competing setpoint publisher')
        status = f'{c.stage} ({c.reason}) mode={c.mode} armed={c.armed} airborne={c.airborne}'
        if status != self.last_status:
            self.get_logger().info(status)
            self.last_status = status
        health = self.health if self.health != 'ok' or self.ready() else 'stale'
        if self.released:
            health = 'paused'
        status += (f' odom_age={monotonic()-c.pose_at:.3f}s depth={health}'
                   f' image_to_result={self.inference_ms:.1f}ms output={self.output}')
        self.status_pub.publish(String(data=status))


def main():
    cv2.setNumThreads(1)
    rclpy.init()
    with ThreadPoolExecutor(max_workers=1) as pool:
        node = FrontArc(pool)
        try:
            node.connect_planner()
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            pool.submit(node.engine.close).result()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
