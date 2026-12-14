#!/usr/bin/env python3
"""Optional preview-only coordinate test. The live planner listens to RViz."""
if __name__ == '__main__':
    from frontarc.runtime import require_conda
    require_conda()

import argparse
from time import monotonic
import numpy as np
from frontarc.planner import from_mavros


def map_goal(pose, *, relative=None, forward=None, enu=None):
    """Resolve one goal against a snapshot. The map target stays fixed in flight."""
    if sum(x is not None for x in (relative, forward, enu)) != 1:
        raise ValueError('Select one goal mode')
    if forward is not None:
        relative = forward * np.array([np.cos(pose.yaw), np.sin(pose.yaw), 0.])
    if relative is not None:
        goal = pose.position + relative
    else:
        goal = np.array(enu, dtype=float)
    if goal.shape != (3,) or not np.isfinite(goal).all():
        raise ValueError('Expected three finite coordinates')
    return goal


def main():
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from rclpy.time import Time
    from rclpy.duration import Duration
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.utilities import remove_ros_args

    parser = argparse.ArgumentParser()
    options = parser.add_mutually_exclusive_group(required=True)
    options.add_argument('--relative', type=float, nargs=3, metavar=('DX', 'DY', 'DZ'),
                         help='offset in map axes from the current measured position, in metres')
    options.add_argument('--enu', type=float, nargs=3, metavar=('E', 'N', 'U'),
                         help='absolute map coordinates, in metres')
    options.add_argument('--forward', type=float, help='horizontal metres along current heading')
    parser.add_argument('--odom', default='/mavros/local_position/odom')
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init()
    node = rclpy.create_node('frontarc_goal')
    pub = node.create_publisher(PoseStamped, '/frontarc/goal', 1)
    latest = []

    def receive(msg):
        if not latest or Time.from_msg(msg.header.stamp) > Time.from_msg(latest[0].header.stamp):
            latest[:] = [msg]

    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    odom = node.create_subscription(Odometry, args.odom, receive, qos)
    deadline = monotonic() + 5
    while monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if not latest or pub.get_subscription_count() != 1 or node.count_publishers(odom.topic_name) != 1:
            continue
        now = node.get_clock().now()
        age = now.nanoseconds - Time.from_msg(latest[0].header.stamp).nanoseconds
        if -50_000_000 <= age <= 200_000_000:
            break
    else:
        raise SystemExit('Need one fresh odometry source and one planner')
    pose = from_mavros(latest[0])
    goal = map_goal(pose, relative=args.relative, forward=args.forward, enu=args.enu)
    msg = PoseStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, goal)
    msg.pose.orientation.w = 1.0
    pub.publish(msg)
    print('Measured map position', pose.position, '-> sent fixed map goal', goal,
          'Check /frontarc/status for acceptance.')
    pub.wait_for_all_acked(Duration(seconds=1))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
