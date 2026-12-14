#!/usr/bin/env python3
"""Sole MAVROS setpoint writer. Never arms, switches mode, plans or initiates movement."""
if __name__ == '__main__':
    from frontarc.runtime import require_conda
    require_conda()

import argparse
from time import monotonic
from uuid import uuid4

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from rclpy.executors import ExternalShutdownException
from mavros_msgs.msg import PositionTarget
from std_msgs.msg import String
from std_srvs.srv import Trigger

from frontarc.flight import Relay, Target
from frontarc.link import OUTPUT, SENSOR, message, monitor, received_at
from frontarc.planner import xyz


class SetpointBridge(Node):
    def __init__(self):
        super().__init__('frontarc_setpoint_bridge')
        self.f = monitor(self)
        self.relay = Relay()
        self.input = None
        self.out = self.create_publisher(PositionTarget, OUTPUT, 1)
        if self.out.topic_name != OUTPUT:
            raise ValueError('Setpoint remapping is disabled')
        self.status = self.create_publisher(String, '/frontarc/bridge_status', 1)
        self.last = ''
        for role in ('takeoff', 'planner', 'land'):
            self.create_service(Trigger, '/frontarc/acquire/' + role, self.connect(role))
        self.create_timer(0.02, self.tick)
        self.create_timer(0.1, self.report)

    def connect(self, role):
        def callback(request, response):
            try:
                self.relay.acquire(role, self.f, monotonic())
            except ValueError as exc:
                response.message = str(exc)
                return response
            topic = '/frontarc/input/c' + uuid4().hex
            self.input = self.create_subscription(PositionTarget, topic, self.receive, SENSOR)
            response.success, response.message = True, topic
            if role == 'planner':
                # Bind the height to this exact handoff, with no latched data from prior flights.
                response.message += f' {self.relay.flight_z}'
            return response
        return callback

    def receive(self, msg):
        when = received_at(self, msg, 0.12)
        if when is None or msg.header.frame_id != 'map' or msg.coordinate_frame != 1:
            return
        try:
            target = Target(xyz(msg.position), xyz(msg.velocity), msg.yaw, msg.type_mask)
            self.relay.accept(target, self.f, when)
        except ValueError as exc:
            self.relay.stop(str(exc))

    def tick(self):
        if self.count_publishers(OUTPUT) != 1 or self.out.get_subscription_count() < 1:
            if self.relay.stage == 'WAIT':
                self.relay.reason = 'check MAVROS subscriber / duplicate setpoint writer'
                return
            self.relay.stop('MAVROS subscriber lost or conflicting publisher')
        target = self.relay.tick(self.f, monotonic())
        if not self.relay.role and self.input is not None:
            self.destroy_subscription(self.input)
            self.input = None
        if target is not None:
            self.out.publish(message(self, target))

    def report(self):
        channel = self.input.topic_name if self.input is not None else '-'
        text = (f'{self.relay.stage} {channel} {self.relay.reason} mode={self.f.mode} '
                f'armed={self.f.armed} landed={self.f.landed}')
        self.status.publish(String(data=text))
        if text != self.last:
            self.get_logger().info(text)
            self.last = text


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--live', required=True, action='store_true')
    parser.parse_args(remove_ros_args()[1:])
    rclpy.init()
    node = SetpointBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
