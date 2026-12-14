"""Transport for a one-shot flight program. No control logic or mode switching."""
from time import monotonic
import rclpy
from mavros_msgs.srv import CommandBool
from std_msgs.msg import String
from .link import acquire, monitor, message, wait_for
from .flight import Target


def execute(role, program):
    rclpy.init()
    node = rclpy.create_node('frontarc_' + role)
    try:
        feedback = monitor(node)
        motor = node.create_client(CommandBool, '/mavros/cmd/arming')
        ack = [None, 0.0]

        def report(msg):
            ack[:] = [msg.data.split()[:2], monotonic()]

        node.create_subscription(String, '/frontarc/bridge_status', report, 1)
        wait_for(node, lambda: motor.service_is_ready() and feedback.stationary(monotonic())
                 and feedback.connected and feedback.landed, 'stationary hover/ground and MAVROS', 7)
        program.begin(feedback, monotonic())
        pub = acquire(node, role)
        expected = ['ACTIVE', pub.topic_name]
        # Confirm that this exact session is being relayed before requesting arm.
        neutral = Target.hold(program.base if role == 'takeoff' else feedback.pose, ground=True)

        def handshake():
            feedback.check(monotonic())
            pub.publish(message(node, neutral))
            return ack[0] == expected

        wait_for(node, handshake, 'active relay acknowledgement', 1.0)
        node.get_logger().info(f'FrontArc {role} active')
        pending = None
        last = monotonic()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            now = monotonic()
            if now - last < 0.019:
                continue
            if now - last > 0.15:
                raise RuntimeError('flight program timer stalled')
            last = now
            feedback.check(now, offboard=False)
            if program.finished(feedback, now):
                node.get_logger().info(program.completion)
                return
            feedback.check(now)
            if ack[0] != expected or now - ack[1] > 0.4 or not pub.get_subscription_count():
                raise RuntimeError('relay no longer acknowledges this session')
            if pending is not None and pending.done():
                result = pending.result()
                pending = None
                if not result.success:
                    raise RuntimeError(f'PX4 rejected normal arm/disarm, result={result.result}')
            target, request = program.step(feedback, now)
            pub.publish(message(node, target))
            if request is not None:
                if pending is not None or not motor.service_is_ready():
                    raise RuntimeError('arming service unavailable')
                pending = motor.call_async(CommandBool.Request(value=request))
                node.get_logger().info('Requested arm' if request else 'Requested disarm')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
