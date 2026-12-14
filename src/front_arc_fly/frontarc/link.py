"""ROS 2 Humble transport shared by standalone FrontArc executables."""
from time import monotonic
import rclpy
from mavros_msgs.msg import State, ExtendedState, PositionTarget
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger
from .flight import Feedback
from .planner import from_mavros

SENSOR = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
OUTPUT = '/mavros/setpoint_raw/local'


def received_at(node, msg, limit):
    stamp = msg.header.stamp
    age = (node.get_clock().now().nanoseconds - stamp.sec * 10**9 - stamp.nanosec) * 1e-9
    if -0.05 <= age <= limit:
        return monotonic() - max(0.0, age)
    return None


def monitor(node):
    if node.get_parameter('use_sim_time').value:
        raise ValueError('Hardware entry points require system time')
    feedback = Feedback()

    def on_state(msg):
        when = received_at(node, msg, 2.5)
        if when is not None and when > feedback.state_at:
            if feedback.mode == 'OFFBOARD' and msg.mode != 'OFFBOARD':
                feedback.fault = 'pilot or PX4 left OFFBOARD'
            feedback.connected, feedback.armed = msg.connected, msg.armed
            feedback.mode, feedback.state_at = msg.mode, when

    def on_landed(msg):
        when = received_at(node, msg, 2.5)
        if when is not None:
            feedback.landing(msg.landed_state, when)

    def on_pose(msg):
        when = received_at(node, msg, 0.2)
        if when is not None:
            try:
                if when <= feedback.odom_at:
                    return
                feedback.motion(from_mavros(msg), when)
            except ValueError as exc:
                feedback.invalid_motion(str(exc))

    node.create_subscription(State, '/mavros/state', on_state, SENSOR)
    node.create_subscription(ExtendedState, '/mavros/extended_state', on_landed, SENSOR)
    node.create_subscription(Odometry, '/mavros/local_position/odom', on_pose, SENSOR)
    return feedback


def message(node, target):
    msg = PositionTarget()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = 'map'
    msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED  # MAVROS converts ENU -> NED.
    msg.type_mask = target.mask
    msg.position.x, msg.position.y, msg.position.z = map(float, target.position)
    msg.velocity.x, msg.velocity.y, msg.velocity.z = map(float, target.velocity)
    msg.yaw = float(target.yaw)
    return msg


def wait_for(node, condition, description, timeout=5.0):
    deadline = monotonic() + timeout
    while rclpy.ok() and monotonic() < deadline:
        if condition():
            return
        rclpy.spin_once(node, timeout_sec=0.025)
    raise RuntimeError('Timeout: ' + description)


def acquire(node, role):
    # Only called during startup. Each handoff receives a fresh topic so delayed
    # samples from an old process cannot take control again.
    client = node.create_client(Trigger, '/frontarc/acquire/' + role)
    wait_for(node, client.service_is_ready, 'start setpoint_bridge.py first')
    future = client.call_async(Trigger.Request())
    wait_for(node, future.done, 'relay response')
    response = future.result()
    if not response.success or not response.message.startswith('/frontarc/input/'):
        raise RuntimeError('Handoff refused: ' + response.message)
    topic, _, height = response.message.partition(' ')
    pub = node.create_publisher(PositionTarget, topic, 1)
    if pub.topic_name != topic:
        raise RuntimeError('Command topic remapping is disabled')
    wait_for(node, lambda: pub.get_subscription_count() == 1, 'relay subscription', 2.0)
    if role == 'planner':
        return pub, float(height)
    return pub
