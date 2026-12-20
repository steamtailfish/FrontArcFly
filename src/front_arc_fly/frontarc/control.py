"""No ROS dependencies. Times passed to the controller are monotonic seconds."""
from dataclasses import dataclass, fields
import numpy as np
from .clearance import Blocked, RollingArc
from .poly_solver import calculate_yaw, wrap_to_pi


@dataclass(frozen=True)
class Limits:
    speed: float = 1.0
    radius: float = 3.0
    vertical: float = 0.45
    arrival: float = 0.30
    obstacle_clearance: float = 0.60
    tracking_error: float = 0.55
    max_velocity: float = 1.25
    max_acceleration: float = 1.5
    min_valid: float = 0.65
    odom_timeout: float = 0.20
    plan_timeout: float = 0.20
    sync_tolerance: float = 0.10
    state_timeout: float = 2.5
    goal_timeout: float = 20.0

    def __post_init__(self):
        if (not all(np.isfinite(getattr(self, f.name)) and getattr(self, f.name) > 0
                    for f in fields(self)) or self.min_valid > 1 or self.arrival >= self.radius
                or self.speed > self.max_velocity or self.speed > 6):
            raise ValueError('Invalid flight limits')


def stationary(position):
    return np.array([position, np.zeros(3), np.zeros(3)])


class Control:
    def __init__(self, limits, live):
        self.limits = limits
        self.live = live
        self.generation = 0
        self.pose = None
        self.pose_at = self.state_at = self.air_at = self.plan_at = -np.inf
        self.mode = ''
        self.connected = self.armed = self.airborne = False
        self.stop('startup')

    def stop(self, reason):
        self.generation += 1
        self.stage, self.reason = 'IDLE', reason
        self.goal = self.poly = self.reference = None

    def odometry(self, pose, now):
        if self.stage != 'IDLE' and (
                now - self.pose_at > self.limits.odom_timeout or
                np.linalg.norm(pose.position - self.pose.position) > 0.4 or
                abs(wrap_to_pi(pose.yaw - self.pose.yaw)) > 0.45):
            self.stop('odometry gap or jump')
        self.pose, self.pose_at = pose, now

    def state(self, connected, armed, mode, now):
        self.connected, self.armed, self.mode, self.state_at = connected, armed, mode, now
        if self.live and self.stage != 'IDLE':
            if not connected or not armed:
                self.stop('link lost or disarmed')
            elif mode != 'OFFBOARD':
                self.stop('pilot or PX4 changed mode')

    def air(self, airborne, now):
        self.airborne, self.air_at = airborne, now
        if self.live and self.stage != 'IDLE' and not airborne:
            self.stop('not in air')

    def unhealthy(self, now):
        if self.pose is None or now - self.pose_at > self.limits.odom_timeout:
            return 'odometry unavailable'
        if self.live:
            if not self.connected or not self.armed or not self.airborne:
                return 'require connected, armed, IN_AIR'
            if now - min(self.state_at, self.air_at) > self.limits.state_timeout:
                return 'stale MAVROS state'
        return ''

    def start(self, now, *, flight_z=None):
        if self.stage != 'IDLE' or (self.live and self.mode != 'OFFBOARD'):
            raise ValueError('require IDLE and (for live) OFFBOARD')
        reason = self.unhealthy(now)
        if reason:
            raise ValueError(reason)
        if np.linalg.norm(self.pose.velocity) > 0.2:
            raise ValueError('stabilize hover before starting')
        if not self.live:
            # A disarmed preview has no takeoff; use its initial plane for the entire run.
            flight_z = self.pose.position[2]
        if (flight_z is None or not np.isfinite(flight_z)
                or abs(flight_z - self.pose.position[2]) > self.limits.vertical):
            raise ValueError('missing or inconsistent takeoff altitude')
        self.origin = self.pose.position.copy()
        self.origin[2] = flight_z
        self.last_tick = now
        self.hold('waiting for goal')
        if self.live and abs(flight_z - self.pose.position[2]) < .08:
            # Continue the relay's settled takeoff setpoint through handoff.
            self.reference[0, 2] = flight_z

    def hold(self, reason):
        self.generation += 1
        self.stage, self.reason = 'HOLD', reason
        self.reference = stationary(self.pose.position)
        self.yaw = self.pose.yaw
        self.goal = self.poly = None

    def inside(self, p):
        d = p - self.origin
        return np.linalg.norm(d[:2]) <= self.limits.radius and abs(d[2]) <= self.limits.vertical

    def set_goal(self, goal, now, *, planar=False):
        if self.stage != 'HOLD' or self.unhealthy(now):
            raise ValueError('require healthy HOLD')
        if goal.shape != (3,) or not np.isfinite(goal).all():
            raise ValueError('require a finite map position')
        if planar:
            # RViz 2D Goal Pose sets z=0 regardless of the current flight altitude.
            goal = np.array([goal[0], goal[1], self.origin[2]])
        if not self.inside(goal):
            raise ValueError('goal outside startup bounds')
        delta = goal - self.pose.position
        if np.linalg.norm(delta) <= self.limits.arrival:
            raise ValueError('goal already reached')
        if (self.pose.rotation.T @ delta)[0] < 0.8 * np.linalg.norm(delta):
            raise ValueError('goal outside forward cone')
        self.generation += 1
        self.goal, self.goal_at = goal, now
        # A same-altitude preview must behave like a 2D Goal Pose as well.
        self.planar = planar or abs(goal[2] - self.origin[2]) < 1e-3
        self.approach = delta.copy()
        self.stage, self.reason = 'PLAN', 'waiting for fresh FrontArc output'

    def accept(self, planner, generation, end, captured, now, *, clearance=None):
        if generation != self.generation or self.goal is None:
            return
        if now - captured > self.limits.plan_timeout or not np.isfinite(end).all():
            self.hold('late or invalid prediction')
            return
        self.poly = planner.polynomial(self.reference, end, self.goal, planar=self.planar)
        self.aim = self.goal
        if clearance is not None:
            try:
                self.poly, self.aim = clearance.segment(self.poly, self.pose, self.reference, self.goal, end, now)
            except Blocked as exc:
                self.hold(str(exc))
                return
        self.plan_at, self.poly_at = captured, now
        self.stage, self.reason = 'TRACK', 'FrontArc'

    def tick(self, now):
        if self.stage == 'IDLE':
            return None
        dt = now - self.last_tick
        self.last_tick = now
        reason = self.unhealthy(now)
        if reason or dt > 0.15 or dt <= 0 or not self.inside(self.pose.position):
            self.stop(reason or 'control timing or measured position out of bounds')
            return None
        if self.goal is not None:
            remaining = self.goal - self.pose.position
            distance = np.linalg.norm(remaining)
            closing = np.dot(remaining, self.pose.velocity) / max(distance, 1e-6)
            passed = np.dot(remaining, self.approach) <= 0
            # A curved final approach can cross the original chord plane
            # sideways. Only continue while both measured motion and the
            # checked return segment still converge within the tracking bound.
            if (passed and isinstance(self.poly, RollingArc) and distance <= self.limits.tracking_error
                    and closing > .15 and remaining @ (self.goal - self.reference[0]) > 0):
                passed = False
            # Capturing the edge of the arrival sphere at cruising speed makes
            # PX4 fly back to that edge after braking. Finish the approach first.
            if distance <= self.limits.arrival and (closing < .15 or distance < .10 or passed):
                self.hold('arrived')
            elif passed:
                self.hold('passed goal plane')
            elif now - self.goal_at > self.limits.goal_timeout:
                self.hold('goal timeout')
            elif now - (self.plan_at if self.poly else self.goal_at) > self.limits.plan_timeout:
                self.hold('no fresh prediction')
        if self.poly is not None:
            t = now - self.poly_at
            p = self.poly.get_position(t)
            v = self.poly.get_velocity(t)
            a = self.poly.get_acceleration(t)
            if (not np.isfinite([p, v, a]).all() or not self.inside(p) or
                    np.linalg.norm(v) > self.limits.max_velocity or
                    np.linalg.norm(a) > self.limits.max_acceleration):
                self.hold('reference outside limits')
            else:
                self.reference = np.array([p, v, a])
                self.yaw, _ = calculate_yaw(v, self.aim - p, self.yaw, dt, max_yaw_rate=0.15)
        if np.linalg.norm(self.reference[0] - self.pose.position) > self.limits.tracking_error:
            self.stop('excess tracking error')
            return None
        return self.reference, self.yaw
