"""Offboard command handoff. Times are monotonic seconds, positions are local ENU."""
from dataclasses import dataclass
import math
import numpy as np
from .poly_solver import wrap_to_pi

UNKNOWN, GROUND, AIR, ASCENDING, DESCENDING = range(5)
POSITION = 64 | 128 | 256 | 2048  # ignore acceleration and yaw rate
VERTICAL_RATE = POSITION | 4       # ignore position.z only
FLIGHT_HEIGHT = 1.0  # metres above the disarmed takeoff pose, not absolute map z


@dataclass
class Target:
    position: np.ndarray
    velocity: np.ndarray
    yaw: float
    mask: int = POSITION

    @classmethod
    def hold(cls, pose, ground=False):
        return cls(pose.position.copy(), np.zeros(3), pose.yaw,
                   VERTICAL_RATE if ground else POSITION)


class Feedback:
    def __init__(self):
        self.pose = None
        self.odom_at = self.state_at = self.landed_at = -math.inf
        self.mode = ''
        self.connected = self.armed = False
        self.landed = UNKNOWN
        self.fault = ''
        self.initial_error = ''
        self.still_since = None
        self.ground_since = None

    def invalid_motion(self, reason):
        # The first LOCAL_POSITION_NED can arrive before MAVROS has an attitude.
        # Do not start the stationary interval until we have a valid pose.
        if self.pose is None and not self.armed and self.mode in ('', 'POSCTL'):
            self.initial_error = reason
            return
        self.fault = reason

    def motion(self, pose, now):
        if now <= self.odom_at:
            return
        self.initial_error = ''
        if self.pose is not None and (now - self.odom_at > 0.2 or
                np.linalg.norm(pose.position - self.pose.position) > 0.4 or
                abs(wrap_to_pi(pose.yaw - self.pose.yaw)) > 0.45):
            self.fault = 'odometry gap or jump'
        self.pose, self.odom_at = pose, now
        if np.linalg.norm(pose.velocity) > 0.12 or pose.rotation[2, 2] < 0.96:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = now

    def landing(self, value, now):
        if now <= self.landed_at:
            return
        if value != GROUND:
            self.ground_since = None
        elif self.landed != GROUND or now - self.landed_at > 2.5:
            self.ground_since = now
        self.landed, self.landed_at = value, now

    def stationary(self, now, duration=0.6):
        return self.still_since is not None and now - self.still_since >= duration

    def check(self, now, offboard=True):
        if self.fault:
            raise ValueError(self.fault)
        if self.pose is None or now - self.odom_at > 0.20:
            raise ValueError(self.initial_error or 'stale odometry')
        if not self.connected or now - min(self.landed_at, self.state_at) > 2.5:
            raise ValueError('stale or disconnected MAVROS')
        if self.landed not in (GROUND, AIR, ASCENDING, DESCENDING):
            raise ValueError('unknown landed state')
        if offboard and self.mode != 'OFFBOARD':
            raise ValueError('pilot or PX4 left OFFBOARD')


class Relay:
    """One physical publisher, one expiring input at a time. No arming or mode calls."""
    def __init__(self):
        self.stage = 'WAIT'
        self.role = None
        self.reason = 'waiting for stationary POSCTL on ground'
        self.last_tick = self.last_command = -math.inf
        self.was_armed = False
        self.target = None
        self.flight_z = None

    def stop(self, reason):
        self.stage, self.reason, self.role, self.target = 'STOP', reason, None, None

    def acquire(self, role, f, now):
        f.check(now)
        if self.role or self.stage != 'HOLD' or now - self.last_tick > 0.1:
            raise ValueError('relay must be in HOLD with no active input')
        if role == 'takeoff':
            if f.armed or f.landed != GROUND or not f.stationary(now, 1.0):
                raise ValueError('require stationary, disarmed ON_GROUND')
            self.flight_z = None
        elif role in ('planner', 'land'):
            if not f.armed or f.landed != AIR or not f.stationary(now):
                raise ValueError('require stable armed IN_AIR hover')
            if role == 'planner' and self.flight_z is None:
                raise ValueError('missing takeoff origin')
        else:
            raise ValueError('unknown command source')
        self.role, self.stage, self.reason = role, 'CONNECTING', role
        self.last_command = now

    def expired(self, now):
        return now - self.last_command > (3.0 if self.stage == 'CONNECTING' else 0.16)

    def accept(self, target, f, now):
        if not self.role or now <= self.last_command:
            return
        if self.expired(now):
            return
        if (not np.isfinite([target.position, target.velocity]).all() or
                not math.isfinite(target.yaw) or abs(target.yaw) > math.pi + 1e-5 or
                np.linalg.norm(target.velocity) > 1.5):
            raise ValueError('invalid input')
        if self.role == 'planner' and target.mask != POSITION:
            raise ValueError('unexpected planner mask')
        if self.role in ('takeoff', 'land') and np.any(target.velocity[:2]):
            raise ValueError('unexpected horizontal velocity')
        if self.role == 'takeoff' and not f.armed:
            if target.mask != VERTICAL_RATE or np.any(target.velocity):
                return  # state messages can reach the two processes one heartbeat apart
            # The disarmed handshake carries the same ground pose used by Takeoff.
            if self.flight_z is None:
                if abs(target.position[2] - f.pose.position[2]) > 0.05:
                    raise ValueError('inconsistent takeoff origin')
                self.flight_z = float(target.position[2]) + FLIGHT_HEIGHT
        if self.role == 'land' and (target.mask != VERTICAL_RATE or not -0.45 <= target.velocity[2] <= 0):
            raise ValueError('unexpected landing reference')
        if target.mask not in (POSITION, VERTICAL_RATE):
            raise ValueError('unsupported type mask')
        self.target, self.last_command, self.stage = target, now, 'ACTIVE'

    def tick(self, f, now):
        if self.stage == 'STOP':
            return
        if self.stage == 'WAIT':
            if f.fault:
                self.stop(f.fault)
                return
            try:
                f.check(now, offboard=False)
            except ValueError as exc:
                self.reason = str(exc)
                return
            if f.armed or f.mode != 'POSCTL' or f.landed != GROUND or not f.stationary(now, 1.0):
                self.reason = 'require stationary, disarmed POSCTL on ground'
                return
            self.stage, self.reason = 'PRESTREAM', 'keep Position selected'
            self.started = self.last_tick = now
            self.target = Target.hold(f.pose, ground=True)
        try:
            f.check(now, offboard=self.stage not in ('PRESTREAM', 'READY'))
            if now - self.last_tick > 0.15:
                raise ValueError('control timer stalled')
            self.last_tick = now
            if self.stage in ('PRESTREAM', 'READY'):
                if f.armed or f.landed != GROUND or f.mode not in ('POSCTL', 'OFFBOARD'):
                    raise ValueError('unexpected state before handoff')
                # The operator may lift the disarmed airframe to check odometry.
                # Discard the old setpoint and require a full new prestream.
                if f.mode == 'POSCTL' and not f.stationary(now, 1.0):
                    self.stage, self.reason = 'WAIT', 'ground motion, waiting for stationary POSCTL'
                    self.target = None
                    return
                if self.stage == 'READY' and f.mode == 'OFFBOARD':
                    self.stage, self.reason = 'HOLD', 'waiting for takeoff program'
                elif f.mode == 'OFFBOARD':
                    raise ValueError('OFFBOARD before READY')
                elif now - self.started >= 2.0:
                    self.stage, self.reason = 'READY', 'select OFFBOARD'
            if not f.armed and not self.was_armed and not f.stationary(now, 1.0):
                raise ValueError('moved before arm, restart on ground')
            if self.was_armed and not f.armed:
                raise ValueError('PX4 disarmed')
            if f.armed and not self.was_armed and self.role != 'takeoff':
                raise ValueError('unexpected arm')
            self.was_armed |= f.armed
            if self.role and self.expired(now):
                if f.armed and f.landed != AIR:
                    raise ValueError('input lost during ground transition')
                hover = Target.hold(f.pose, ground=not f.armed)
                # Do not recapture the small height error on a settled takeoff.
                # An interrupted climb must still hold the measured position.
                if (self.role == 'takeoff' and f.armed and self.stage == 'ACTIVE'
                        and self.target.mask == POSITION and f.stationary(now)
                        and abs(self.target.position[2]-f.pose.position[2]) < 0.08
                        and abs(self.target.velocity[2]) < 0.08):
                    hover.position[2] = self.target.position[2]
                self.role, self.stage, self.reason = None, 'HOLD', 'input ended'
                self.target = hover
            if f.armed and self.role in ('planner', None) and f.landed != AIR:
                raise ValueError('unexpected landed state')
            if not f.armed and f.landed != GROUND:
                raise ValueError('unexpected motion before arm')
            if self.role == 'planner' and not f.armed:
                raise ValueError('not armed')
            error = self.target.position - f.pose.position
            if self.target.mask == VERTICAL_RATE:
                error[2] = 0
            if np.linalg.norm(error) > 0.6:
                raise ValueError('reference exceeds tracking limit')
            return self.target
        except ValueError as exc:
            self.stop(str(exc))
