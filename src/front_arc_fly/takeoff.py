#!/usr/bin/env python3
"""One explicitly requested vertical takeoff, then hand back to hover."""
if __name__ == '__main__':
    from frontarc.runtime import require_conda
    require_conda()

import argparse
import numpy as np
from frontarc.flight import AIR, ASCENDING, FLIGHT_HEIGHT, GROUND, Target


class Takeoff:
    completion = 'HOLD: takeoff height confirmed, wait for relay HOLD'

    def __init__(self, height=FLIGHT_HEIGHT):
        if not 0.5 <= height <= 1.5:
            raise ValueError('height must be 0.5 to 1.5 metres above the launch point')
        self.height = height

    def begin(self, f, now):
        f.check(now)
        if f.armed or f.landed != GROUND or not f.stationary(now):
            raise ValueError('require stationary, disarmed ON_GROUND in OFFBOARD')
        self.base = f.pose
        self.sent = self.lifted = False
        self.armed_at = self.settled = None
        self.started = now

    def finished(self, f, now):
        return (f.mode == 'OFFBOARD' and f.armed and f.landed == AIR and
                self.settled is not None and now - self.settled >= 1.0 and
                self.at_height(f))

    def at_height(self, f):
        return (abs(self.base.position[2] + self.height - f.pose.position[2]) < 0.08
                and np.linalg.norm(f.pose.velocity) < 0.10 and
                np.linalg.norm((f.pose.position - self.base.position)[:2]) < 0.20)

    def step(self, f, now):
        f.check(now)
        delta = f.pose.position - self.base.position
        if np.linalg.norm(delta[:2]) > 0.35 or not -0.20 <= delta[2] <= self.height + 0.25:
            raise ValueError('takeoff position outside limits')
        if not f.armed:
            if (self.armed_at is not None or now - self.started > 6 or f.landed != GROUND
                    or not f.stationary(now)):
                raise ValueError('arm timeout, movement or unexpected disarm')
            request = True if not self.sent else None
            self.sent = True
            return Target.hold(self.base, ground=True), request
        if not self.sent or f.landed not in (GROUND, ASCENDING, AIR):
            raise ValueError('unexpected arming or landed state')
        if self.armed_at is None:
            self.armed_at = now
        self.lifted |= f.landed == AIR
        if (self.lifted and f.landed == GROUND) or now - self.armed_at > 18:
            raise ValueError('takeoff interrupted or timed out')
        target = Target.hold(self.base)
        # Cap the lead during PX4 motor spool-up, including on slow status links.
        climb = min(self.height, 0.30 * (now - self.armed_at), delta[2] + 0.28)
        target.position[2] += climb
        target.velocity[2] = min(0.30, max(0.0, self.height - delta[2]))
        if f.landed == AIR and self.at_height(f):
            if self.settled is None:
                self.settled = now
        else:
            self.settled = None
        return target, None


if __name__ == '__main__':
    from frontarc.vertical_io import execute
    from rclpy.utilities import remove_ros_args
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--arm', required=True, action='store_true', help='request normal PX4 arming')
    parser.add_argument('--height', default=FLIGHT_HEIGHT, type=float)
    args = parser.parse_args(remove_ros_args()[1:])
    execute('takeoff', Takeoff(args.height))
