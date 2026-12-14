#!/usr/bin/env python3
"""One explicitly requested Offboard descent with normal disarm after ground confirmation."""
if __name__ == '__main__':
    from frontarc.runtime import require_conda
    require_conda()

import argparse
import numpy as np
from frontarc.flight import AIR, DESCENDING, GROUND, Target


class Land:
    completion = 'DISARMED: ground and PX4 disarm confirmed. Return RC to Position.'

    def begin(self, f, now):
        f.check(now)
        if not f.armed or f.landed != AIR or not f.stationary(now):
            raise ValueError('require stable armed IN_AIR hover in OFFBOARD')
        self.base = f.pose
        self.started = now
        self.disarm_at = None
        self.descended = False

    def finished(self, f, now):
        return not f.armed and f.landed == GROUND and f.landed_at > self.started

    def step(self, f, now):
        f.check(now)
        delta = f.pose.position - self.base.position
        if not f.armed or f.landed not in (AIR, DESCENDING, GROUND):
            raise ValueError('unexpected state during landing')
        if (now - self.started > 22 or np.linalg.norm(delta[:2]) > 0.35
                or not -2.4 < delta[2] < 0.25):
            raise ValueError('landing outside limits or no ground confirmation')
        self.descended |= delta[2] < -0.15
        target = Target.hold(self.base, ground=True)
        target.velocity[2] = -0.40
        # Never infer ground from z, elapsed descent time or a single packet.
        confirmed = (self.descended and f.landed == GROUND and f.ground_since is not None
                     and f.ground_since > self.started and f.landed_at - f.ground_since >= 1.0
                     and now - f.landed_at < 0.5 and f.stationary(now, 0.8))
        if self.disarm_at is not None:
            if f.landed != GROUND or now - self.disarm_at > 4:
                raise ValueError('disarm not confirmed by PX4')
        elif confirmed:
            self.disarm_at = now
            return target, False
        return target, None


if __name__ == '__main__':
    from frontarc.vertical_io import execute
    from rclpy.utilities import remove_ros_args
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--disarm-on-ground', required=True, action='store_true')
    parser.parse_args(remove_ros_args()[1:])
    execute('land', Land())
