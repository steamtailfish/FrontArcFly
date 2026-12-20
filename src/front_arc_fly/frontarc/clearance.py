"""Check short-range motion against raw D455 returns in the current goal's flight band."""
import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from .depth_image import depth_to_map
from .poly_solver import Poly5Solver


class Blocked(ValueError):
    """Keep the current hover until the operator supplies a new goal."""


class RollingArc(Poly5Solver):
    """Quintic boundary solution plus a lateral term with zero endpoint P/V/A."""

    def __init__(self, reference, goal, duration, offset):
        super().__init__(*reference, goal, np.zeros(3), np.zeros(3), duration)
        self.offset = offset

    def get_position(self, t):
        u = t / self.duration
        return super().get_position(t) + self.offset * (64 * (u * (1-u))**3)

    def get_velocity(self, t):
        u = t / self.duration
        return super().get_velocity(t) + self.offset * (192 * u**2 * (1-u)**2 * (1-2*u) / self.duration)

    def get_acceleration(self, t):
        u = t / self.duration
        return super().get_acceleration(t) + self.offset * (
            384 * u * (1-u) * (1-5*u+5*u*u) / self.duration**2)

    def get_jerk(self, t):
        u = t / self.duration
        return super().get_jerk(t) + self.offset * (
            384 * (1-12*u+30*u**2-20*u**3) / self.duration**3)

    def get_snap(self, t):
        u = t / self.duration
        return super().get_snap(t) + self.offset * (
            384 * (-12+60*u-60*u**2) / self.duration**4)


class DepthClearance:
    # Costs are in metres. Two rounded points can lose sqrt(2) cells of separation.
    cell = 0.04
    rounding = np.sqrt(2) * cell
    extra_margin = .22  # allowance for the occluded face and tracking error, metres
    samples = np.linspace(0., 1., 97)[:, None, None]
    kernel = np.ones((4, 4), dtype=np.uint8)

    def __init__(self, limits, pitch, offset):
        self.limits, self.pitch = limits, pitch
        self.mount = Rotation.from_euler('y', pitch, degrees=True).as_matrix()
        self.offset = np.asarray(offset, dtype=float)
        if self.offset.shape != (3,) or not np.isfinite(self.offset).all():
            raise ValueError('Invalid D455 camera_offset_flu')
        self.required = limits.obstacle_clearance + self.rounding
        self.mid = int(np.ceil((limits.radius + self.required) / self.cell)) + 1
        self.generation = None

    def indices(self, xy):
        return np.rint((xy - self.origin) / self.cell).astype(np.int32) + self.mid

    def observe(self, depth, projection, pose, origin, goal, generation):
        if generation is None or origin is None:
            raise ValueError('Missing active goal or map origin')
        if generation != self.generation:
            self.origin = origin[:2].copy()
            self.axis = self.deadline = None
            self.coefficient = 0.
            self.braking = False
            self.final_range = min(1.2 * self.limits.speed, .5 * np.linalg.norm(goal-pose.position))
            self.free = np.ones((2*self.mid+1, 2*self.mid+1), np.uint8)
            self.distance = None
            self.generation = generation
        # Keep obstacles in view-independent map coordinates through a turn, even
        # after the camera has passed them. Do not use the RViz display cloud.
        self.projection = np.asarray(projection).reshape(3, 4)
        self.rotation = pose.rotation @ self.mount
        self.depth = depth
        self.valid = np.isfinite(depth) & (depth >= 0.04)
        # Keep the nearest valid return in each 4x4 patch. Pure decimation can
        # silently drop a thin obstacle lying between two sample columns.
        nearest = cv2.erode(np.where(self.valid, depth, np.inf), self.kernel, anchor=(0, 0))
        points = depth_to_map(nearest, projection, pose, self.pitch, self.offset, stride=4, minimum=0.04)
        lo, hi = sorted((pose.position[2], goal[2]))
        pad = self.limits.obstacle_clearance
        band = (points[:, 2] >= lo-pad) & (points[:, 2] <= hi+pad)
        pixels = self.indices(points[band, :2])
        x, y = pixels[((pixels >= 0) & (pixels <= 2*self.mid)).all(axis=1)].T
        if self.free[x, y].any():
            self.free[x, y] = 0
            self.distance = cv2.distanceTransform(self.free, cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * self.cell

    def gaps(self, xy):
        ij = self.indices(xy)
        if (ij < 0).any() or (ij > 2*self.mid).any():
            raise Blocked('path outside observed area')
        return self.distance[ij[..., 0], ij[..., 1]]

    def visible_sides(self, pose, start, goal):
        """Look for measured free space beside the surface blocking the direct line."""
        line = np.linspace(start, goal, 97)
        face = line[self.gaps(line[:, :2]).argmin()]
        # Probe either side at flight height, in metres. A wall truncated by
        # the image border must not look like a gap beyond the last pixel.
        offsets = self.required + np.arange(24) * self.cell
        probes = face + np.array([-1., 1.])[:, None, None] * offsets[None, :, None] * self.axis
        camera = pose.position + pose.rotation @ self.offset
        f, l, u = np.moveaxis((probes - camera) @ self.rotation, -1, 0)
        p = self.projection
        x = np.rint(p[0, 2] - p[0, 0]*l/np.maximum(.04, f)).astype(int)
        y = np.rint(p[1, 2] - p[1, 1]*u/np.maximum(.04, f)).astype(int)
        h, w = self.depth.shape
        visible = (f > .04) & (x >= 0) & (x < w) & (y >= 0) & (y < h)
        measured = self.depth[y.clip(0, h-1), x.clip(0, w-1)]
        beyond = visible & np.isfinite(measured) & (measured > f + self.extra_margin)
        # Require adjacent supporting rays. Full path clearance and the
        # validity of the immediate direction are checked separately.
        return (beyond[:, :-2] & beyond[:, 1:-1] & beyond[:, 2:]).any(axis=1)

    def rolling(self, pose, reference, goal, prediction, now):
        start = reference[0]
        if self.axis is None:
            delta = goal[:2] - start[:2]
            distance = np.linalg.norm(delta)
            if distance < self.limits.arrival:
                raise Blocked('no clear approach')
            self.axis = np.array([-delta[1], delta[0], 0.]) / distance
            self.open_sides = self.visible_sides(pose, start, goal)
            # Budget for lateral travel and a rest-to-rest speed profile.
            length = distance + 2 * self.limits.obstacle_clearance
            self.horizon = max(4., 2.65 * length / self.limits.speed)

        duration = max(.8, self.deadline - now) if self.deadline is not None else self.horizon
        offset = self.select_offset(reference, goal, prediction, duration)
        path = RollingArc(reference, goal, duration, offset)
        # Lead the turn with the camera. Only align in place before departure.
        ahead = path.get_position(self.samples[:, 0] * duration) - start
        lengths = np.linalg.norm(ahead, axis=1)
        direction = ahead[np.argmax(lengths >= min(.55, lengths.max()))]
        aim = start + direction / max(np.linalg.norm(direction), .001)
        self.coefficient = (offset @ self.axis) / duration**6
        if self.deadline is None:
            if (np.linalg.norm(reference[1]) < .01 and np.linalg.norm(reference[2]) < .01
                    and direction @ pose.rotation[:, 0] < .92*np.linalg.norm(direction)):
                return Poly5Solver(*reference, start, np.zeros(3), np.zeros(3), 1.), aim
            self.deadline = now + duration
        return path, aim

    def select_offset(self, reference, goal, prediction, duration):
        start = reference[0]
        # The restricted tail of a sixth degree curve has the same leading
        # coefficient in physical time. Include that exact continuation.
        prior = self.coefficient * duration**6
        if self.deadline is None and self.coefficient == 0.:
            negative, positive = self.open_sides
            choices = np.arange(-self.limits.radius, self.limits.radius, self.cell)
            choices = choices[((choices < 0) & negative) | ((choices > 0) & positive)]
            if not choices.size:
                raise Blocked('no clear detour')
        else:
            # Bound changes in initial jerk as the remaining horizon shrinks.
            span = min(.45, .002 * duration**3)
            choices = prior + span * np.arange(-15, 16) / 15
        offsets = choices[:, None] * self.axis
        t = self.samples * duration
        curves = RollingArc(reference, goal, duration, offsets)
        points = curves.get_position(t)
        xy = points[:, :, :2]
        # Samples x candidates x xyz. Each candidate shares the same vertical
        # motion. Check the entire horizon, not only the next command.
        def norm(v):
            return np.sqrt(np.einsum('ijk,ijk->ij', v, v))

        steps = norm(np.diff(xy, axis=0))
        safe = norm(xy - self.origin).max(axis=0) <= self.limits.radius
        safe &= np.abs(points[:, :, 2] - goal[2]).max(axis=0) <= self.limits.vertical
        safe &= norm(curves.get_velocity(t)).max(axis=0) <= self.limits.max_velocity
        safe &= norm(curves.get_acceleration(t)).max(axis=0) <= self.limits.max_acceleration
        if not safe.any():
            raise Blocked('no clear detour')
        xy, steps, offsets = xy[:, safe], steps[:, safe], offsets[safe]
        margin = self.gaps(xy).min(axis=0) - steps.max(axis=0)/2
        # Reserve extra space for the far face hidden behind a depth return.
        reserve = self.extra_margin if self.deadline is None else 0.
        safe = margin >= self.required + reserve
        if not safe.any():
            raise Blocked('no clear detour')
        preferred = prediction[0, :2] - start[:2]
        preferred /= max(np.linalg.norm(preferred), 1e-6)
        # Score the next 1.5 seconds or the first third of a short approach.
        look_idx = max(1, round(min(1/3, 1.5/duration) * (len(t)-1)))
        look = xy[look_idx] - start[:2]
        align = (look @ preferred) / np.maximum(np.linalg.norm(look, axis=1), .01)
        # During initial alignment keep the chosen side even if a new camera
        # heading makes the model favour the opposite opening.
        change = np.linalg.norm(offsets - prior*self.axis, axis=1)
        cost = steps.sum(axis=0) - .35 * align + 4 * np.maximum(self.required + self.extra_margin - margin, 0.)
        if self.deadline is not None:
            # Penalize deviation from the last curve but allow fresh depth and
            # the newly selected network direction to reshape the remaining arc.
            cost += 18 * change**2 + .75 * change
        elif self.coefficient != 0.:
            cost += 2 * change
        return offsets[np.argmin(np.where(safe, cost, np.inf))]

    def segment(self, nominal, pose, reference, goal, prediction, now):
        poly, aim = self.route(nominal, pose, reference, goal, prediction, now)
        # A good overall valid-pixel fraction can hide a depth hole exactly in
        # the direction of travel. Check the immediate leg before advancing.
        samples = poly.get_position(np.linspace(0., poly.duration, 32)[:, None])
        directions = samples - reference[0]
        lengths = np.linalg.norm(directions, axis=1)
        if lengths.max() > self.limits.arrival:
            # A bearing is a vector, so only rotate it. The camera translation
            # is already applied to the 3-D obstacle positions in observe().
            first = np.flatnonzero(lengths >= min(.65, lengths.max()))[0]
            f, l, u = directions[first] @ self.rotation
            if f <= 0:
                raise Blocked('path outside forward camera')
            fx, fy = self.projection[0, 0], self.projection[1, 1]
            x = round(self.projection[0, 2] - l * fx / f)
            y = round(self.projection[1, 2] - u * fy / f)
            radius = max(1, round(.04 * min(fx, fy)))
            h, w = self.valid.shape
            if not (radius <= x < w-radius and radius <= y < h-radius):
                raise Blocked('path outside forward camera')
            if self.valid[y-radius:y+radius+1, x-radius:x+radius+1].mean() < self.limits.min_valid:
                raise Blocked('missing depth on planned path')
        return poly, aim

    def route(self, nominal, pose, reference, goal, prediction, now):
        start = reference[0]
        if self.distance is not None and self.gaps(
                np.array([pose.position[:2], start[:2], goal[:2]])).min() < self.required:
            raise Blocked('vehicle or goal too close to obstacle')
        if self.axis is not None or (self.distance is not None and
                self.gaps(np.linspace(start[:2], goal[:2], 96)).min() < self.required):
            return self.rolling(pose, reference, goal, prediction, now)
        if not self.braking:
            if np.linalg.norm(goal-start) > self.final_range and self.clear(nominal):
                return nominal, goal
            self.braking = True
            self.brake_until = now + max(2.2, 1.875*np.linalg.norm(goal-start)/(.60*self.limits.speed))
        duration = max(.8, self.brake_until-now)
        poly = Poly5Solver(*reference, goal, np.zeros(3), np.zeros(3), duration)
        if not self.clear(poly):
            raise Blocked('obstacle on planned path')
        return poly, goal

    def clear(self, poly):
        points = poly.get_position(np.linspace(0., poly.duration, 96)[:, None])
        if not np.isfinite(points).all():
            return False
        if self.distance is None:
            return True
        spacing = np.linalg.norm(np.diff(points[:, :2], axis=0), axis=1).max()
        return self.gaps(points[:, :2]).min() >= self.required + spacing / 2
