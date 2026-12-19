"""Check short-range motion against raw D455 returns in the current goal's flight band."""
import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from .depth_image import depth_to_map
from .poly_solver import Poly5Solver


class Blocked(ValueError):
    """Keep the current hover until the operator supplies a new goal."""


class DepthClearance:
    # Costs are in metres. Two rounded points can lose sqrt(2) cells of separation.
    cell = 0.04
    rounding = np.sqrt(2) * cell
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
            self.via = self.turn_at = self.destination = None
            self.detouring = False
            self.final_range = min(1.2 * self.limits.speed, .5 * np.linalg.norm(goal-pose.position))
            self.free = np.ones((2*self.mid+1, 2*self.mid+1), np.uint8)
            self.distance = None
            self.generation = generation
        # Keep obstacles in view-independent map coordinates through a turn, even
        # after the camera has passed them. Do not use the RViz display cloud.
        self.projection = np.asarray(projection).reshape(3, 4)
        self.rotation = pose.rotation @ self.mount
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

    def bend(self, start, goal, preferred):
        # Test both legs of each bend. Among clear routes prefer short ones that
        # agree with the network's selected direction. Lock the side for this goal.
        delta = goal - start
        length = np.linalg.norm(delta)
        if length < self.limits.arrival:
            raise Blocked('no clear approach')
        side = np.array([-delta[1], delta[0]]) / length
        along, lateral = np.meshgrid(np.linspace(0.2, 0.8, 9),
                                     np.arange(0.2, self.limits.radius, 0.08))
        base = start + along.reshape(-1, 1) * delta
        offsets = lateral.reshape(-1, 1) * side
        candidates = np.vstack((base + offsets, base - offsets))
        candidates = candidates[np.linalg.norm(candidates-self.origin, axis=1) < self.limits.radius-0.1]
        for end in (start, goal):
            if not len(candidates):
                break
            samples = np.linspace(end, candidates, 96)
            # Reserve more room on the exit leg for surfaces occluded when the
            # D455 first sees the front face, and for settling at the corner.
            candidates = candidates[self.gaps(samples).min(axis=0) >= self.required+0.22]
        if not len(candidates):
            raise Blocked('no clear detour')
        first = candidates - start
        lengths = np.linalg.norm(first, axis=1)
        direction = preferred / max(np.linalg.norm(preferred), 1e-6)
        cost = lengths + np.linalg.norm(candidates-goal, axis=1) - 0.35 * (first @ direction) / lengths
        return candidates[np.argmin(cost)]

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
        if not self.detouring:
            direct = np.linspace(start[:2], goal[:2], 96)
            if self.distance is not None and self.gaps(direct).min() < self.required:
                xy = self.bend(start[:2], goal[:2], prediction[0, :2]-start[:2])
                self.via = np.array([*xy, goal[2]])
            elif np.linalg.norm(goal-start) > self.final_range and self.clear(nominal):
                return nominal, goal
            # Near a visible, clear goal, brake towards the actual clicked
            # position. A distant lattice primitive can miss it to one side.
            self.detouring = True

        if self.via is not None and np.linalg.norm(self.via-pose.position) < 0.16:
            self.turn_at = self.via
            self.via = None
        aim = self.via if self.via is not None else goal
        # Face the new leg before moving towards it. A forward depth imager
        # cannot check a large change of direction from the old heading.
        direction = aim[:2] - pose.position[:2]
        distance = np.linalg.norm(direction)
        if distance > 0.25 and direction @ pose.rotation[:2, 0] < np.cos(np.deg2rad(24))*distance:
            if self.turn_at is None:
                self.turn_at = start.copy()
            aim_pos = self.turn_at
        else:
            self.turn_at = None
            aim_pos = aim
        # Re-check the remaining polynomial on every image, without repeatedly
        # extending its horizon. Otherwise braking starts too late at each bend.
        if self.destination is None or not np.array_equal(self.destination, aim_pos):
            self.destination = aim_pos.copy()
            # A rest-to-rest quintic peaks at 1.875 times its mean speed.
            # Allow more braking room on the short legs around an obstacle.
            travel = np.linalg.norm(aim_pos - start)
            self.deadline = now + max(2.2, 1.875 * travel / (0.60 * self.limits.speed))
        duration = max(0.8, self.deadline - now)
        poly = Poly5Solver(*reference, aim_pos, np.zeros(3), np.zeros(3), duration)
        if not self.clear(poly):
            raise Blocked('obstacle on planned path')
        return poly, aim

    def clear(self, poly):
        points = poly.get_position(np.linspace(0., poly.duration, 96)[:, None])
        if not np.isfinite(points).all():
            return False
        if self.distance is None:
            return True
        spacing = np.linalg.norm(np.diff(points[:, :2], axis=0), axis=1).max()
        return self.gaps(points[:, :2]).min() >= self.required + spacing / 2
