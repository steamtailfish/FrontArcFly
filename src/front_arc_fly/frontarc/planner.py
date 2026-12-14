"""RealSense -> FrontArc. Body axes forward/left/up, local axes ENU."""
from dataclasses import dataclass
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from .depth_image import decode_depth_image
from .poly_solver import Poly5Solver


@dataclass(frozen=True)
class Pose:
    position: np.ndarray
    velocity: np.ndarray
    rotation: np.ndarray

    @property
    def yaw(self):
        return np.arctan2(self.rotation[1, 0], self.rotation[0, 0])


def xyz(vector):
    return np.array([vector.x, vector.y, vector.z], dtype=float)


def from_mavros(msg):
    if msg.header.frame_id != 'map' or msg.child_frame_id != 'base_link':
        raise ValueError('Expected MAVROS map / base_link')
    q = msg.pose.pose.orientation
    quat = np.array([q.x, q.y, q.z, q.w])
    position = xyz(msg.pose.pose.position)
    body_velocity = xyz(msg.twist.twist.linear)
    if not (np.isfinite([position, body_velocity]).all() and 0.98 < np.linalg.norm(quat) < 1.02):
        raise ValueError('Invalid odometry')
    rotation = Rotation.from_quat(quat).as_matrix()
    return Pose(position, rotation @ body_velocity, rotation)


def prepare_depth(msg, min_valid):
    depth = decode_depth_image(msg)
    depth = cv2.resize(depth, (160, 96), interpolation=cv2.INTER_NEAREST)
    valid = np.isfinite(depth) & (depth >= 0.04)
    centre = valid[32:64, 52:108]
    if min(valid.mean(), centre.mean()) < min_valid:
        raise ValueError('Insufficient valid depth')
    depth = np.where(valid, np.minimum(depth, 20.0) / 20.0, 0.0)
    filled = cv2.inpaint(np.uint8(depth * 255), np.uint8(~valid), 1, cv2.INPAINT_NS)
    return (filled.astype(np.float32) / 255.0)[None, None]


class FrontArcPlanner:
    """NumPy equivalent of policy/state_transform.py with the exported reversed lattice."""
    def __init__(self, lattice, speed, pitch_deg):
        with np.load(lattice) as data:
            self.grid = dict(data)
        self.speed = speed
        self.accel = self.grid['amax'] * (speed / self.grid['vmax']) ** 2
        self.horizon = 2 * self.grid['radius'] / speed
        self.camera = Rotation.from_euler('y', pitch_deg, degrees=True).as_matrix()

    def observation(self, velocity, acceleration, goal):
        distance = max(np.linalg.norm(goal), 2 * self.grid['radius'])
        state = np.array([velocity / self.speed, acceleration / self.accel,
                          goal / distance], dtype=np.float32)
        grid = state @ self.grid['rotations']
        return np.ascontiguousarray(grid.reshape(15, 9).T).reshape(1, 9, 3, 5)

    def decode(self, predictions, scores):
        if not (np.isfinite(predictions).all() and np.isfinite(scores).all()):
            raise ValueError('Non-finite network output')
        index = np.argmin(scores)
        value = predictions.reshape(9, 15)[:, index]
        g = self.grid
        yaw = g['yaw'][index] + value[0] * g['yaw_diff']
        pitch = g['pitch'][index] + value[1] * g['pitch_diff']
        radius = (value[2] + 1) * g['radius']
        p = radius * np.array([np.cos(pitch)*np.cos(yaw), np.cos(pitch)*np.sin(yaw), np.sin(pitch)])
        rot = g['rotations'][index]
        return np.array([p, rot @ value[3:6] * self.speed, rot @ value[6:9] * self.accel])

    def predict(self, engine, image, pose, reference, goal, min_valid):
        depth = prepare_depth(image, min_valid)
        rotation = pose.rotation @ self.camera
        _, velocity, acceleration = reference
        # Give the network a directional goal across the full trained horizon.
        # Terminal range is enforced on the selected primitive below.
        direction = (goal - pose.position) @ rotation
        direction *= 2 * self.grid['radius'] / max(np.linalg.norm(direction), 1e-6)
        obs = self.observation(velocity @ rotation, acceleration @ rotation, direction)
        end = self.decode(*engine(depth, obs)) @ rotation.T
        end[0] += pose.position
        return end

    def polynomial(self, start, end, goal):
        # The trained lattice extends to 10 m. Keep the selected direction, but
        # stop at the remaining range when a primitive would overshoot a near goal.
        offset = end[0] - start[0]
        length = np.linalg.norm(offset)
        # Project the goal onto this ray. A primitive pointing away cannot
        # justify extending the trajectory beyond the target plane.
        remaining = max(0., np.dot(goal - start[0], offset) / max(length, 1e-6))
        duration = self.horizon
        if length > remaining:
            end = np.array([start[0] + offset * (remaining / length), np.zeros(3), np.zeros(3)])
            duration = min(duration, max(2.2, 2.5 * remaining / self.speed))
        # Poly5Solver also accepts vector coefficients (one column per ENU axis).
        return Poly5Solver(*start, *end, duration)
