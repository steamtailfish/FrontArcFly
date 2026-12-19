"""Decode ROS depth images into native-endian float32 metres."""
import numpy as np
from scipy.spatial.transform import Rotation


def decode_depth_image(message):
    formats = {'32FC1': 'f4', '16UC1': 'u2'}
    if message.encoding not in formats:
        raise ValueError(f"Unsupported depth encoding: {message.encoding}; expected 32FC1 or 16UC1")
    dtype = np.dtype(('>' if message.is_bigendian else '<') + formats[message.encoding])
    height, width, step = int(message.height), int(message.width), int(message.step)
    if height <= 0 or width <= 0 or step < width * dtype.itemsize:
        raise ValueError('Invalid depth image dimensions or row stride')
    buffer = memoryview(message.data)
    if buffer.nbytes < height * step:
        raise ValueError('Depth image data is shorter than height * step')
    view = np.ndarray((height, width), dtype=dtype, buffer=buffer,
                      strides=(step, dtype.itemsize))
    # OpenCV and TensorRT expect native-endian arrays, including before resizing.
    depth = view.astype(np.float32, copy=True)
    if message.encoding == '16UC1':
        depth /= 1000.0
    return depth


def depth_to_map(depth, projection, pose, pitch_deg, offset, stride=8, minimum=0.15):
    """Back-project rectified depth (metres) using the depth imager's CameraInfo.P."""
    p = np.asarray(projection).reshape(3, 4)
    fx, fy, cx, cy = p[0, 0], p[1, 1], p[0, 2], p[1, 2]
    if not np.isfinite(p).all() or min(fx, fy) <= 0:
        raise ValueError('Invalid depth CameraInfo.P')
    sampled = depth[::stride, ::stride]
    v, u = np.nonzero(np.isfinite(sampled) & (sampled >= minimum) & (sampled <= 8.0))
    z = sampled[v, u]
    # Optical right/down/forward -> forward/left/up, then camera mount -> vehicle.
    flu = np.column_stack((z, (cx - u * stride) * z / fx, (cy - v * stride) * z / fy))
    mount = Rotation.from_euler('y', pitch_deg, degrees=True).as_matrix()
    return (flu @ mount.T + offset) @ pose.rotation.T + pose.position
