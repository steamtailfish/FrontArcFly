"""Decode ROS depth images into native-endian float32 metres."""
import numpy as np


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
