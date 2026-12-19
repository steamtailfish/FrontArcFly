#!/usr/bin/env python3
"""Read-only installation checks. No ROS nodes, service calls or PX4 connection."""
import ctypes
import importlib
from pathlib import Path
import platform
import shutil
import subprocess
import sys


def require(ok, detail):
    if not ok:
        raise RuntimeError(detail)


def verify_jetson():
    def version(pkg):
        result = subprocess.run(['dpkg-query', '-W', '-f=${Version}', pkg],
                                text=True, capture_output=True)
        if result.returncode:
            raise SystemExit(f'Missing {pkg}. Run deployment on a Jetson with JetPack 6.2.3.')
        return result.stdout

    require(platform.machine() == 'aarch64', 'Need Jetson aarch64')
    require(version('nvidia-l4t-core').startswith('36.5.2'), 'Expected L4T 36.5.2')
    require(version('nvidia-jetpack').startswith('6.2.3'), 'Expected nvidia-jetpack 6.2.3')
    import tensorrt as trt
    from frontarc.engine import cuda_runtime
    require(Path(trt.__file__).resolve().is_relative_to('/usr/lib/python3.10/dist-packages'),
            'Use the JetPack TensorRT bindings, remove pip/conda TensorRT')
    require(trt.__version__.startswith('10.3.'), 'Expected TensorRT 10.3')
    print('TensorRT', trt.__version__)
    for name in ('execute_async_v3', 'set_tensor_address'):
        require(hasattr(trt.IExecutionContext, name), name)
    library = cuda_runtime()
    count = ctypes.c_int()
    require(library.cudaGetDeviceCount(ctypes.byref(count)) == 0 and count.value > 0, 'CUDA device unavailable')
    require(shutil.which('trtexec') or Path('/usr/src/tensorrt/bin/trtexec').is_file(), 'Install libnvinfer-bin')


def verify_ros():
    """Exercise the same installed Humble packages on Jetson and in the CPU test image."""
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    executables = Path(get_package_prefix('front_arc_fly')) / 'lib/front_arc_fly'
    sys.path.insert(0, str(executables))
    from frontarc.runtime import require_conda
    require_conda()
    import cv2
    import numpy as np
    import scipy
    import rclpy
    from rclpy.type_support import check_for_type_support
    from rclpy.publisher import Publisher
    from rclpy.subscription import Subscription
    from mavros_msgs.msg import ExtendedState, PositionTarget, State
    from mavros_msgs.srv import CommandBool, CommandLong
    from std_srvs.srv import Trigger
    from sensor_msgs.msg import Image, CameraInfo, PointCloud2
    from visualization_msgs.msg import MarkerArray
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    require('VERSION_ID="22.04"' in Path('/etc/os-release').read_text(), 'Need Ubuntu Jammy')
    for module in (cv2, np, scipy):
        require(Path(module.__file__).resolve().is_relative_to('/usr/lib/python3/dist-packages'),
                f'Expected Ubuntu {module.__name__}, loaded {module.__file__}. '
                'Use a clean frontarc Python 3.10 environment.')
    print('FrontArc Python', sys.executable)
    print('OpenCV', cv2.__version__, 'NumPy', np.__version__, 'SciPy', scipy.__version__)
    require(hasattr(Publisher, 'wait_for_all_acked') and hasattr(Subscription, 'topic_name'), 'rclpy API')
    require(hasattr(rclpy, 'try_shutdown') and '/humble/' in rclpy.__file__, 'Source Humble')
    for srv in (CommandBool, CommandLong, Trigger):
        check_for_type_support(srv)
        srv.Request()
        srv.Response()
    for msg in (Odometry, State, ExtendedState, PositionTarget, Image, CameraInfo,
                PointCloud2, MarkerArray, PoseStamped, TransformStamped, String):
        check_for_type_support(msg)
        msg()
    require((ExtendedState.LANDED_STATE_ON_GROUND, ExtendedState.LANDED_STATE_IN_AIR,
             ExtendedState.LANDED_STATE_TAKEOFF, ExtendedState.LANDED_STATE_LANDING) == (1, 2, 3, 4),
            'ExtendedState constants')
    from frontarc.flight import POSITION, VERTICAL_RATE
    m = PositionTarget
    require(m.FRAME_LOCAL_NED == 1 and POSITION == (m.IGNORE_AFX | m.IGNORE_AFY | m.IGNORE_AFZ |
            m.IGNORE_YAW_RATE) and VERTICAL_RATE == (POSITION | m.IGNORE_PZ), 'PositionTarget constants')
    for pkg in ('ros2launch', 'ros2pkg', 'ros2run', 'ros2service', 'ros2topic',
                'launch_xml', 'rviz_default_plugins'):
        get_package_prefix(pkg)
    # ros-humble-librealsense2 is a native library without an ament package marker.
    ctypes.CDLL('librealsense2.so')
    ctypes.CDLL('libfrontarc_depth_display.so')
    share = Path(get_package_share_directory('front_arc_fly'))
    require((share/'frontarc_plugins.xml').is_file(), 'Missing FrontArc RViz plugin description')
    for name in ('bringup.launch.xml', 'orin.launch.py'):
        require((share/'launch'/name).is_file(), f'Missing {name}, rebuild front_arc_fly')
    for name in ['frontarc.onnx', 'lattice.npz', 'reference.npz']:
        require((share/'models'/name).is_file(), name)
    for filename in ('frontarc.rviz', 'orin_nx.yaml', 'depth_fastdds.xml'):
        require((share/'config'/filename).is_file(), f'Missing {filename}, rebuild front_arc_fly')
    for pkg, name in (('rviz2', 'rviz2'), ('mavros', 'mavros_node'),
                      ('realsense2_camera', 'realsense2_camera_node')):
        binary = Path(get_package_prefix(pkg)) / 'lib' / pkg / name
        require(shutil.which(str(binary)), f'Missing executable: {binary}')
    require((share/'models/frontarc.onnx').stat().st_size > 10**6, 'Missing binary ONNX model')
    require((Path(get_package_share_directory('mavros'))/'launch/px4.launch').is_file(), 'MAVROS launch')
    launch = Path(get_package_share_directory('realsense2_camera'))/'launch/rs_launch.py'
    require('depth_module.depth_profile' in launch.read_text(), 'Check RealSense launch API')
    require(any((Path(base)/'GeographicLib/geoids/egm96-5.pgm').is_file()
                for base in ['/usr/share', '/usr/local/share']), 'Missing egm96-5.pgm')
    for name in ('setpoint_bridge.py', 'takeoff.py', 'land.py', 'frontarc_node.py', 'frontarc_view.py', 'goal.py'):
        require(shutil.which(str(executables / name)), f'Not executable: {name}')
        # Import installed entry points without entering __main__ or opening a connection.
        importlib.import_module(Path(name).stem)
    importlib.import_module('frontarc.vertical_io')
    print('FrontArc Humble dependencies PASS')


if __name__ == '__main__':
    verify_ros()
    verify_jetson()
    print('FrontArc Jetson dependencies PASS. Still run bench_humble.py with the engine.')
