"""Display geometry in MAVROS map (ENU). Never feed display clouds into inference."""
import numpy as np
from scipy.spatial.transform import Rotation


def depth_to_map(depth, projection, pose, pitch_deg, offset, stride=8):
    """Back-project rectified depth (metres) using the depth imager's CameraInfo.P."""
    p = np.asarray(projection).reshape(3, 4)
    fx, fy, cx, cy = p[0, 0], p[1, 1], p[0, 2], p[1, 2]
    if not np.isfinite(p).all() or min(fx, fy) <= 0:
        raise ValueError('Invalid depth CameraInfo.P')
    sampled = depth[::stride, ::stride]
    v, u = np.nonzero(np.isfinite(sampled) & (sampled >= 0.15) & (sampled <= 8.0))
    z = sampled[v, u]
    # Optical right/down/forward -> forward/left/up, then camera mount -> vehicle.
    flu = np.column_stack((z, (cx - u * stride) * z / fx, (cy - v * stride) * z / fy))
    mount = Rotation.from_euler('y', pitch_deg, degrees=True).as_matrix()
    return (flu @ mount.T + offset) @ pose.rotation.T + pose.position


def nearest_pose(history, stamp, tolerance):
    if not history:
        return None
    t, pose = min(history, key=lambda item: abs(item[0] - stamp))
    return pose if abs(t - stamp) <= tolerance else None


def trajectory_points(poly):
    return poly.get_position(np.linspace(0, poly.duration, 64)[:, None])


def xyz_cloud(points, stamp):
    from sensor_msgs.msg import PointCloud2, PointField
    xyz = np.ascontiguousarray(points, dtype='<f4').reshape(-1, 3)
    cloud = PointCloud2()
    cloud.header.frame_id, cloud.header.stamp = 'map', stamp
    cloud.height, cloud.width = 1, len(xyz)
    cloud.fields = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
                    for i, name in enumerate('xyz')]
    cloud.is_bigendian = False
    cloud.point_step, cloud.row_step = 12, 12 * cloud.width
    cloud.is_dense = bool(np.isfinite(xyz).all())
    cloud.data = xyz.tobytes()
    return cloud


def flight_markers(ctrl, stamp, ready):
    from visualization_msgs.msg import Marker, MarkerArray

    def marker(key, kind, position, scale, color):
        m = Marker()
        m.header.frame_id, m.header.stamp = 'map', stamp
        m.ns, m.id, m.type = 'frontarc', key, kind
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, position)
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = scale
        m.color.r, m.color.g, m.color.b, m.color.a = (*color, 1.0)
        m.lifetime.nanosec = 400_000_000
        return m

    pose = ctrl.pose
    arrow = marker(0, Marker.ARROW, pose.position, (0.35, 0.09, 0.09), (0.0, 1.0, 1.0))
    arrow.pose.orientation.z = float(np.sin(pose.yaw / 2))
    arrow.pose.orientation.w = float(np.cos(pose.yaw / 2))
    label = marker(1, Marker.TEXT_VIEW_FACING, pose.position + [0., -0.25, 0.15],
                   (0., 0., 0.14), (1., 1., 1.) if ready else (1., 0.4, 0.1))
    label.text = f"{ctrl.stage}  depth={'ok' if ready else 'unavailable'}"
    target = marker(2, Marker.SPHERE, ctrl.goal if ctrl.goal is not None else pose.position,
                    (0.18, 0.18, 0.18), (1., 0.85, 0.0))
    if ctrl.goal is None:
        target.action = Marker.DELETE
    return MarkerArray(markers=[arrow, label, target])
