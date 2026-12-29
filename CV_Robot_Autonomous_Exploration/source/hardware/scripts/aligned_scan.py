"""Shared FAST-LIO frame transforms for preview and field trials."""
import numpy as np
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped


def level(acc):
    up = np.array(acc, dtype=float)
    up /= np.linalg.norm(up)
    y = np.cross(up, [1.0, 0.0, 0.0])
    y /= np.linalg.norm(y)
    return np.array([np.cross(y, up), y, up])


def quaternion_matrix(q):
    q = np.asarray(q, dtype=float)
    q = q / np.linalg.norm(q)
    x, y, z, w = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])


def matrix_quaternion(matrix):
    m = np.asarray(matrix, dtype=float)
    trace = np.trace(m)
    if trace > 0:
        s = np.sqrt(trace + 1.0) * 2
        q = np.array([(m[2, 1]-m[1, 2])/s, (m[0, 2]-m[2, 0])/s,
                      (m[1, 0]-m[0, 1])/s, 0.25*s])
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        q = np.array([0.25*s, (m[0, 1]+m[1, 0])/s, (m[0, 2]+m[2, 0])/s,
                      (m[2, 1]-m[1, 2])/s])
    elif m[1, 1] > m[2, 2]:
        s = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        q = np.array([(m[0, 1]+m[1, 0])/s, 0.25*s, (m[1, 2]+m[2, 1])/s,
                      (m[0, 2]-m[2, 0])/s])
    else:
        s = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        q = np.array([(m[0, 2]+m[2, 0])/s, (m[1, 2]+m[2, 1])/s, 0.25*s,
                      (m[1, 0]-m[0, 1])/s])
    return q / np.linalg.norm(q)


def xyz(m, intensity=False):
    fields = {f.name: f.offset for f in m.fields}
    return np.column_stack(
        [
            np.ndarray(m.width * m.height, "<f4", m.data, fields[k], (m.point_step,))
            for k in (["x", "y", "z", "intensity"] if intensity else ["x", "y", "z"])
        ]
    )


def vec(p):
    return [p.x, p.y, p.z]


def points(h, pts):
    fields = [
        PointField(k, i * 4, PointField.FLOAT32, 1)
        for i, k in enumerate(("x", "y", "z", "intensity"))
    ]
    return PointCloud2(
        header=h,
        height=1,
        width=len(pts),
        fields=fields,
        is_bigendian=False,
        point_step=16,
        row_step=len(pts) * 16,
        data=np.column_stack((pts, np.zeros(len(pts)))).astype("<f4").tobytes(),
        is_dense=True,
    )


def aligned(t, pos, q, cloud, M, mount):
    p = M @ pos
    rot = M @ quaternion_matrix(q) @ mount.T
    pose = [float(p[0]), float(p[1]), float(np.arctan2(rot[1, 0], rot[0, 0]))]
    h = Header(stamp=t, frame_id="map")
    msg = Odometry(header=h, child_frame_id="sensor")
    msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = p
    r = msg.pose.pose.orientation
    r.x, r.y, r.z, r.w = matrix_quaternion(rot)
    tr = TransformStamped(header=h, child_frame_id="sensor")
    tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = p
    tr.transform.rotation = r
    return pose, TFMessage([tr]), msg, points(h, cloud @ M.T)
