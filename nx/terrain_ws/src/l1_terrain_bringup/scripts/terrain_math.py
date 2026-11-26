"""ROS-independent SE3 and exact time pairing for preview-only terrain processing."""
import math
import numpy as np


def stamp_ns(stamp):
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        raise ValueError('Invalid ROS timestamp')
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def rotation(q):
    q = np.asarray(q, dtype=float)
    norm = np.linalg.norm(q)
    if q.shape != (4,) or not np.isfinite(q).all() or abs(norm - 1) > .05:
        raise ValueError('Invalid quaternion')
    x, y, z, w = q / norm
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def quaternion(R):
    R = np.asarray(R, dtype=float)
    if not np.isfinite(R).all() or not np.allclose(R.T @ R, np.eye(3), atol=1e-5):
        raise ValueError('Invalid rotation')
    if np.linalg.det(R) < .999:
        raise ValueError('Rotation is not proper')
    tr = np.trace(R)
    if tr > 0:
        s = math.sqrt(1 + tr) * 2
        q = [(R[2,1]-R[1,2])/s, (R[0,2]-R[2,0])/s, (R[1,0]-R[0,1])/s, s/4]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = math.sqrt(1 + R[i,i] - R[j,j] - R[k,k]) * 2
        q = np.zeros(4)
        q[i] = s/4
        q[j] = (R[j,i]+R[i,j])/s
        q[k] = (R[k,i]+R[i,k])/s
        q[3] = (R[k,j]-R[j,k])/s
    q = np.asarray(q)
    return q / np.linalg.norm(q)


def rigid(value):
    T = np.asarray(value, dtype=float)
    if (T.shape != (4,4) or not np.isfinite(T).all()
            or not np.allclose(T[3], [0,0,0,1], atol=1e-8)
            or not np.allclose(T[:3,:3].T @ T[:3,:3], np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(T[:3,:3]), 1, atol=1e-5)):
        raise ValueError('Invalid rigid calibration')
    return T


def base_pose(T_world_imu, T_base_imu):
    return T_world_imu @ np.linalg.inv(T_base_imu)


def gravity_alignment(T_world_imu, T_base_imu, mean_accel):
    """A fixed reference; never flatten subsequent roll/pitch or body height."""
    mean_accel = np.asarray(mean_accel, dtype=float)
    if not np.isfinite(mean_accel).all() or np.linalg.norm(mean_accel) < .5:
        raise ValueError('Invalid gravity observation')
    up = T_world_imu[:3,:3] @ (mean_accel / np.linalg.norm(mean_accel))
    Twb = base_pose(T_world_imu, T_base_imu)
    forward = Twb[:3,0]
    x = forward - up * np.dot(up, forward)
    if np.linalg.norm(x) < .2:
        raise ValueError('Base forward is nearly vertical')
    x /= np.linalg.norm(x)
    y = np.cross(up, x)
    T = np.eye(4)
    T[:3,:3] = np.array([x, y, up])
    T[:3,3] = -T[:3,:3] @ Twb[:3,3]
    return rigid(T)


def cloud_xyz(msg, raw_livox=False):
    """Validate organized row layout before creating safe NumPy views/copies."""
    if msg.is_bigendian:
        raise ValueError('Big-endian point clouds are not audited')
    if (msg.width <= 0 or msg.height <= 0 or msg.point_step <= 0
            or msg.width * msg.height > 1_000_000
            or msg.row_step < msg.width * msg.point_step
            or len(msg.data) != msg.row_step * msg.height):
        raise ValueError('Invalid point-cloud dimensions or truncated rows')
    fields = {}
    for f in msg.fields:
        if f.name in fields:
            raise ValueError('Duplicate point field')
        fields[f.name] = f
    expected = {'x':(7,4), 'y':(7,4), 'z':(7,4)}
    if raw_livox:
        expected.update({'intensity':(7,4), 'tag':(2,1), 'line':(2,1), 'timestamp':(8,8)})
    for name, (datatype, size) in expected.items():
        f = fields.get(name)
        if f is None or f.datatype != datatype or f.count != 1 or f.offset < 0 or f.offset + size > msg.point_step:
            raise ValueError('Unexpected point field: ' + name)
    buf = memoryview(msg.data)
    xyz = np.stack([np.ndarray((msg.height, msg.width), dtype='<f4', buffer=buf,
                              offset=fields[n].offset, strides=(msg.row_step,msg.point_step)).ravel()
                    for n in ('x','y','z')], axis=1)
    if not np.isfinite(xyz).all():
        raise ValueError('Nonfinite point coordinates')
    if raw_livox:
        ts = np.ndarray((msg.height,msg.width), dtype='<f8', buffer=buf,
                        offset=fields['timestamp'].offset, strides=(msg.row_step,msg.point_step))
        if (not np.isfinite(ts).all() or np.any(ts < 0) or np.any(ts > 200_000_000)
                or np.any(np.abs(ts - np.rint(ts)) > .01)):
            raise ValueError('Unexpected measured per-point nanosecond offsets')
    return xyz


class ExactPairBuffer:
    """No nearest-time substitution; bounded pending data and monotonic streams."""
    def __init__(self, capacity=10):
        self.capacity = capacity
        self.pending = [{}, {}]
        self.last = [-1, -1]
        self.dropped_unmatched_by_stream = [0, 0]

    def discard_unmatchable(self):
        # Each input stream is strictly increasing. Once the other stream has
        # advanced past a stamp without retaining its mate, that mate can never
        # arrive later. Discard only that observation; never substitute a scan.
        for stream in (0, 1):
            other = 1 - stream
            obsolete = [stamp for stamp in self.pending[stream]
                        if self.last[other] > stamp and stamp not in self.pending[other]]
            for stamp in obsolete:
                del self.pending[stream][stamp]
                self.dropped_unmatched_by_stream[stream] += 1

    def add(self, stream, stamp, value, arrived):
        if stamp <= self.last[stream]:
            raise ValueError('Input timestamp repeated or moved backwards')
        if len(self.pending[stream]) >= self.capacity:
            raise ValueError('Exact timestamp pairing capacity exceeded')
        self.last[stream] = stamp
        self.pending[stream][stamp] = (value, arrived)
        self.discard_unmatchable()

    def pairs(self):
        both = sorted(self.pending[0].keys() & self.pending[1].keys())
        result = []
        for stamp in both:
            a = self.pending[0].pop(stamp)[0]
            b = self.pending[1].pop(stamp)[0]
            result.append((stamp, a, b))
        return result

    def check_expired(self, now, timeout=.6):
        if any(now - arrived > timeout for p in self.pending for _,arrived in p.values()):
            raise ValueError('Exact timestamp pairing timed out: '
                             f'pending_odom_ns={sorted(self.pending[0])}, '
                             f'pending_cloud_ns={sorted(self.pending[1])}, '
                             f'last_odom_ns={self.last[0]}, last_cloud_ns={self.last[1]}')
