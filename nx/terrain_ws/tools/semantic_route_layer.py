"""Outdoor camera preference for cells already cleared by geometric navigation."""

from collections import deque
from copy import deepcopy

import numpy as np
from rclpy.clock import ClockType
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.ndimage import binary_dilation
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener

from desktop_session_map import cloud_xyz


class SemanticRouteLayer:
    def __init__(self, node, points):
        self.node = node
        self.points = points
        self.ground = None
        self.last_image = 0
        self.votes = deque(maxlen=8)
        self.mask = None
        self.origin = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        node.create_subscription(PointCloud2, "/terrain/ground_candidate_points",
                                 self.receive_ground, qos_profile_sensor_data)

    def receive_ground(self, message):
        if message.header.frame_id != "terrain_odom":
            return
        points = cloud_xyz(message)
        points = points[np.isfinite(points).all(axis=1)]
        stamp = message.header.stamp
        self.ground = (stamp.sec * 10**9 + stamp.nanosec, cKDTree(points)) if len(points) else None

    def sample(self, now):
        if not self.points.is_file() or self.ground is None:
            return None
        ground_stamp, tree = self.ground
        if not 0 <= now - ground_stamp <= 2_000_000_000:
            return None
        try:
            with np.load(self.points, allow_pickle=False) as packet:
                stamp = int(packet["stamp_ns"])
                image_stamp = int(packet["image_stamp_ns"])
                if image_stamp <= self.last_image or not 0 <= now - stamp <= 1_600_000_000:
                    return None
                xyz, labels = packet["xyz"], packet["labels"]
            transform = self.tf.lookup_transform(
                "terrain_odom", "terrain_lidar", Time(nanoseconds=stamp, clock_type=ClockType.ROS_TIME),
            ).transform
        except (OSError, ValueError, KeyError, TransformException):
            return None
        self.last_image = image_stamp
        selected = np.isin(labels, (1, 2)) & np.isfinite(xyz).all(axis=1)
        if not np.any(selected):
            return stamp, np.empty((0, 2)), labels[selected]
        t, q = transform.translation, transform.rotation
        world = Rotation.from_quat([q.x, q.y, q.z, q.w]).apply(xyz[selected]) + [t.x, t.y, t.z]
        labels = labels[selected]
        # A geometric ground return must be nearby in three dimensions.
        ground = tree.query(world, distance_upper_bound=0.12)[0] < 0.12
        return stamp, world[ground, :2], labels[ground]

    def update(self, cells, origin, resolution):
        now = self.node.get_clock().now().nanoseconds
        if self.origin is None or not np.array_equal(self.origin, origin):
            self.origin = np.array(origin, copy=True)
            self.votes.clear()
        sample = self.sample(now)
        if sample is not None:
            stamp, points, labels = sample
            rows, columns = cells.shape
            xy = np.floor((points - origin) / resolution).astype(np.intp)
            inside = (xy[:, 0] >= 0) & (xy[:, 0] < columns) & (xy[:, 1] >= 0) & (xy[:, 1] < rows)
            xy, labels = xy[inside], labels[inside]
            indices = xy[:, 1] * columns + xy[:, 0]
            grass = np.bincount(indices[labels == 1], minlength=cells.size).reshape(cells.shape)
            gravel = np.bincount(indices[labels == 2], minlength=cells.size).reshape(cells.shape)
            self.votes.append((stamp, grass > gravel, gravel >= np.maximum(grass, 1)))
        while self.votes and not 0 <= now - self.votes[0][0] <= 3_000_000_000:
            self.votes.popleft()
        self.mask = np.zeros(cells.shape, dtype=bool)
        if not self.votes or not 0 <= now - self.votes[-1][0] <= 1_600_000_000:
            return cells
        if self.ground is None or not 0 <= now - self.ground[0] <= 2_000_000_000:
            return cells
        grass = np.sum([vote[1] for vote in self.votes], axis=0)
        gravel = np.sum([vote[2] for vote in self.votes], axis=0)
        self.mask = binary_dilation((grass >= 2) & (grass > gravel)) & (gravel == 0) & (cells == 0)
        amended = cells.copy()
        amended[self.mask] = 50
        return amended

    def shortcut_costmap(self, grid):
        # A Smac route may still cross grass when necessary. Straight-line
        # shortcuts may only bypass its cost search when their sweep avoids grass.
        if grid is None or self.mask is None or not np.any(self.mask):
            return grid
        origin = grid.info.origin.position
        if self.mask.shape != (grid.info.height, grid.info.width) or not np.allclose(self.origin, [origin.x, origin.y]):
            return None
        strict = deepcopy(grid)
        cells = np.asarray(grid.data, dtype=np.int8).reshape(self.mask.shape).copy()
        cells[self.mask] = 100
        strict.data = cells.ravel().tolist()
        return strict
