"""Rolling horizontal LiDAR projection from exact-time LIO/cloud pairs."""
from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation
from desktop_session_map import cloud_xyz


class RouteMap:
    resolution = 0.05
    size = 100
    global_size = 200

    def __init__(self, lidar_in_base):
        self.offset = lidar_in_base
        self.origin = None
        self.history = deque()
        self.cells = None
        self.last_ns = 0
        self.global_enabled = False
        self.global_origin = None
        self.global_cells = None
        self.global_evidence = None
        self.global_seen = None
        self.recovery_clearing = False
        self.recovery_free_streak = None
        self.recovery_clear_revision = 0

    def update(self, cloud, odom, ns):
        if ns <= self.last_ns:
            return
        if self.recovery_free_streak is not None and ns-self.last_ns>300_000_000:
            self.recovery_free_streak.fill(0)
        p = odom.pose.pose.position
        q = odom.pose.pose.orientation
        position = np.array([p.x, p.y, p.z])
        sensor = position + Rotation.from_quat([q.x, q.y, q.z, q.w]).apply(self.offset)
        origin=np.floor(position[:2]/.25)*.25-self.size*self.resolution/2
        if self.origin is None or not np.array_equal(origin,self.origin):
            if self.origin is not None:
                dx,dy=np.rint((origin-self.origin)/self.resolution).astype(int)
                def shift(values):
                    result=np.zeros_like(values)
                    n=self.size
                    if abs(dx)<n and abs(dy)<n:
                        result[max(-dy,0):min(n-dy,n),max(-dx,0):min(n-dx,n)]=values[max(dy,0):min(n+dy,n),max(dx,0):min(n+dx,n)]
                    return result
                self.history=deque((stamp,shift(hit),shift(free)) for stamp,hit,free in self.history)
            self.origin=origin
        if self.global_enabled and self.global_origin is None:
            self.global_origin=np.floor(position[:2]/self.resolution)*self.resolution-self.global_size*self.resolution/2
            self.global_evidence=np.zeros((self.global_size,self.global_size),np.int16)
            self.global_seen=np.zeros((self.global_size,self.global_size),bool)
        delta = cloud_xyz(cloud) - sensor
        ranges = np.linalg.norm(delta[:, :2], axis=1)
        valid = np.isfinite(delta).all(axis=1) & (abs(delta[:, 2]) <= .10) & (ranges >= .5) & (ranges <= 7.5)
        delta, ranges = delta[valid, :2], ranges[valid]
        # The nearest hit per azimuth bounds all free-space claims on this scan.
        bins = np.floor((np.arctan2(delta[:, 1], delta[:, 0])+np.pi)*720/(2*np.pi)).astype(int) % 720
        order = np.argsort(ranges)
        _, first = np.unique(bins[order], return_index=True)
        delta, ranges = delta[order[first]], ranges[order[first]]
        hit = np.zeros((self.size, self.size), bool)
        free = np.zeros_like(hit)

        def mark(grid, points, origin):
            indices = np.floor((points-origin)/self.resolution).astype(int)
            inside = ((indices >= 0) & (indices < grid.shape[0])).all(axis=1)
            x, y = indices[inside].T
            grid[y, x] = True

        if len(ranges):
            endpoints=sensor[:2]+delta
            mark(hit,endpoints,self.origin)
            steps = np.arange(0., ranges.max(), self.resolution/2)
            ray, step = np.nonzero(steps[None, :] < ranges[:, None]-self.resolution)
            free_points=sensor[:2]+delta[ray]*(steps[step]/ranges[ray])[:, None]
            mark(free,free_points,self.origin)
            if self.global_enabled:
                global_hit=np.zeros(self.global_evidence.shape,bool)
                global_free=np.zeros_like(global_hit)
                mark(global_hit,endpoints,self.global_origin)
                mark(global_free,free_points,self.global_origin)
                previously_occupied = self.global_evidence >= 2 if self.recovery_clearing else None
                self.global_evidence[global_free]-=1
                self.global_evidence[global_hit]+=3
                if self.recovery_clearing:
                    if self.recovery_free_streak is None:
                        self.recovery_free_streak = np.zeros_like(self.global_evidence)
                    observed_clear = global_free & ~global_hit
                    self.recovery_free_streak[~observed_clear] = 0
                    counts = self.recovery_free_streak
                    counts[observed_clear] = np.minimum(counts[observed_clear] + 1, 4)
                    confirmed = counts >= 4
                    self.global_evidence[confirmed] = np.minimum(self.global_evidence[confirmed], -2)
                    self.global_evidence[global_hit] = np.maximum(self.global_evidence[global_hit], 2)
                    cleared = previously_occupied & confirmed
                    if np.any(cleared):
                        # Wake a waiting planner only for clearance near the robot.
                        iy, ix = np.nonzero(cleared)
                        xy = self.global_origin + (np.column_stack((ix, iy)) + .5)*self.resolution
                        if np.any(np.linalg.norm(xy-position[:2],axis=1)<=2.5):
                            self.recovery_clear_revision += 1
                else:
                    self.recovery_free_streak = None
                np.clip(self.global_evidence,-8,12,out=self.global_evidence)
                self.global_seen|=global_free|global_hit
                cells=np.full(self.global_evidence.shape,-1,np.int8)
                cells[self.global_seen&(self.global_evidence<=-2)]=0
                cells[self.global_evidence>=2]=100
                self.global_cells=cells
        elif self.recovery_free_streak is not None:
            self.recovery_free_streak.fill(0)
        self.history.append((ns, hit, free))
        while self.history[0][0] < ns-1_000_000_000:
            self.history.popleft()
        cells = np.full(hit.shape, -1, np.int8)
        cells[np.sum([r[2] for r in self.history], axis=0) >= 2] = 0
        cells[np.any([r[1] for r in self.history], axis=0)] = 100
        self.cells, self.last_ns = cells, ns
