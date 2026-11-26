"""Plan one operator-selected forward goal from live terrain_odom on the NX."""
import argparse
import array
import copy
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

from live_route_map import RouteMap
from live_path_control import run_control
from l1_terrain_interfaces.msg import TerrainContract

W = Path(__file__).resolve().parents[1]
CORE = W/'evidence/roamerx_open_core_20261112/install'
VENDOR = W.parent/'genisom_roamerx_open/src/navigation/src/robot_navigo/params/navigo_params.yaml'


def stamp_ns(header):
    return header.stamp.sec*10**9 + header.stamp.nanosec


class Route(Node):
    def __init__(self):
        super().__init__('live_forward_route')
        ext = yaml.safe_load(Path('/ota/calibration_results.yaml').read_text())['extrinsic_transforms']
        self.grid = RouteMap((np.array(ext['imu_front_to_base']) @ np.array(ext['lidar_front_to_imu_front']))[:3, 3])
        self.pending = [{}, {}]
        self.odom = self.contract = self.cost = None
        self.pairs = 0
        self.map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, '/navigation/live_map', self.map_qos)
        self.path_pub = self.create_publisher(NavPath, '/navigation/live_path', self.map_qos)
        self.create_subscription(PointCloud2, '/terrain/points_odom', lambda m: self.match(0,m), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/terrain/odom', lambda m: self.match(1,m), qos_profile_sensor_data)
        self.create_subscription(TerrainContract, '/terrain/nav_contract', self.contract_update, 1)
        self.create_subscription(String, '/terrain/cost_status', self.cost_update, 1)

    def contract_update(self, msg):
        self.contract = msg

    def cost_update(self, msg):
        self.cost = json.loads(msg.data)

    def match(self, source, msg):
        ns = stamp_ns(msg.header)
        age = self.get_clock().now().nanoseconds - ns
        if msg.header.frame_id != 'terrain_odom' or not 0 <= age <= 500_000_000:
            return
        if source == 1 and msg.child_frame_id != 'terrain_base':
            return
        store = self.pending[source]
        store[ns] = msg
        if ns in self.pending[1-source]:
            cloud, odom = [s.pop(ns) for s in self.pending]
            if ns > self.grid.last_ns:
                self.grid.update(cloud, odom, ns)
                self.odom = odom
                self.pairs += 1
                self.publish_map(odom.header)
        while len(store) > 12:
            store.pop(min(store))

    def until(self, predicate, seconds, reason):
        end = time.monotonic()+seconds
        while not predicate():
            if time.monotonic() >= end:
                raise RuntimeError(reason)
            rclpy.spin_once(self, timeout_sec=.04)

    @staticmethod
    def grid_message(header,cells,origin,resolution):
        m=OccupancyGrid()
        m.header=header
        m.info.resolution=resolution
        m.info.height,m.info.width=cells.shape
        m.info.origin.orientation.w=1.
        m.info.origin.position.x,m.info.origin.position.y=map(float,origin)
        m.data=array.array('b',cells.tobytes())
        return m

    def publish_map(self,header):
        self.map_pub.publish(self.grid_message(header,self.grid.cells,self.grid.origin,self.grid.resolution))

    def wait(self, future, seconds):
        self.until(future.done, seconds, 'ROS operation timed out')
        return future.result()

    def start_pose(self):
        if self.get_clock().now().nanoseconds-self.grid.last_ns > 500_000_000:
            raise RuntimeError('Live pose and cloud expired')
        pose = PoseStamped()
        pose.header = copy.deepcopy(self.odom.header)
        pose.pose = copy.deepcopy(self.odom.pose.pose)
        return pose


def run(distance):
    if os.environ.get('ROS_DOMAIN_ID') != '102' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Use the live terrain environment on NX')
    session = Path((W/'current_session.txt').read_text().strip())
    if json.loads((session/'session.json').read_text())['mode'] != 'live':
        raise RuntimeError('A live perception session is required')
    os.kill(int((session/'manager.pid').read_text()), 0)
    out = session / ('forward_goal_'+str(time.time_ns()))
    out.mkdir()
    conf = yaml.safe_load(VENDOR.read_text())
    planner = conf['planner_server']['ros__parameters']
    planner.update(use_sim_time=False, odom_topic='/terrain/odom')
    planner['GridBased'].update(tolerance=0., allow_unknown=False)
    grid = conf['global_costmap']['global_costmap']['ros__parameters']
    grid.update(use_sim_time=False, global_frame='terrain_odom', robot_base_frame='terrain_base',
                rolling_window=False, resolution=RouteMap.resolution, track_unknown_space=True,
                update_frequency=5., publish_frequency=2., always_send_full_costmap=True)
    grid['static_layer'].update(map_topic='/navigation/live_map', map_subscribe_transient_local=True,
                                footprint_clearing_enabled=False)
    params = out/'planner.yaml'
    params.write_text(yaml.safe_dump({k: conf[k] for k in ('global_costmap','planner_server')}))
    result = dict(session=str(session), forward_m=distance, motion_packets_sent=0)
    rclpy.init()
    node = Route()
    binary = CORE/'navigo_path_planner/lib/navigo_path_planner/planner_server'
    try:
        node.until(lambda: node.pairs >= 5, 12, 'No fresh matching LIO/cloud pairs')
        start = node.start_pose()
        q = start.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        goal = copy.deepcopy(start)
        goal.pose.position.x += distance*math.cos(yaw)
        goal.pose.position.y += distance*math.sin(yaw)
        result.update(start_xy=[start.pose.position.x,start.pose.position.y],
                      goal_xy=[goal.pose.position.x,goal.pose.position.y], heading_rad=yaw)
        change = node.create_client(ChangeState, '/planner_server/change_state')
        if change.service_is_ready():
            raise RuntimeError('Another planner is already running in this domain')
        with (out/'planner.log').open('w') as log:
            proc = subprocess.Popen([str(binary),'--ros-args','--params-file',str(params)],stdout=log,stderr=subprocess.STDOUT)
            try:
                node.until(change.service_is_ready, 9, 'Native planner did not start')
                for transition in (1,3):
                    request = ChangeState.Request()
                    request.transition.id = transition
                    if not node.wait(change.call_async(request), 15).success:
                        raise RuntimeError('Planner lifecycle transition failed')
                client = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
                node.until(client.server_is_ready, 5, 'Planner action unavailable')
                request = ComputePathToPose.Goal()
                request.start = node.start_pose()
                goal.header = copy.deepcopy(request.start.header)
                request.goal, request.use_start, request.planner_id = goal, True, 'GridBased'
                handle = node.wait(client.send_goal_async(request), 5)
                if not handle.accepted:
                    raise RuntimeError('Goal rejected by planner')
                response = node.wait(handle.get_result_async(), 12)
                path = response.result.path
                xy = [[p.pose.position.x,p.pose.position.y] for p in path.poses]
                result.update(planner_status=response.status, path_xy=xy, path_frame=path.header.frame_id)
                if response.status != 4 or not xy or path.header.frame_id != 'terrain_odom':
                    raise RuntimeError('No route from the native planner on the current map')
                result['endpoint_error_m'] = math.dist(xy[-1],result['goal_xy'])
                node.path_pub.publish(path)
                if any(node.count_subscribers('/navigation/cmd_vel_'+s) for s in ('raw','smoothed','filtered')):
                    raise RuntimeError('Navigation velocity output already has an external consumer')
                run_control(node, path, conf, CORE, out, result)
            finally:
                if proc.poll() is None:
                    proc.send_signal(signal.SIGINT)
                    try:
                        proc.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait()
    except Exception as exc:
        result['error'] = str(exc)
    finally:
        if node.contract is not None:
            c = node.contract
            result['terrain_contract'] = dict(epoch=c.epoch, source_healthy=c.source_healthy,
                geometry_verified=c.geometry_verified, capabilities_verified=c.capabilities_verified,
                stamp_ns=stamp_ns(c.header), frame=c.header.frame_id)
        result.update(cost_status=node.cost, live_pairs=node.pairs)
        (out/'route.json').write_text(json.dumps(result,indent=2,allow_nan=False))
        print(json.dumps(result,allow_nan=False),flush=True)
        print('ROUTE_DIR='+str(out),flush=True)
        node.destroy_node()
        rclpy.shutdown()
    return int('error' in result)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--forward-m', type=float, required=True)
    args = parser.parse_args()
    if not 0 < args.forward_m <= 1.0:
        parser.error('Expected a short positive distance up to one metre')
    raise SystemExit(run(args.forward_m))
