"""NX session for the RK live navigation window."""
import array
import copy
import json
import math
import os
from pathlib import Path
import queue
import signal
import subprocess
import sys
import threading
import time

import numpy as np
import rclpy
import yaml
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped,Point
from nav_msgs.msg import Path as NavPath
from visualization_msgs.msg import Marker,MarkerArray
from rclpy.qos import QoSProfile,DurabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2,PointField
from desktop_session_map import cloud_xyz
from nav_msgs.msg import OccupancyGrid

from live_forward_route import Route, W, CORE, VENDOR
from live_path_control import (run_control, ControlRuntime, planning_clearance, ensure_start_clear,
                               planning_goal_candidates, operator_goal_reached, checked_direct_arrival, clear_straight_path,
                               shorten_lattice_path, pose_yaw, RouteUnavailable, ObservationUnavailable)
from semantic_route_layer import SemanticRouteLayer
from navigation_motion_profile import RECOVERY_REPLAN_LIMIT, RECOVERY_RETRY_DELAYS, RECOVERY_WAIT_SECONDS

commands=queue.Queue()
stopping=threading.Event()
stop_motion=threading.Event()
log_file=None
stop_generation=0
session_ready=False


def close_owned_rviz():
    config=str(W/'rk_desktop/live_navigation.rviz').encode()
    selected=[]
    for p in Path('/proc').glob('[0-9]*'):
        try:
            args=(p/'cmdline').read_bytes().split(b'\0')
            if config in args and b'__node:=live_navigation_rviz' in args:
                os.kill(int(p.name),signal.SIGINT)
                selected.append(p)
        except (OSError,ProcessLookupError):
            pass
    end=time.monotonic()+5
    while any(p.exists() for p in selected) and time.monotonic()<end:
        time.sleep(.1)


def emit(event, **values):
    row=dict(event=event,unix_ns=time.time_ns(),**values)
    line=json.dumps(row,ensure_ascii=True,allow_nan=False)
    if log_file:
        log_file.write(line+'\n')
        log_file.flush()
    try:
        print('L1_NAV='+line,flush=True)
    except BrokenPipeError:
        stopping.set()
        stop_motion.set()


def read_commands():
    global stop_generation
    for line in sys.stdin:
        try:
            cmd=json.loads(line)
            action=cmd.get('action')
            if action=='workbench_goal':
                values=(cmd.get('x'),cmd.get('y'),cmd.get('yaw'))
                if (not all(type(v) in (int,float) and math.isfinite(v) for v in values)
                        or max(abs(values[0]),abs(values[1]))>1000 or abs(values[2])>math.pi):
                    continue
            if action in ('stop','close','workbench_goal'):
                stop_generation+=1
                stop_motion.set()
            if action=='workbench_goal':
                cmd['stop_generation']=stop_generation
            if action=='close':
                stopping.set()
            commands.put(cmd)
        except (AttributeError,OverflowError,ValueError):
            pass
    stopping.set()
    stop_motion.set()


class VisualRoute(Route):
    def __init__(self, semantic_points):
        super().__init__()
        self.semantics = SemanticRouteLayer(self, semantic_points)
        self.last_semantic_publish = 0.
        self.semantic_changed_at = 0.
        self.semantic_active = False
        self.semantic_map = self.create_publisher(OccupancyGrid, '/navigation/semantic_input', self.map_qos)
        self.semantic_display = self.create_publisher(OccupancyGrid, '/navigation/semantic_grass', self.map_qos)
        self.goal=None
        self.path=None
        self.global_costmap=None
        self.recovery_clear_revision=0
        self.create_subscription(OccupancyGrid,'/global_costmap/costmap',self.record_global_costmap,self.map_qos)
        self.stage='定位初始化'
        self.map_sent=0.
        self.pose_sent=0.
        self.path_points=[]
        self.free_goal_navigation=True
        self.grid.global_enabled=True
        self.goal_revision=0
        self.goal_selected_at=None
        self.goal_stop_generation=0
        self.pending_goal=None
        self.last_global_publish=0.
        self.last_local_publish=0.
        self.last_cloud_publish=0.
        self.last_workbench_cloud_stamp=0
        self.last_trajectory_publish=0.
        self.last_status_publish=0.
        self.display_poses=[]
        self.last_display_pose=None
        self.destroy_publisher(self.map_pub)
        self.map_pub=self.create_publisher(OccupancyGrid,'/navigation/global_map',self.map_qos)
        self.local_pub=self.create_publisher(OccupancyGrid,'/navigation/local_map',self.map_qos)
        self.workbench_map = None
        if os.environ.get('L1_WORKBENCH_FAST_DISPLAY') == '1':
            self.workbench_map = self.create_publisher(OccupancyGrid,'/navigation/workbench_local_map',self.map_qos)
        self.display_cloud=self.create_publisher(PointCloud2,'/navigation/display_cloud',qos_profile_sensor_data)
        self.create_subscription(PointCloud2,'/terrain/points_odom',self.cloud_preview,qos_profile_sensor_data)
        self.sensor_status={}
        self.navigation_event=lambda event,**v:emit(event,**v)
        self.create_subscription(String,'/terrain/state_status',self.state_update,1)
        self.create_timer(.15,self.telemetry)
        self.create_subscription(PoseStamped,'/goal_pose',self.rviz_goal,1)
        self.trajectory=NavPath()
        self.trajectory.header.frame_id='terrain_odom'
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.trajectory_pub=self.create_publisher(NavPath,'/navigation/actual_trajectory',qos)
        self.goal_pub=self.create_publisher(PoseStamped,'/navigation/selected_goal',qos)
        self.markers=self.create_publisher(MarkerArray,'/navigation/status_markers',qos)

    def record_global_costmap(self, message):
        self.global_costmap = message

    def fresh_global_costmap(self):
        message = self.global_costmap
        if message is None:
            return None
        stamp = message.header.stamp
        age = self.get_clock().now().nanoseconds - (stamp.sec * 10**9 + stamp.nanosec)
        return message if 0 <= age <= 850_000_000 else None

    def shortcut_costmap(self, grid=None):
        return self.semantics.shortcut_costmap(self.fresh_global_costmap() if grid is None else grid)

    def rviz_goal(self,m,request_stop_generation=None):
        if m.header.frame_id!='terrain_odom':
            emit('notice',text='目标坐标系必须是 terrain_odom')
            return
        values=[m.pose.position.x,m.pose.position.y,m.pose.orientation.z,m.pose.orientation.w]
        if not all(math.isfinite(v) for v in values) or math.hypot(*values[2:])<.9:
            emit('notice',text='目标坐标或朝向无效')
            return
        self.goal_revision+=1
        self.goal_selected_at=time.monotonic_ns()
        emit('goal_received',goal_id=self.goal_revision)
        self.goal_stop_generation=stop_generation if request_stop_generation is None else request_stop_generation
        self.pending_goal=copy.deepcopy(m)
        if self.stage=='执行中':
            stop_motion.set()
        commands.put({'action':'rviz_plan','goal_id':self.goal_revision})

    def publish_map(self,header):
        now=time.monotonic()
        control_due = now-self.last_local_publish>=.2
        if control_due or self.workbench_map is not None:
            local = self.grid_message(header,self.grid.cells,self.grid.origin,self.grid.resolution)
            if control_due:
                self.local_pub.publish(local)
                self.last_local_publish=now
            if self.workbench_map is not None:
                self.workbench_map.publish(local)
        if self.grid.global_cells is not None and now-self.last_semantic_publish>=.5:
            previous = self.semantics.mask
            cells = self.semantics.update(self.grid.global_cells, self.grid.global_origin, self.grid.resolution)
            mask = self.semantics.mask
            if previous is None or not np.array_equal(previous, mask):
                self.semantic_changed_at = now
            active = bool(np.any(mask))
            if active != self.semantic_active:
                self.semantic_active = active
                emit('notice',text='视觉草地代价已参与选路' if active else '暂无可靠草地观测，按几何地图选路')
            self.semantic_map.publish(self.grid_message(header,cells,self.grid.global_origin,self.grid.resolution))
            debug = np.full(cells.shape, -1, dtype=np.int8)
            debug[mask] = 100
            self.semantic_display.publish(self.grid_message(header,debug,self.grid.global_origin,self.grid.resolution))
            self.last_semantic_publish=now
        if self.grid.global_cells is not None and now-self.last_global_publish>=1.:
            self.map_pub.publish(self.grid_message(header,self.grid.global_cells,self.grid.global_origin,self.grid.resolution))
            self.last_global_publish=now
            self.recovery_clear_revision=self.grid.recovery_clear_revision

    def cloud_preview(self,m):
        if self.workbench_map is not None:
            stamp = m.header.stamp.sec*1_000_000_000+m.header.stamp.nanosec
            if stamp<=self.last_workbench_cloud_stamp:
                return
            self.last_workbench_cloud_stamp=stamp
        else:
            now=time.monotonic()
            if now-self.last_cloud_publish<1/3:
                return
            self.last_cloud_publish=now
        points=cloud_xyz(m)
        points=points[np.isfinite(points).all(axis=1)]
        if self.grid.global_origin is not None:
            extent=self.grid.global_size*self.grid.resolution
            inside=(points[:,:2]>=self.grid.global_origin).all(axis=1)&(points[:,:2]<self.grid.global_origin+extent).all(axis=1)
            points=points[inside]
        if not len(points):return
        if self.workbench_map is not None:
            points=points[::max(1,(len(points)+3999)//4000)]
        _,indices=np.unique(np.floor(points/.12).astype(np.int32),axis=0,return_index=True)
        point_limit=1000 if self.workbench_map is not None else 5000
        if len(indices)>point_limit:
            indices=indices[np.linspace(0,len(indices)-1,point_limit,dtype=int)]
        points=np.asarray(points[indices],dtype='<f4')
        out=PointCloud2()
        out.header=m.header
        out.height=1
        out.width=len(points)
        out.fields=[PointField(name=name,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,name in enumerate(('x','y','z'))]
        out.point_step=12
        out.row_step=len(points)*12
        out.is_dense=True
        out.data=array.array('B',points.tobytes())
        self.display_cloud.publish(out)

    @property
    def stop_requested(self):
        return stop_motion.is_set() or stopping.is_set()

    def state_update(self,m):
        self.sensor_status=json.loads(m.data)

    def telemetry(self):
        if self.odom is None:
            return
        now=time.monotonic()
        pose=self.odom.pose.pose
        p,q=pose.position,pose.orientation
        age=(self.get_clock().now().nanoseconds-self.grid.last_ns)*1e-9
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        sample=PoseStamped()
        sample.header=copy.deepcopy(self.odom.header)
        sample.pose=copy.deepcopy(pose)
        self.trajectory.header=copy.deepcopy(self.odom.header)
        previous=self.last_display_pose
        if previous is None or math.dist((p.x,p.y),previous[:2])>.02 or abs(math.atan2(math.sin(yaw-previous[2]),math.cos(yaw-previous[2])))>.04:
            self.display_poses.append(sample)
            self.last_display_pose=(p.x,p.y,yaw)
        if now-self.last_trajectory_publish>=1.:
            stride=max(1,math.ceil(len(self.display_poses)/2000))
            self.trajectory.poses=self.display_poses[::stride]
            self.trajectory_pub.publish(self.trajectory)
            self.last_trajectory_publish=now
        marker=Marker()
        marker.header=sample.header
        marker.ns='navigation_status'
        marker.id=0
        marker.type=Marker.TEXT_VIEW_FACING
        marker.action=Marker.ADD
        marker.pose=copy.deepcopy(pose)
        marker.pose.position.z+=.65
        marker.scale.z=.13
        marker.color.r=marker.color.g=marker.color.b=marker.color.a=1.
        marker.text='避障等待' if self.stage=='执行中' and (getattr(self,'navigation_blocked',False) or getattr(self,'navigation_waiting',False)) else self.stage
        if self.stage=='执行中' and getattr(self,'navigation_observation_waiting',False):marker.text='观测恢复等待'
        if now-self.last_status_publish>=.5:
            local=Marker()
            local.header=sample.header
            local.ns='local_map_extent'
            local.id=1
            local.type=Marker.LINE_STRIP
            local.action=Marker.ADD
            local.pose.orientation.w=1.
            local.scale.x=.035
            local.color.g=local.color.b=local.color.a=1.
            x,y=self.grid.origin
            width=self.grid.size*self.grid.resolution
            local.points=[Point(x=float(a),y=float(b),z=.02) for a,b in ((x,y),(x+width,y),(x+width,y+width),(x,y+width),(x,y))]
            self.markers.publish(MarkerArray(markers=[marker,local]))
            self.last_status_publish=now
        emit('pose',x=p.x,y=p.y,yaw=yaw,age=age,stage=self.stage,
             localization=self.sensor_status.get('state','初始化'),
             fault=self.sensor_status.get('fault'))
        if now-self.map_sent>.5:
            emit('map_status',global_age=now-self.last_global_publish,local_age=now-self.last_local_publish)
            self.map_sent=now


def main():
    global log_file,session_ready
    for sig in (signal.SIGINT,signal.SIGTERM):
        signal.signal(sig,lambda *_:(stopping.set(),stop_motion.set()))
    lock_path=W/'visual_navigation.lock'
    import fcntl
    with lock_path.open('a+') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        close_owned_rviz()
        stamp=str(time.time_ns())
        temp_log=W/'evidence'/('visual_navigation_start_'+stamp+'.log')
        previous=(W/'current_session.txt').read_text().strip()
        with temp_log.open('w') as source_log:
            perception=subprocess.Popen([sys.executable,str(W/'run.py'),'live','--seconds','1800','--terrain-publish-hz','1'],
                                        stdout=source_log,stderr=subprocess.STDOUT)
        node=None
        planner=None
        control_runtime=None
        camera=None
        try:
            emit('state',text='正在启动实时雷达和定位')
            end=time.monotonic()+25
            while time.monotonic()<end:
                current=(W/'current_session.txt').read_text().strip()
                if current!=previous and (Path(current)/'algorithm.log').exists():
                    break
                if perception.poll() is not None:
                    raise RuntimeError(temp_log.read_text()[-1800:])
                time.sleep(.2)
            else:
                raise RuntimeError('Perception startup timed out')
            session=Path(current)
            out=session/'visual_navigation'
            out.mkdir()
            log_file=(out/'events.jsonl').open('w')
            emit('session',path=str(out),id=session.name)
            rclpy.init()
            semantic_home=Path.home()/'.local/share/l1-terrain'
            camera_dir=out/'semantics'
            camera_dir.mkdir()
            camera_log=out/'camera_semantics.log'
            with camera_log.open('w') as stream:
                try:
                    camera=subprocess.Popen(
                        ['bash',str(semantic_home/'run_d435_semantics.sh'),str(camera_dir)],
                        stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
                except OSError as exc:
                    emit('notice',text=f'相机分割无法启动，使用几何导航：{exc}')
            node=VisualRoute(camera_dir/'d435-points.npz')
            node.until(lambda:node.pairs>=5,15,'实时定位与点云尚未就绪')
            conf=yaml.safe_load(VENDOR.read_text())
            p=conf['planner_server']['ros__parameters']
            p.update(use_sim_time=False,odom_topic='/terrain/odom')
            p['GridBased'].update(tolerance=0.,allow_unknown=False)
            g=conf['global_costmap']['global_costmap']['ros__parameters']
            g.update(use_sim_time=False,global_frame='terrain_odom',robot_base_frame='terrain_base',
                     rolling_window=False,resolution=.05,track_unknown_space=True,
                     update_frequency=5.,publish_frequency=2.,always_send_full_costmap=True)
            g.update(trinary_costmap=False,lethal_cost_threshold=100)
            g['static_layer'].update(map_topic='/navigation/semantic_input',map_subscribe_transient_local=True,
                                     footprint_clearing_enabled=False)
            clearance=planning_clearance(conf)
            emit('planning_clearance',footprint=g['footprint'],padding_m=clearance,inflation_radius_m=g['inflation_layer']['inflation_radius'])
            params=out/'planner.yaml'
            params.write_text(yaml.safe_dump({k:conf[k] for k in ('global_costmap','planner_server')}))
            plog=(out/'planner.log').open('w')
            planner_env=os.environ.copy()
            planner_env['LD_LIBRARY_PATH']='/opt/ros/humble/lib:'+planner_env.get('LD_LIBRARY_PATH','')
            planner=subprocess.Popen(['/opt/ros/humble/lib/nav2_planner/planner_server',
                '--ros-args','--params-file',str(params)],stdout=plog,stderr=subprocess.STDOUT,env=planner_env)
            change=node.create_client(ChangeState,'/planner_server/change_state')
            node.until(change.service_is_ready,10,'Planner startup timed out')
            discovery_until=time.monotonic()+.4
            while time.monotonic()<discovery_until:rclpy.spin_once(node,timeout_sec=.02)
            for transition in (1,3):
                request=ChangeState.Request()
                request.transition.id=transition
                if not node.wait(change.call_async(request),15).success:
                    raise RuntimeError('Planner lifecycle failed')
            client=ActionClient(node,ComputePathToPose,'compute_path_to_pose')
            node.until(client.server_is_ready,8,'Planner unavailable')
            refresh=dict(at=0.,send=None,result=None,requested_at=0.,required_after=0.,
                         candidates=None,candidate_index=0,after_map=None,after_scan=None)

            def publish_plan(path, method):
                node.path = path
                node.path_pub.publish(path)
                emit('path', method=method,
                     points=[[p.pose.position.x, p.pose.position.y] for p in path.poses])
                return path

            def publish_lattice_plan(start, path):
                path.poses[-1].pose.orientation = copy.deepcopy(node.goal.pose.orientation)
                shortened = shorten_lattice_path(start, node.goal, path, node.shortcut_costmap())
                return publish_plan(shortened, 'lattice' if shortened is path else 'checked_shortcuts')

            def refresh_path(force=False):
                if node.stage!='执行中':
                    return None
                if force:
                    refresh['required_after']=time.monotonic()
                    refresh['at']=0. if refresh['send'] is None and refresh['result'] is None else time.monotonic()
                    refresh['after_scan']=node.grid.last_ns
                    refresh['after_map']=node.global_costmap
                if refresh['send'] is None and refresh['result'] is None:
                    if refresh['after_scan'] is not None:
                        current_map=node.fresh_global_costmap()
                        if (node.grid.last_ns<=refresh['after_scan'] or current_map is None
                                or current_map is refresh['after_map']):
                            return None
                        refresh['after_scan']=None
                        refresh['after_map']=None
                        start=node.start_pose()
                        direct=checked_direct_arrival(start,node.goal,node.shortcut_costmap(current_map))
                        if direct is not None:
                            # After a tracking refusal also check the local map. It can
                            # see the obstacle that is missing from the global snapshot.
                            local=control_runtime.fresh_local_costmap()
                            if (getattr(node,'recovery_attempt',0)==0 or
                                    clear_straight_path(start,direct.poses[-1],local,allow_turn=True) is not None):
                                refresh['candidates']=None
                                return publish_plan(direct,'checked_direct_after_clearance')
                    if time.monotonic()-refresh['at']<1.:
                        return None
                    if time.monotonic()-node.semantic_changed_at<.30:
                        return None
                    request=ComputePathToPose.Goal()
                    request.start=node.start_pose()
                    refresh['start']=request.start
                    if refresh['candidates'] is None:
                        candidates=planning_goal_candidates(request.start,node.goal,getattr(node,'planning_heading',None))
                        offset=getattr(node,'recovery_attempt',0)%len(candidates)
                        refresh['candidates']=candidates[offset:]+candidates[:offset]
                        refresh['candidate_index']=0
                    request.goal=copy.deepcopy(refresh['candidates'][refresh['candidate_index']])
                    request.goal.header=copy.deepcopy(request.start.header)
                    request.use_start=True
                    request.planner_id='GridBased'
                    refresh['send']=client.send_goal_async(request)
                    refresh['at']=time.monotonic()
                    refresh['requested_at']=refresh['at']
                if refresh['send'] is not None and refresh['send'].done():
                    h=refresh['send'].result()
                    refresh['send']=None
                    if not h.accepted:
                        refresh['candidates']=None
                        raise RouteUnavailable('实时重规划请求被拒绝')
                    refresh['result']=h.get_result_async()
                if refresh['result'] is not None and refresh['result'].done():
                    response=refresh['result'].result()
                    refresh['result']=None
                    if refresh['requested_at']<refresh['required_after']:
                        refresh['at']=0.
                        refresh['candidates']=None
                        return None
                    if response.status!=4 or not response.result.path.poses:
                        refresh['candidate_index']+=1
                        if refresh['candidate_index']<len(refresh['candidates']):
                            refresh['at']=0.
                            return None
                        refresh['candidates']=None
                        raise RouteUnavailable('当前观测下没有可通行路线')
                    node.planning_heading=copy.deepcopy(refresh['candidates'][refresh['candidate_index']].pose.orientation)
                    refresh['candidates']=None
                    return publish_lattice_plan(refresh['start'], response.result.path)
                if time.monotonic()-refresh['at']>3.:
                    raise RuntimeError('实时重规划超时')
                return None
            node.refresh_navigation_path=refresh_path

            def plan(new_goal=False, retry=0):
                node.planning_heading=None
                try:
                    start=node.start_pose()
                except RuntimeError as exc:
                    raise ObservationUnavailable(str(exc)) from exc
                if new_goal:
                    q=start.pose.orientation
                    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                    node.goal=copy.deepcopy(start)
                    node.goal.pose.position.x+=.5*math.cos(yaw)
                    node.goal.pose.position.y+=.5*math.sin(yaw)
                q=node.goal.pose.orientation
                goal_yaw=math.atan2(2*q.w*q.z,1-2*q.z*q.z)
                node.goal_pub.publish(node.goal)
                emit('goal',x=node.goal.pose.position.x,y=node.goal.pose.position.y,yaw=goal_yaw,goal_id=node.goal_revision)
                if operator_goal_reached(start.pose,node.goal.pose):
                    node.path=NavPath();node.path.header=copy.deepcopy(start.header)
                    node.path.poses=[copy.deepcopy(start)]
                    node.path.poses[-1].pose.orientation=copy.deepcopy(node.goal.pose.orientation)
                    node.path_pub.publish(node.path)
                    emit('path',points=[[start.pose.position.x,start.pose.position.y]])
                    return start
                ensure_start_clear(control_runtime)
                direct = checked_direct_arrival(start, node.goal, node.shortcut_costmap())
                if direct is not None:
                    publish_plan(direct, 'checked_direct')
                    return start
                # Allow the planner's 5 Hz static layer to consume the most recent change.
                map_ready_after=node.semantic_changed_at+.30
                while time.monotonic()<map_ready_after and not stopping.is_set():
                    rclpy.spin_once(node,timeout_sec=.02)
                request=ComputePathToPose.Goal()
                request.start=start
                node.goal.header=copy.deepcopy(start.header)
                response=None
                candidates=planning_goal_candidates(start,node.goal)
                offset=retry%len(candidates)
                for candidate in candidates[offset:]+candidates[:offset]:
                    request.goal,request.use_start,request.planner_id=candidate,True,'GridBased'
                    handle=node.wait(client.send_goal_async(request),5)
                    if not handle.accepted:raise RouteUnavailable('规划目标被拒绝')
                    response=node.wait(handle.get_result_async(),10)
                    if response.status==4 and response.result.path.poses:
                        node.planning_heading=copy.deepcopy(candidate.pose.orientation)
                        break
                if response is None or response.status!=4 or not response.result.path.poses:
                    raise RouteUnavailable('当前地图无法生成路径')
                publish_lattice_plan(start, response.result.path)
                return start

            def wait_for_plan(new_goal=False, wait_seconds=RECOVERY_WAIT_SECONDS):
                revision, generation = node.goal_revision, stop_generation
                deadline = time.monotonic()+wait_seconds

                def cancelled():
                    return stopping.is_set() or node.goal_revision!=revision or stop_generation!=generation

                try:
                    for retry in range(RECOVERY_REPLAN_LIMIT+1):
                        if cancelled():
                            return None
                        if retry and time.monotonic()>=deadline:
                            raise RuntimeError('等待可通行路线已超时，保持停车')
                        snapshot=node.fresh_global_costmap()
                        try:
                            start=plan(new_goal and retry==0,retry)
                            return (start,snapshot) if not cancelled() else None
                        except (RouteUnavailable, ObservationUnavailable) as exc:
                            if retry==RECOVERY_REPLAN_LIMIT or time.monotonic()>=deadline:
                                raise RuntimeError(f'{exc}。等待和重规划已达到上限，保持停车') from exc
                            node.grid.recovery_clearing=True
                            emit('route_recovery',text=f'{exc}。保留目标，等待新观测后重试（{retry+1}/{RECOVERY_REPLAN_LIMIT}）')
                            retry_at=min(deadline,time.monotonic()+RECOVERY_RETRY_DELAYS[retry])
                            clear_revision=node.recovery_clear_revision
                            while time.monotonic()<retry_at:
                                if cancelled():
                                    return None
                                rclpy.spin_once(node,timeout_sec=.05)
                                if node.recovery_clear_revision!=clear_revision:
                                    clear_revision=node.recovery_clear_revision
                                    retry_at=min(retry_at,time.monotonic()+.35)
                finally:
                    node.grid.recovery_clearing=False

            emit('state',text='正在预加载路径控制、局部代价地图和避障模块')
            control_runtime=ControlRuntime(node,conf,CORE,out/'control_runtime')
            control_runtime.__enter__()
            node.control_runtime=control_runtime
            emit('control_ready',pids=[p.pid for p in control_runtime.processes])
            node.stage='已就绪'
            session_ready=True
            emit('ready',text='室外语义导航已就绪。可在 RViz 用 2D Goal Pose 选点')
            emit('notice',text='D435 彩色分割已启用。D435 彩色到雷达的标定待核验，当前使用几何地图选路')
            cached_plan = None
            while not stopping.is_set() and perception.poll() is None:
                rclpy.spin_once(node,timeout_sec=.04)
                try:
                    cmd=commands.get_nowait()
                except queue.Empty:
                    continue
                try:
                    if cmd['action']=='workbench_goal':
                        if cmd['stop_generation']!=stop_generation:
                            continue
                        goal=PoseStamped()
                        goal.header.frame_id='terrain_odom'
                        goal.pose.position.x=float(cmd['x'])
                        goal.pose.position.y=float(cmd['y'])
                        goal.pose.orientation.z=math.sin(cmd['yaw']/2)
                        goal.pose.orientation.w=math.cos(cmd['yaw']/2)
                        node.rviz_goal(goal,cmd['stop_generation'])
                    elif cmd['action'] in ('plan','rviz_plan','replan'):
                        if cmd['action']=='rviz_plan':
                            if cmd['goal_id']!=node.goal_revision or node.goal_stop_generation!=stop_generation:
                                continue
                            node.goal=copy.deepcopy(node.pending_goal)
                        if cmd['action']=='replan' and node.goal is None:
                            raise RuntimeError('请先在 RViz 使用 2D Goal Pose 设置目标')
                        node.stage='规划中'
                        cached_plan = None
                        prepared = wait_for_plan(cmd['action']=='plan')
                        if prepared is None:
                            continue
                        start,snapshot = prepared
                        if snapshot is not None and snapshot is node.fresh_global_costmap():
                            cached_plan = (node.goal_revision, time.monotonic(), snapshot, start.pose)
                        node.stage='路径已生成'
                        emit('state',text=node.stage)
                        if cmd['action']=='rviz_plan' and cmd['goal_id']==node.goal_revision and node.goal_stop_generation==stop_generation:
                            emit('auto_execute',goal_id=node.goal_revision)
                    elif cmd['action']=='execute':
                        if cmd.get('goal_id',node.goal_revision)!=node.goal_revision:
                            emit('execution_cancelled',goal_id=cmd.get('goal_id'),text='旧目标执行请求已丢弃')
                            continue
                        if node.goal_stop_generation!=stop_generation:
                            emit('execution_cancelled',goal_id=cmd.get('goal_id'),text='目标已由停止操作取消，请重新选点')
                            continue
                        if node.goal is None:
                            raise RuntimeError('请先设置目标并查看规划路径')
                        stop_motion.clear()
                        execution_revision=node.goal_revision
                        reused_plan = False
                        if cached_plan is not None and node.stage=='路径已生成':
                            revision, planned_at, snapshot, planned_pose = cached_plan
                            try:
                                now_pose = node.start_pose().pose
                            except RuntimeError:
                                pass  # The retry loop waits for a fresh paired pose and cloud.
                            else:
                                shift = math.hypot(now_pose.position.x-planned_pose.position.x,
                                                   now_pose.position.y-planned_pose.position.y)
                                angle = abs(math.remainder(pose_yaw(now_pose)-pose_yaw(planned_pose), math.tau))
                                reused_plan = (revision==execution_revision and time.monotonic()-planned_at<=.65
                                               and snapshot is node.fresh_global_costmap() and shift<=.025 and angle<=.05)
                        cached_plan = None
                        if reused_plan:
                            try:
                                ensure_start_clear(control_runtime)
                            except (RouteUnavailable, ObservationUnavailable):
                                reused_plan=False
                        if not reused_plan and wait_for_plan(wait_seconds=50.) is None:
                            emit('execution_cancelled',goal_id=execution_revision,text='等待规划时目标已更新或取消')
                            continue
                        if execution_revision!=node.goal_revision or node.goal_stop_generation!=stop_generation:
                            emit('execution_cancelled',goal_id=execution_revision,text='目标已更新或取消')
                            continue
                        goal_out=out/('goal_'+str(time.time_ns()))
                        goal_out.mkdir()
                        result=dict(goal_xy=[node.goal.pose.position.x,node.goal.pose.position.y],
                                    start_xy=[node.odom.pose.pose.position.x,node.odom.pose.pose.position.y],
                                    reused_initial_plan=reused_plan,receiver_prepare_s=cmd.get('receiver_prepare_s'))
                        node.stage='执行中'
                        node.recovery_attempt=0
                        refresh.update(at=time.monotonic(),send=None,result=None,candidates=None,candidate_index=0,
                                       after_map=None,after_scan=None)
                        emit('state',text=node.stage)
                        os.environ['L1_ROUTE_TOKEN']=cmd['token']
                        try:
                            run_control(node,node.path,conf,CORE,goal_out,result)
                        except Exception as exc:
                            result['error']=str(exc)
                        finally:
                            os.environ.pop('L1_ROUTE_TOKEN',None)
                        node.stage='到点完成' if (result.get('operator_goal_reached') or result.get('follow_path_final_status')==4) and 'error' not in result else '已停止'
                        result['state']=node.stage
                        if 'final_lio_position' in result:
                            result['goal_error_m']=math.dist(result['goal_xy'],result['final_lio_position'])
                        (goal_out/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False))
                        emit('result',path=str(goal_out),**result)
                    elif cmd['action']=='stop':
                        node.stage='已停止'
                        emit('state',text='已请求归零停止')
                except Exception as exc:
                    node.stage='处理失败'
                    emit('error',text=str(exc))
            if perception.poll() is not None and not stopping.is_set():
                raise RuntimeError('实时定位会话已退出')
        finally:
            if camera:
                try:
                    os.killpg(camera.pid,signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    camera.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    camera.kill();camera.wait()
                # The camera shell can exit before its ROS children finish shutting down.
                try:
                    os.killpg(camera.pid,signal.SIGKILL)
                except ProcessLookupError:
                    pass
            close_owned_rviz()
            if control_runtime:
                control_runtime.close()
            for child in (planner,):
                if child and child.poll() is None:
                    child.send_signal(signal.SIGINT)
                    try:child.wait(timeout=6)
                    except subprocess.TimeoutExpired:child.kill();child.wait()
            if node:
                node.destroy_node()
                rclpy.shutdown()
            if perception.poll() is None:
                perception.send_signal(signal.SIGINT)
                try:perception.wait(timeout=45)
                except subprocess.TimeoutExpired:perception.terminate();perception.wait(timeout=8)
            emit('closed',text='会话已结束，目标与轨迹记录已保存')
            if log_file:
                log_file.close()
                log_file=None


if __name__=='__main__':
    threading.Thread(target=read_commands,daemon=True).start()
    for attempt in range(int(os.environ.get('L1_NAV_STARTUP_ATTEMPT','0')),3):
        session_ready=False
        try:
            main()
            break
        except Exception as exc:
            log_file=None
            if stopping.is_set():
                break
            if session_ready or attempt==2:
                emit('error',text=str(exc))
                raise SystemExit(1)
            emit('state',text='定位初始化中断，正在建立新会话（%d/3）：%s'%(attempt+2,exc))
            time.sleep(1)
            # rclpy's default logging/context cannot reliably be reinitialized after a
            # partial startup. Only pre-ready failures may retry in a fresh process.
            environment=os.environ.copy()
            environment['L1_NAV_STARTUP_ATTEMPT']=str(attempt+1)
            os.execve(sys.executable,[sys.executable,str(Path(__file__).resolve())],environment)
