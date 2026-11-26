"""Connect native FollowPath, velocity smoothing and collision monitoring on current LIO."""
import contextlib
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
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from nav_msgs.msg import OccupancyGrid,Path as NavPath
from rclpy.qos import QoSProfile,DurabilityPolicy
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import FollowPath
from rclpy.action import ActionClient
from nx_route_gateway import Gateway
from navigation_motion_profile import MAX_FORWARD_MPS,MAX_YAW_RADPS,FORWARD_ACCEL_MPS2,FORWARD_DECEL_MPS2,YAW_ACCEL_RADPS2
from navigation_motion_profile import BODY_LENGTH_M,BODY_WIDTH_M,FOOTPRINT_PADDING_M,SOFT_CLEARANCE_M,NEAR_OBSTACLE_SPEED_RATIO
from navigation_motion_profile import GOAL_XY_TOLERANCE_M,GOAL_YAW_TOLERANCE_RAD
from navigation_motion_profile import RECOVERY_REPLAN_LIMIT,RECOVERY_WAIT_SECONDS,RECOVERY_RETRY_DELAYS


def pose_yaw(pose):
    q=pose.orientation
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def operator_goal_reached(pose,goal):
    distance=math.hypot(pose.position.x-goal.position.x,pose.position.y-goal.position.y)
    difference=pose_yaw(pose)-pose_yaw(goal)
    angle=abs(math.atan2(math.sin(difference),math.cos(difference)))
    return distance<=GOAL_XY_TOLERANCE_M and angle<GOAL_YAW_TOLERANCE_RAD


def planning_goal(start,goal):
    """Prefer an approach heading already inside the user's final heading cone."""
    result=copy.deepcopy(goal)
    dx=goal.pose.position.x-start.pose.position.x;dy=goal.pose.position.y-start.pose.position.y
    yaw=math.atan2(dy,dx) if math.hypot(dx,dy)>.15 else pose_yaw(start.pose)
    difference=yaw-pose_yaw(goal.pose)
    if abs(math.atan2(math.sin(difference),math.cos(difference)))<GOAL_YAW_TOLERANCE_RAD:
        result.pose.orientation.x=result.pose.orientation.y=0.
        result.pose.orientation.z=math.sin(yaw/2);result.pose.orientation.w=math.cos(yaw/2)
    return result


def planning_goal_candidates(start,goal,preferred=None):
    candidates=[planning_goal(start,goal),copy.deepcopy(goal)]
    for yaw in (pose_yaw(start.pose),0.,math.pi/2,math.pi,-math.pi/2):
        difference=yaw-pose_yaw(goal.pose)
        if abs(math.atan2(math.sin(difference),math.cos(difference)))<GOAL_YAW_TOLERANCE_RAD:
            item=copy.deepcopy(goal);item.pose.orientation.x=item.pose.orientation.y=0.
            item.pose.orientation.z=math.sin(yaw/2);item.pose.orientation.w=math.cos(yaw/2)
            candidates.append(item)
    if preferred is not None:
        item=copy.deepcopy(goal);item.pose.orientation=copy.deepcopy(preferred)
        difference=pose_yaw(item.pose)-pose_yaw(goal.pose)
        if abs(math.atan2(math.sin(difference),math.cos(difference)))<GOAL_YAW_TOLERANCE_RAD:
            candidates.insert(0,item)
    result=[]
    for item in candidates:
        if not any(abs(math.atan2(math.sin(pose_yaw(item.pose)-pose_yaw(old.pose)),math.cos(pose_yaw(item.pose)-pose_yaw(old.pose))))<.01 for old in result):result.append(item)
    return result


def body_polygon(padding=0.):
    x,y=BODY_LENGTH_M/2+padding,BODY_WIDTH_M/2+padding
    return [[x,y],[x,-y],[-x,-y],[-x,y]]


def inflation_settings():
    # Smac's polygon checker needs a field covering the circumscribed radius.
    # This field is traversable cost; it is not an added circular hard obstacle.
    extent=math.hypot(BODY_LENGTH_M/2+FOOTPRINT_PADDING_M,BODY_WIDTH_M/2+FOOTPRINT_PADDING_M)
    return dict(inflation_radius=math.ceil((extent+SOFT_CLEARANCE_M)/.05)*.05,cost_scaling_factor=12.)


def clear_rectangle(blocked, info, cx, cy, bearing, along, across):
    origin = info.origin.position
    resolution = info.resolution
    c, s = math.cos(bearing), math.sin(bearing)
    ex = abs(c) * along + abs(s) * across
    ey = abs(s) * along + abs(c) * across
    x0 = math.floor((cx - ex - origin.x) / resolution)
    x1 = math.floor((cx + ex - origin.x) / resolution)
    y0 = math.floor((cy - ey - origin.y) / resolution)
    y1 = math.floor((cy + ey - origin.y) / resolution)
    if x0 < 0 or y0 < 0 or x1 >= info.width or y1 >= info.height:
        return False

    row, col = np.nonzero(blocked[y0:y1 + 1, x0:x1 + 1])
    ox = origin.x + (x0 + col + .5) * resolution - cx
    oy = origin.y + (y0 + row + .5) * resolution - cy
    # SAT: reject exactly when a blocked square intersects the swept oriented rectangle.
    cell_projection = (abs(c) + abs(s)) * resolution / 2
    intersects = ((abs(ox) <= ex + resolution / 2) & (abs(oy) <= ey + resolution / 2)
                  & (abs(c * ox + s * oy) <= along + cell_projection)
                  & (abs(-s * ox + c * oy) <= across + cell_projection))
    return not np.any(intersects)


def clear_straight_path(start, goal, costmap, *, allow_turn=False, final=True, blocked=None,
                        min_length=GOAL_XY_TOLERANCE_M, walking_heading_limit=.12):
    """Check a straight swept rectangle, with an optional separately checked starting pivot."""
    if costmap is None or start.header.frame_id != costmap.header.frame_id or goal.header.frame_id != start.header.frame_id:
        return None
    info = costmap.info
    if info.resolution <= 0. or abs(pose_yaw(info.origin)) > 1e-6:
        return None
    x, y = start.pose.position.x, start.pose.position.y
    dx, dy = goal.pose.position.x - x, goal.pose.position.y - y
    length = math.hypot(dx, dy)
    # A short intermediate leg would stop almost immediately at the position tolerance.
    if not min_length < length <= 5.:
        return None
    bearing = math.atan2(dy, dx)
    yaw = pose_yaw(start.pose)
    heading_change = math.remainder(bearing - yaw, math.tau)
    # A small correction can be tracked while walking. The swept line below
    # includes the full displacement of a corner through this heading change.
    pivot = abs(heading_change) > walking_heading_limit
    if pivot and (not allow_turn or abs(heading_change) >= math.pi - .05):
        return None
    if final and abs(math.remainder(bearing - pose_yaw(goal.pose), math.tau)) >= GOAL_YAW_TOLERANCE_RAD - .08:
        return None
    if blocked is None:
        cells = np.asarray(costmap.data).reshape(info.height, info.width)
        blocked = (cells < 0) | (cells >= 100)
    half_length = BODY_LENGTH_M / 2 + FOOTPRINT_PADDING_M
    half_width = BODY_WIDTH_M / 2 + FOOTPRINT_PADDING_M
    radius = math.hypot(half_length, half_width)
    reserve = .015 + (0. if pivot else radius * abs(heading_change))
    if not clear_rectangle(blocked, info, x + dx / 2, y + dy / 2, bearing,
                           half_length + reserve + length / 2, half_width + reserve):
        return None
    if pivot:
        steps = math.ceil(abs(heading_change) / .08)
        # Pad each sample for the largest corner displacement between samples.
        margin = .015 + radius * abs(heading_change) / steps / 2
        for step in range(steps + 1):
            angle = yaw + heading_change * step / steps
            if not clear_rectangle(blocked, info, x, y, angle, half_length + margin, half_width + margin):
                return None

    path = NavPath()
    path.header = copy.deepcopy(start.header)
    path.poses = [copy.deepcopy(start), copy.deepcopy(goal)]
    path.poses[-1].header = copy.deepcopy(start.header)
    if not final:
        q = path.poses[-1].pose.orientation
        q.x = q.y = 0.
        q.z, q.w = math.sin(bearing / 2), math.cos(bearing / 2)
    line = control_path(path)
    if pivot:
        line.poses.insert(0, copy.deepcopy(start))
    return line


def checked_direct_arrival(start, goal, costmap):
    direct = clear_straight_path(start, goal, costmap, allow_turn=True)
    if direct is not None or costmap is None:
        return direct
    dx = goal.pose.position.x - start.pose.position.x
    dy = goal.pose.position.y - start.pose.position.y
    distance = math.hypot(dx, dy)
    if distance <= .25:
        return None
    # Look only on the existing approach line and inside the operator's arrival region.
    for retreat in (.05, .10):
        end = copy.deepcopy(goal)
        end.pose.position.x -= retreat * dx / distance
        end.pose.position.y -= retreat * dy / distance
        direct = clear_straight_path(start, end, costmap, allow_turn=True)
        if direct is not None:
            return direct
    return None


def shorten_lattice_path(start, goal, path, costmap):
    """Replace a chain of discrete turns only with a complete, swept-clear route using fewer turns."""
    if costmap is None or len(path.poses) < 3:
        return path
    anchors = []
    at_pivot = False
    for previous, current in zip(path.poses, path.poses[1:]):
        a, b = previous.pose.position, current.pose.position
        same = math.hypot(b.x - a.x, b.y - a.y) < 1e-4
        pivot = same and abs(math.remainder(pose_yaw(current.pose) - pose_yaw(previous.pose), math.tau)) > .01
        if pivot and not at_pivot:
            anchors.append(copy.deepcopy(previous))
        at_pivot = pivot
    if not anchors or len(anchors) > 24:
        return path
    cells = np.asarray(costmap.data).reshape(costmap.info.height, costmap.info.width)
    blocked = (cells < 0) | (cells >= 100)
    anchors.append(copy.deepcopy(goal))
    for anchor in anchors:
        anchor.header = copy.deepcopy(start.header)

    candidate = NavPath()
    candidate.header = copy.deepcopy(start.header)
    candidate.poses = []
    current = start
    index = 0
    turns = 0
    while index < len(anchors):
        for next_index in range(len(anchors) - 1, index - 1, -1):
            link = clear_straight_path(current, anchors[next_index], costmap, allow_turn=True,
                                       final=next_index == len(anchors) - 1, blocked=blocked)
            if link is not None:
                break
        else:
            return path
        first, second = (p.pose.position for p in link.poses[:2])
        turns += first.x == second.x and first.y == second.y
        if turns >= len(anchors) - 1:
            return path
        candidate.poses.extend(link.poses if not candidate.poses else link.poses[1:])
        current = link.poses[-1]
        index = next_index + 1
    return candidate


def control_path(path):
    """Give the point-index critics a consistent five-centimetre path spacing."""
    if len(path.poses)<2:
        return path
    xyz=np.array([[p.pose.position.x,p.pose.position.y,p.pose.position.z] for p in path.poses])
    keep=np.r_[True,np.linalg.norm(np.diff(xyz[:,:2],axis=0),axis=1)>1e-6]
    xyz=xyz[keep]
    if len(xyz)<2:
        return path
    distance=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(xyz[:,:2],axis=0),axis=1))]
    sample=np.r_[np.arange(0.,distance[-1],.05),distance[-1]]
    positions=np.column_stack([np.interp(sample,distance,xyz[:,i]) for i in range(3)])
    result=copy.deepcopy(path)
    result.poses=[]
    for i,position in enumerate(positions):
        pose=copy.deepcopy(path.poses[0])
        pose.header=copy.deepcopy(path.header)
        pose.pose.position.x,pose.pose.position.y,pose.pose.position.z=map(float,position)
        if i+1<len(positions):
            dx,dy=positions[i+1,:2]-position[:2]
            yaw=math.atan2(dy,dx)
            pose.pose.orientation.x=pose.pose.orientation.y=0.
            pose.pose.orientation.z=math.sin(yaw/2)
            pose.pose.orientation.w=math.cos(yaw/2)
        else:
            pose.pose.orientation=copy.deepcopy(path.poses[-1].pose.orientation)
        result.poses.append(pose)
    return result


def split_control_segment(path):
    """Finish a planned pivot before following the next translation segment."""
    def yaw(p):
        q=p.pose.orientation
        return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    for i in range(1,len(path.poses)):
        a,b=path.poses[i-1],path.poses[i]
        same=math.hypot(a.pose.position.x-b.pose.position.x,a.pose.position.y-b.pose.position.y)<1e-4
        turn=abs(math.atan2(math.sin(yaw(b)-yaw(a)),math.cos(yaw(b)-yaw(a))))>.01
        if same and turn:
            end=i
            while end+1<len(path.poses):
                nxt=path.poses[end+1]
                if math.hypot(nxt.pose.position.x-b.pose.position.x,nxt.pose.position.y-b.pose.position.y)>=1e-4:break
                end+=1
            if i>1:
                head=copy.deepcopy(path);head.poses=head.poses[:i]
                tail=copy.deepcopy(path);tail.poses=tail.poses[i-1:]
                return control_path(head),tail
            if end+1<len(path.poses):
                difference=yaw(path.poses[end])-yaw(path.poses[0])
                if i==1 and abs(math.atan2(math.sin(difference),math.cos(difference)))<=.08:
                    remaining=copy.deepcopy(path);remaining.poses=remaining.poses[end:]
                    return split_control_segment(remaining)
                head=copy.deepcopy(path);head.poses=head.poses[:end+1]
                tail=copy.deepcopy(path);tail.poses=tail.poses[end:]
                return control_path(head),tail
    return control_path(path),None


def control_segment(path):
    head,tail=split_control_segment(path)
    return head,tail is not None


def is_turn_segment(path):
    if len(path.poses)<2:return False
    first=path.poses[0].pose.position
    return all(math.hypot(p.pose.position.x-first.x,p.pose.position.y-first.y)<1e-4 for p in path.poses) and abs(math.atan2(math.sin(pose_yaw(path.poses[-1].pose)-pose_yaw(path.poses[0].pose)),math.cos(pose_yaw(path.poses[-1].pose)-pose_yaw(path.poses[0].pose))))>.01


def prepare_control_segment(path,pose):
    head,tail=split_control_segment(path)
    if is_turn_segment(head):
        for p in head.poses:p.pose.position=copy.deepcopy(pose.position)
    return head,tail


def rejoin_after_turn(segment, start, local_costmap):
    """Check the walking entry from the settled pose to the next part of this leg."""
    position = (start.pose.position.x, start.pose.position.y)
    points = [(p.pose.position.x, p.pose.position.y) for p in segment.poses]
    nearest = min(range(len(points)), key=lambda i: math.dist(position, points[i]))
    # Resampled walking legs have 5 cm spacing. Leave the pivot and any
    # waypoints already passed behind the robot out of the controller's path.
    anchor = min(nearest + 7, len(points) - 1)
    link = clear_straight_path(start, segment.poses[anchor], local_costmap,
                               final=False, min_length=.02, walking_heading_limit=.35)
    if link is None:
        return None
    link.poses.extend(segment.poses[anchor + 1:])
    link.poses[-1].pose.orientation = copy.deepcopy(segment.poses[-1].pose.orientation)
    return link


def follow_path_request(path, has_more, goal):
    request = FollowPath.Goal()
    request.path = path
    request.controller_id = 'TurnInPlace' if is_turn_segment(path) else 'FollowPath'
    request.goal_checker_id = segment_goal_checker(path, has_more, goal)
    return request


def segment_goal_checker(path,has_more,goal=None):
    if is_turn_segment(path):return 'turn_goal_checker'
    if has_more:return 'segment_goal_checker'
    if goal is not None:
        end = path.poses[-1].pose.position
        if math.hypot(end.x-goal.position.x,end.y-goal.position.y)>.029:
            return 'arrival_region_goal_checker'
    return 'general_goal_checker'


class TranslationProgress:
    """Bound repeated turns without forward progress while tracking a translation segment."""

    def __init__(self):
        self.position = None
        self.heading = 0.
        self.rotation = 0.

    def update(self, pose):
        position = (pose.position.x, pose.position.y)
        heading = pose_yaw(pose)
        if self.position is None or math.dist(position, self.position) >= .18:
            self.position = position
            self.rotation = 0.
        else:
            self.rotation += abs(math.remainder(heading - self.heading, math.tau))
        self.heading = heading
        return self.rotation > math.radians(75)


def control_parameters(conf, out):
    local = conf['local_costmap']['local_costmap']['ros__parameters']
    local.update(global_frame='terrain_odom', robot_base_frame='terrain_base',
                 rolling_window=True,width=5,height=5,use_sim_time=False,track_unknown_space=True,
                 plugins=['static_layer','obstacle_layer','inflation_layer'],resolution=.05,
                 update_frequency=5.,publish_frequency=2.)
    local.update(footprint=str(body_polygon()),footprint_padding=FOOTPRINT_PADDING_M)
    local.pop('robot_radius',None)
    local['inflation_layer'].update(inflation_settings())
    local['static_layer'] = conf['global_costmap']['global_costmap']['ros__parameters']['static_layer'].copy()
    local['static_layer'].update(map_topic='/navigation/local_map',plugin='nav2_costmap_2d::StaticLayer')
    local['inflation_layer']['plugin']='nav2_costmap_2d::InflationLayer'
    local['obstacle_layer']=dict(plugin='nav2_costmap_2d::ObstacleLayer',enabled=True,
        observation_sources='cloud',cloud=dict(topic='/terrain/points_odom',sensor_frame='terrain_lidar',data_type='PointCloud2',
        marking=True,clearing=True,min_obstacle_height=-.10,max_obstacle_height=.8,
        obstacle_max_range=5.,raytrace_max_range=6.,observation_persistence=0.))
    controller = conf['controller_server']['ros__parameters']
    controller.update(use_sim_time=False, odom_topic='/terrain/odom', controller_frequency=20.)
    controller.update(controller_plugins=['FollowPath','TurnInPlace'],progress_checker_plugin='progress_checker',
                      goal_checker_plugins=['general_goal_checker','segment_goal_checker','turn_goal_checker',
                                            'arrival_region_goal_checker'])
    controller['progress_checker'].update(plugin='nav2_controller::SimpleProgressChecker',
        required_movement_radius=.20,movement_time_allowance=10.)
    controller['general_goal_checker']['plugin']='nav2_controller::SimpleGoalChecker'
    controller['FollowPath']=dict(plugin='nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
        desired_linear_vel=MAX_FORWARD_MPS,lookahead_dist=.25,min_lookahead_dist=.25,max_lookahead_dist=.4,
        use_velocity_scaled_lookahead_dist=True,lookahead_time=.9,
        rotate_to_heading_angular_vel=MAX_YAW_RADPS,
        rotate_to_heading_min_angle=.5,use_rotate_to_heading=False,allow_reversing=False,
        max_angular_accel=YAW_ACCEL_RADPS2,use_collision_detection=True,
        max_allowed_time_to_collision_up_to_carrot=1.,use_regulated_linear_velocity_scaling=True,
        regulated_linear_scaling_min_radius=.6,regulated_linear_scaling_min_speed=.15,
        use_cost_regulated_linear_velocity_scaling=True,cost_scaling_dist=.3,cost_scaling_gain=1.,
        inflation_cost_scaling_factor=local['inflation_layer'].get('cost_scaling_factor',3.),
        min_approach_linear_velocity=.08,approach_velocity_scaling_dist=.4,transform_tolerance=.2)
    controller['TurnInPlace'] = dict(controller['FollowPath'], use_rotate_to_heading=True)
    controller['general_goal_checker'].update(xy_goal_tolerance=.12,
        yaw_goal_tolerance=GOAL_YAW_TOLERANCE_RAD-1e-6,stateful=False)
    controller['arrival_region_goal_checker']=dict(controller['general_goal_checker'],xy_goal_tolerance=.025)
    controller['segment_goal_checker']=dict(plugin='nav2_controller::SimpleGoalChecker',
        xy_goal_tolerance=.10,yaw_goal_tolerance=math.pi,stateful=False)
    controller['turn_goal_checker']=dict(plugin='nav2_controller::SimpleGoalChecker',
        xy_goal_tolerance=.5,yaw_goal_tolerance=.08,stateful=False)
    optimizer = conf['velocity_optimizer']['ros__parameters']
    optimizer.update(use_sim_time=False, odom_topic='/terrain/odom', velocity_timeout=.2,
                     max_velocity=[MAX_FORWARD_MPS,0.,MAX_YAW_RADPS],
                     min_velocity=[0.,0.,-MAX_YAW_RADPS],
                     max_accel=[FORWARD_ACCEL_MPS2,.4,YAW_ACCEL_RADPS2],
                     max_decel=[-FORWARD_DECEL_MPS2,-.6,-YAW_ACCEL_RADPS2])
    # Use the configured body polygon with an additional stop margin for this short route.
    stop_zone = [v for xy in body_polygon(FOOTPRINT_PADDING_M) for v in xy]
    slow_zone = [v for xy in body_polygon(FOOTPRINT_PADDING_M+SOFT_CLEARANCE_M) for v in xy]
    conf['collision_monitor'] = {'ros__parameters': dict(use_sim_time=False, base_frame_id='terrain_base',
        odom_frame_id='terrain_odom', cmd_vel_in_topic='/navigation/cmd_vel_smoothed',
        cmd_vel_out_topic='/navigation/cmd_vel_filtered', source_timeout=.3, stop_pub_timeout=1.,
        keep_zero_heartbeat=True,
        transform_tolerance=.2, base_shift_correction=False, polygons=['StopZone','ApproachZone'],
        StopZone=dict(type='polygon',points=stop_zone,action_type='stop',max_points=0,visualize=True),
        SlowZone=dict(type='polygon',points=slow_zone,action_type='slowdown',slowdown_ratio=NEAR_OBSTACLE_SPEED_RATIO,max_points=3,visualize=True),
        ApproachZone=dict(type='polygon',action_type='approach',
            footprint_topic='/local_costmap/published_footprint',time_before_collision=1.2,
            simulation_time_step=.05,max_points=0,visualize=True),
        observation_sources=['cloud'], cloud=dict(type='pointcloud',topic='/terrain/points_odom',
                                                  min_height=-.10,max_height=.8))}
    dest = out/'control.yaml'
    dest.write_text(yaml.safe_dump({k:conf[k] for k in ('local_costmap','controller_server','velocity_optimizer','collision_monitor')}))
    return dest


def planning_clearance(conf):
    """Use the actual padded polygon in SE2, rather than a circular hard exclusion."""
    g=conf['global_costmap']['global_costmap']['ros__parameters']
    g.pop('robot_radius',None)
    # Reserve half a grid diagonal for rounding the continuous robot centre.
    # The controller and the hard stop keep the measured body plus 2 cm.
    planner_padding=FOOTPRINT_PADDING_M+math.sqrt(2)*.05/2
    g.update(footprint=str(body_polygon()),footprint_padding=planner_padding,
             plugins=['static_layer','obstacle_layer','inflation_layer'])
    g.setdefault('static_layer',{})['plugin']='nav2_costmap_2d::StaticLayer'
    g['obstacle_layer']=dict(plugin='nav2_costmap_2d::ObstacleLayer',enabled=True,footprint_clearing_enabled=False,
        observation_sources='cloud',cloud=dict(topic='/terrain/points_odom',sensor_frame='terrain_lidar',data_type='PointCloud2',
        marking=True,clearing=True,min_obstacle_height=-.10,max_obstacle_height=.8,
        obstacle_max_range=5.,raytrace_max_range=6.,observation_persistence=0.))
    g['inflation_layer'].update(plugin='nav2_costmap_2d::InflationLayer',**inflation_settings())
    p=conf['planner_server']['ros__parameters']
    p['planner_plugins']=['GridBased']
    p['GridBased']=dict(plugin='nav2_smac_planner/SmacPlannerLattice',tolerance=.025,allow_unknown=False,
        lattice_filepath=str(Path(__file__).resolve().with_name('navigation_stop_turn_primitives.json')),
        max_iterations=200000,max_on_approach_iterations=1000,max_planning_time=.5,
        allow_reverse_expansion=False,smooth_path=False,cache_obstacle_heuristic=False,
        analytic_expansion_max_length=.01,
        rotation_penalty=1.,cost_penalty=2.,change_penalty=.05,non_straight_penalty=1.05,lookup_table_size=10.)
    return planner_padding


class RouteUnavailable(RuntimeError):
    """A current map cannot provide a route. A later observation may change that."""


def ensure_start_clear(runtime):
    status=runtime.collision_snapshot()
    if status['blocked']:
        raise RouteUnavailable('起点保护区有障碍，停车等待（%s，%d 个回波）'%
            (status.get('polygon','StopZone'),status.get('point_count',0)))


class ObservationUnavailable(RuntimeError):
    """No motion may be sent until fresh observations and a fresh route recover."""


class ControlRuntime:
    """Own one control pipeline and its subscriptions for the navigation session."""
    def __init__(self,node,conf,core,out):
        self.node=node
        self.conf=conf
        self.core=core
        self.out=out
        self.stack=contextlib.ExitStack()
        self.processes=[]
        self.subscriptions=[]
        self.latest={}
        self.trace=None
        self.client=None
        self.ready=False
        self.collision_status=None
        self.collision_status_at=0.
        self.last_collision_event=0.
        self.last_collision_reason=None
        self.local_costmap=None
        self.collision_arc=None

    def capture_rejection(self,out,index):
        payload={'collision_status':self.collision_status}
        m=self.local_costmap
        if m is not None:
            payload['local_costmap']=dict(frame=m.header.frame_id,width=m.info.width,height=m.info.height,
                resolution=m.info.resolution,origin=[m.info.origin.position.x,m.info.origin.position.y],
                stamp_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec,data=list(m.data))
        if self.collision_arc is not None:
            payload['predicted_collision_arc']=[[p.pose.position.x,p.pose.position.y,pose_yaw(p.pose)] for p in self.collision_arc.poses]
        if self.node.odom is not None:
            p=self.node.odom.pose.pose
            payload['robot_pose']=[p.position.x,p.position.y,pose_yaw(p)]
        (out/('controller_rejection_'+str(index)+'.json')).write_text(json.dumps(payload))

    def fresh_local_costmap(self):
        message = self.local_costmap
        if message is None:
            return None
        stamp = message.header.stamp
        age = self.node.get_clock().now().nanoseconds - (stamp.sec * 10**9 + stamp.nanosec)
        return message if 0 <= age <= 850_000_000 else None

    def record_collision(self,msg):
        try:
            status=json.loads(msg.data)
            if not isinstance(status.get('stamp_ns'),int) or status['stamp_ns']<=0:
                return
            if not all(isinstance(status.get(key),bool) for key in ('sources_valid','blocked')):
                return
        except (ValueError,TypeError):
            return
        now=time.monotonic()
        self.collision_status=status
        self.collision_status_at=now
        self.node.navigation_blocked=status['blocked']
        reason=(status.get('reason'),status['sources_valid'])
        if now-self.last_collision_event>=.25 or reason!=self.last_collision_reason:
            callback=getattr(self.node,'navigation_event',None)
            if callback:callback('collision',**status)
            self.last_collision_event=now
            self.last_collision_reason=reason

    def collision_snapshot(self):
        status=self.collision_status
        if status is None or time.monotonic()-self.collision_status_at>.2:
            raise ObservationUnavailable('避障状态输出过期，保持停车')
        age=(self.node.get_clock().now().nanoseconds-status['stamp_ns'])*1e-9
        if not 0<=age<=.3:
            raise ObservationUnavailable('避障状态时间戳过期，保持停车')
        if not status['sources_valid']:
            raise ObservationUnavailable('避障点云或坐标变换无效，保持停车')
        try:self.node.start_pose()
        except RuntimeError as exc:raise ObservationUnavailable('定位或同步点云过期，保持停车') from exc
        return status

    def record(self,stage,msg):
        row=(time.monotonic_ns(),stage,msg.linear.x,msg.linear.y,msg.angular.z)
        self.latest[stage]=row
        if self.trace is not None:
            self.trace.append(row)
            callback=getattr(self.node,'navigation_event',None)
            if callback:
                callback('velocity',stage=stage,vx=msg.linear.x,vy=msg.linear.y,wz=msg.angular.z)

    def __enter__(self):
        try:
            self.start()
            return self
        except BaseException:
            self.close()
            raise

    def start(self):
        node,core,out=self.node,self.core,self.out
        out.mkdir(parents=True,exist_ok=True)
        params=control_parameters(copy.deepcopy(self.conf),out)
        specs = [
            (Path('/opt/ros/humble'), 'nav2_controller','controller_server','controller_server',
             ['-r','cmd_vel:=/navigation/cmd_vel_raw']),
            (core,'navigo_velocity_optimizer','velocity_smoother','velocity_optimizer',
             ['-r','__node:=velocity_optimizer','-r','cmd_vel:=/navigation/cmd_vel_raw','-r','cmd_vel_smoothed:=/navigation/cmd_vel_smoothed']),
            (core.parent/'guard_install','navigo_collision_monitor','collision_monitor','collision_monitor',
             ['--log-level','getCurrentPose:=WARN','--log-level','getTransform:=WARN',
              '--log-level','transformPoseInTargetFrame:=WARN'])]
        for stage in ('raw','smoothed','filtered'):
            self.subscriptions.append(node.create_subscription(Twist,'/navigation/cmd_vel_'+stage,
                lambda m,s=stage:self.record(s,m),1))
        self.subscriptions.append(node.create_subscription(String,'/collision_monitor/status',self.record_collision,1))
        self.subscriptions.append(node.create_subscription(OccupancyGrid,'/local_costmap/costmap',
            lambda m:setattr(self,'local_costmap',m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)))
        self.subscriptions.append(node.create_subscription(NavPath,'/lookahead_collision_arc',
            lambda m:setattr(self,'collision_arc',m),1))
        def stop(proc):
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
        for prefix,pkg,exe,name,remap in specs:
            binary = prefix/'lib'/pkg/exe if pkg=='nav2_controller' else prefix/pkg/'lib'/pkg/exe
            log = self.stack.enter_context((out/(name+'.log')).open('w'))
            environment=os.environ.copy()
            if pkg=='nav2_controller':
                environment['LD_LIBRARY_PATH']='/opt/ros/humble/lib:'+environment.get('LD_LIBRARY_PATH','')
            proc = subprocess.Popen([str(binary),'--ros-args','--params-file',str(params),*remap],
                                    stdout=log,stderr=subprocess.STDOUT,env=environment)
            self.processes.append(proc)
            self.stack.callback(stop,proc)
        for _,_,_,name,_ in reversed(specs):
            change = node.create_client(ChangeState,'/'+name+'/change_state')
            try:
                node.until(change.service_is_ready,8,name+' startup timeout')
                discovery_until=time.monotonic()+.3
                while time.monotonic()<discovery_until:rclpy.spin_once(node,timeout_sec=.02)
                for transition in (1,3):
                    req = ChangeState.Request()
                    req.transition.id = transition
                    if not node.wait(change.call_async(req),12).success:
                        raise RuntimeError(name+' lifecycle transition failed')
            finally:
                node.destroy_client(change)
        node.start_pose()
        self.client=ActionClient(node,FollowPath,'follow_path')
        node.until(self.client.server_is_ready,6,'FollowPath unavailable')
        node.until(lambda:self.collision_status is not None,3,'Collision status unavailable')
        self.ready=True

    def check(self,require_pose=True):
        if not self.ready or any(p.poll() is not None for p in self.processes):
            raise RuntimeError('Navigation control pipeline is unavailable; reconnect the session')
        if require_pose:self.node.start_pose()
        if not self.client.server_is_ready():
            raise RuntimeError('FollowPath unavailable')

    def close(self):
        self.ready=False
        self.stack.close()
        if self.client is not None:
            self.client.destroy()
            self.client=None
        for subscription in self.subscriptions:
            self.node.destroy_subscription(subscription)
        self.subscriptions.clear()

    def __exit__(self,*_):
        self.close()


def prime_gateway(node,gateway):
    """Wait for real fresh feedback rather than sleeping for a fixed half second."""
    deadline=time.monotonic()+.5
    while True:
        if getattr(node,'stop_requested',False):
            raise RuntimeError('Operator requested stop')
        ack=gateway.send(0.,0.)
        if ack['feedback_fresh'] and ack['mode']==18 and ack.get('motor_status')==0:
            return
        if time.monotonic()>=deadline:
            raise RuntimeError('RK controller feedback unavailable')
        until=time.monotonic()+.02
        while time.monotonic()<until:
            rclpy.spin_once(node,timeout_sec=.005)


class ObstacleWait:
    """Bound a genuine obstacle wait and debounce clearance without weakening freshness gates."""
    def __init__(self):
        self.waiting=False
        self.total=0.
        self.last_at=None
        self.clear_since=None

    def update(self,now,blocked):
        elapsed=0. if self.last_at is None else max(0.,now-self.last_at)
        self.last_at=now
        waited=elapsed if self.waiting else 0.
        self.total+=waited
        if self.total>RECOVERY_WAIT_SECONDS:
            raise RuntimeError('障碍等待累计超过60秒，保持停车')
        if blocked:
            self.waiting=True
            self.clear_since=None
            return 'blocked',waited
        if self.waiting:
            if self.clear_since is None:self.clear_since=now
            return ('ready' if now-self.clear_since>=.4 else 'clearing'),waited
        return 'running',waited

    def resumed(self):
        self.waiting=False
        self.clear_since=None


def run_control(node, path, conf, core, out, result):
    full_path=path
    with contextlib.ExitStack() as stack:
        runtime=getattr(node,'control_runtime',None)
        if runtime is None:
            runtime=stack.enter_context(ControlRuntime(node,conf,core,out))
        runtime.check()
        client=runtime.client
        trace=[]
        runtime.trace=trace
        stack.callback(setattr,runtime,'trace',None)
        token=os.environ.get('L1_ROUTE_TOKEN')
        gateway=Gateway(token) if token else None
        def close_gateway():
            if gateway:
                try:
                    gateway.close()
                except (OSError,ValueError) as exc:
                    result['receiver_close_error']=str(exc)
        if gateway:
            stack.callback(close_gateway)
            prime_gateway(node,gateway)
        if getattr(node,'stop_requested',False):
            raise RuntimeError('Operator requested stop')
        path,pending_path=prepare_control_segment(full_path,node.start_pose().pose)
        has_more=pending_path is not None
        turn_anchor=copy.deepcopy(path.poses[0].pose.position) if is_turn_segment(path) else None
        translation_progress = TranslationProgress()
        selected_goal = getattr(node,'goal',None)
        selected_pose = selected_goal.pose if selected_goal is not None else None
        req = follow_path_request(path, has_more, selected_pose)
        submitted_at=time.monotonic_ns()
        def record_segment(segment):
            p=segment.poses[-1].pose
            row=dict(kind='turn' if is_turn_segment(segment) else 'translate',
                x=p.position.x,y=p.position.y,yaw=pose_yaw(p),checker=segment_goal_checker(segment,pending_path is not None,selected_pose))
            result.setdefault('control_segments',[]).append(row)
            callback=getattr(node,'navigation_event',None)
            if callback:callback('control_segment',**row)
        record_segment(path)
        runtime.latest.clear()
        try:
            handle = node.wait(client.send_goal_async(req),6)
        except BaseException:
            runtime.close()
            raise
        result['follow_path_accepted'] = handle.accepted
        if not handle.accepted:
            raise RuntimeError('Controller rejected this route')
        command_epoch=time.monotonic_ns()
        runtime.latest.clear()
        completion=handle.get_result_async()
        replacement=None
        def cancel_pending():
            nonlocal replacement,handle,completion
            try:
                if replacement is not None:
                    new_handle=node.wait(replacement,6)
                    replacement=None
                    if new_handle.accepted:
                        handle=new_handle
                        completion=handle.get_result_async()
                if not completion.done():
                    node.wait(handle.cancel_goal_async(),5)
                    node.wait(completion,6)
            except BaseException:
                runtime.close()
                raise
        stack.callback(cancel_pending)
        initial=node.start_pose().pose
        free_goal=getattr(node,'free_goal_navigation',False)
        path_xy=[(p.pose.position.x,p.pose.position.y) for p in full_path.poses]
        path_length=sum(math.dist(a,b) for a,b in zip(path_xy,path_xy[1:]))
        budget=min(240.,max(20.,path_length/.05+15.)) if free_goal else 12.
        result['execution_kind']='rviz_map_goal' if free_goal else ('operator_confirmed_flat_half_metre' if gateway else 'controller_output_capture')
        end = time.monotonic()+(budget if gateway else 1.5)
        lease_end = time.monotonic()+290.
        replacement_path=None
        replacement_full_path=None
        replacement_has_more=False
        result['path_replacements']=0
        result['obstacle_resumptions']=0
        result['observation_resumptions']=0
        result['controller_replans']=0
        result['planner_empty_retries']=0
        result['recovery_clear_wakeups']=0
        result['short_observation_holds']=0
        result['turn_handoffs_rejoined']=0
        controller_replan_active=False
        controller_cancel_at=None
        stale_output_since=None
        observation_since=None
        observation_total=0.
        observation_last=None
        short_observation_hold=False
        pause_had_observation_fault=False
        resume_observation=False
        obstacle_wait=ObstacleWait()
        pause_target=None
        pause_cancel=None
        pause_at=0.
        resume_pending=False
        segment_pending=False
        turn_stop_since=None
        handoff_since=None
        handoff_still_since=None
        segment_replan_started=False
        resume_replan_started=False
        avoidance_event_at=0.
        recovery_retry_at=0.
        recovery_since=None
        clearance_revision=getattr(node,'recovery_clear_revision',0)

        def request_controller_replan(reason):
            nonlocal controller_replan_active, controller_cancel_at, has_more, segment_replan_started, recovery_retry_at, recovery_since
            gateway.send(0.,0.)
            if result['controller_replans']>=RECOVERY_REPLAN_LIMIT:
                raise RuntimeError(f'{reason}，已达到本次重规划次数上限，保持停车')
            controller_replan_active=True
            recovery_since=time.monotonic()
            result['controller_replans']+=1
            recovery_retry_at=time.monotonic()+RECOVERY_RETRY_DELAYS[result['controller_replans']-1]
            node.grid.recovery_clearing=True
            has_more=True
            segment_replan_started=False
            if not completion.done():
                controller_cancel_at=time.monotonic()
                handle.cancel_goal_async()
            capture=getattr(runtime,'capture_rejection',None)
            if capture:capture(out,result['controller_replans'])
            callback=getattr(node,'navigation_event',None)
            if callback:callback('route_recovery',text=f'{reason}，保持停车并等待新地图（{result["controller_replans"]}/{RECOVERY_REPLAN_LIMIT}）')

        def try_recovery_path(force, now):
            nonlocal recovery_retry_at, resume_replan_started, segment_replan_started
            if now<recovery_retry_at:
                return None
            if force:
                runtime.latest.clear()
                node.recovery_attempt=result['controller_replans']+result['planner_empty_retries']
            try:
                return node.refresh_navigation_path(force=force)
            except RouteUnavailable as exc:
                result['planner_empty_retries']+=1
                attempt=result['planner_empty_retries']
                if attempt>RECOVERY_REPLAN_LIMIT:
                    raise RuntimeError('重规划后仍未找到可通行路线，保持停车') from exc
                recovery_retry_at=now+RECOVERY_RETRY_DELAYS[attempt-1]
                resume_replan_started=False
                segment_replan_started=False
                callback=getattr(node,'navigation_event',None)
                if callback:callback('route_recovery',text=f'暂未找到可通行路线，停车等待下一次规划（{attempt}/{RECOVERY_REPLAN_LIMIT}）')
                return None

        try:
            began=time.monotonic()
            tick=0.
            while time.monotonic()<min(end,lease_end):
                rclpy.spin_once(node,timeout_sec=.02)
                if getattr(node,'stop_requested',False):
                    raise RuntimeError('Operator requested stop')
                if not gateway or time.monotonic()-tick<.05:
                    continue
                now=time.monotonic()
                if controller_replan_active and not obstacle_wait.waiting:
                    end+=now-tick
                tick=now
                if recovery_since is not None and tick-recovery_since>=RECOVERY_WAIT_SECONDS:
                    raise RuntimeError('重规划等待超过60秒，保持停车')
                target=getattr(node,'goal',None)
                if free_goal and target is not None:
                    try:current=node.start_pose().pose
                    except RuntimeError:current=None
                    if current is not None and operator_goal_reached(current,target.pose):
                        gateway.send(0.,0.)
                        result['operator_goal_reached']=True
                        result['execution_end']='operator_goal_tolerance'
                        break
                if replacement is not None and replacement.done():
                    new_handle=replacement.result()
                    replacement=None
                    if not new_handle.accepted:
                        raise RuntimeError('Controller rejected the updated path')
                    handle=new_handle
                    completion=handle.get_result_async()
                    has_more=replacement_has_more
                    pending_path=replacement_tail
                    turn_anchor=copy.deepcopy(replacement_path.poses[0].pose.position) if is_turn_segment(replacement_path) else None
                    if turn_anchor is not None or segment_pending or resume_pending:
                        translation_progress = TranslationProgress()
                    turn_stop_since=None
                    handoff_since=None
                    handoff_still_since=None
                    record_segment(replacement_path)
                    path_xy=[(p.pose.position.x,p.pose.position.y) for p in replacement_full_path.poses]
                    result['path_replacements']+=1
                    controller_replan_active=False
                    controller_cancel_at=None
                    stale_output_since=None
                    recovery_retry_at=0.
                    recovery_since=None
                    node.grid.recovery_clearing=False
                    if segment_pending:
                        segment_pending=False;segment_replan_started=False
                        command_epoch=time.monotonic_ns();runtime.latest.clear()
                    if resume_pending:
                        resume_pending=False
                        obstacle_wait.resumed()
                        node.navigation_waiting=False
                        node.navigation_observation_waiting=False
                        resume_replan_started=False
                        command_epoch=time.monotonic_ns()
                        runtime.latest.clear()
                        result['obstacle_resumptions']+=1
                        if resume_observation:result['observation_resumptions']+=1
                        callback=getattr(node,'navigation_event',None)
                        if callback:callback('avoidance',state='resumed',wait_s=obstacle_wait.total,reason='observation' if resume_observation else 'obstacle')
                        pause_had_observation_fault=False
                # A completed route does not become a new obstacle wait at its endpoint.
                if completion.done() and not has_more and not obstacle_wait.waiting and completion.result().status==4:
                    if free_goal and target is not None and not operator_goal_reached(node.start_pose().pose,target.pose):
                        request_controller_replan('动作结束但尚未达到目标容差')
                    else:
                        result['execution_end']='controller_finished'
                        break
                runtime.check(require_pose=False)
                observation_error=None
                try:
                    collision=runtime.collision_snapshot()
                    if observation_last is not None:observation_total+=tick-observation_last
                    observation_since=None
                    observation_last=None
                    if short_observation_hold:
                        command_epoch=time.monotonic_ns()
                        runtime.latest.clear()
                        short_observation_hold=False
                except ObservationUnavailable as exc:
                    # Fail closed immediately; only the goal is retained during a bounded
                    # observation outage. No expired velocity or path is replayed.
                    observation_error=str(exc)
                    if observation_since is None:observation_since=tick
                    if observation_last is not None:observation_total+=tick-observation_last
                    observation_last=tick
                    collision=dict(blocked=True,sources_valid=False,point_count=0,polygon='')
                    gateway.send(0.,0.)
                    if tick-observation_since>2. or observation_total>5.:
                        raise RuntimeError('观测持续失效超过2秒或累计超过5秒，已停止本次目标，请恢复定位和点云后重新选点')
                    if (free_goal and tick-observation_since<.25 and not obstacle_wait.waiting
                            and not controller_replan_active and replacement is None and not completion.done()):
                        if not short_observation_hold:
                            result['short_observation_holds']+=1
                        short_observation_hold=True
                        continue
                    short_observation_hold=False
                    pause_had_observation_fault=True
                if observation_total>5.:
                    raise RuntimeError('观测失效累计超过5秒，已停止本次目标，请恢复定位和点云后重新选点')
                new_clearance=getattr(node,'recovery_clear_revision',0)
                if new_clearance!=clearance_revision and collision['sources_valid'] and not collision['blocked']:
                    clearance_revision=new_clearance
                    if recovery_retry_at>tick+.25:
                        recovery_retry_at=tick+.25
                        result['recovery_clear_wakeups']+=1
                if (completion.done() and not controller_replan_active and not obstacle_wait.waiting
                        and not collision['blocked'] and (not has_more or completion.result().status!=4)):
                    if completion.result().status==6 and free_goal:
                        request_controller_replan('跟踪器拒绝当前路径')
                    else:
                        result['execution_end']='controller_finished'
                        break
                phase,waited=obstacle_wait.update(tick,collision['blocked'])
                node.navigation_waiting=obstacle_wait.waiting
                node.navigation_observation_waiting=pause_had_observation_fault and obstacle_wait.waiting
                node.grid.recovery_clearing=obstacle_wait.waiting or controller_replan_active
                end+=waited
                if phase!='running':
                    # Pause the controller so a deliberate obstacle wait does not trip its
                    # progress timeout. Hardware continues to receive explicit zero commands.
                    gateway.send(0.,0.)
                    if not free_goal:
                        raise RuntimeError('停止区检测到障碍，短程执行已停止')
                    if pause_target is not handle:
                        pause_target=handle
                        pause_at=tick
                        pause_cancel=handle.cancel_goal_async() if not completion.done() else None
                    if not completion.done() and tick-pause_at>2.:
                        raise RuntimeError('避障等待时控制器未及时停止，已结束本次目标')
                    callback=getattr(node,'navigation_event',None)
                    if callback and tick-avoidance_event_at>=.5:
                        callback('avoidance',state=phase,wait_s=obstacle_wait.total,
                            point_count=collision.get('point_count',0),polygon=collision.get('polygon',''),
                            reason='observation' if pause_had_observation_fault else 'obstacle',detail=observation_error)
                        avoidance_event_at=tick
                    if phase=='blocked':
                        resume_replan_started=False
                        continue
                    if phase=='clearing' or not completion.done() or replacement is not None:
                        continue
                    # Demand a path computed after clearance, never reuse a path from before
                    # the stop. Both localization and collision state were checked above.
                    if tick<recovery_retry_at:
                        continue
                    force=not resume_replan_started
                    resume_replan_started=True
                    updated=try_recovery_path(force,tick)
                    if updated is not None:
                        replacement_full_path=updated
                        replacement_path,replacement_tail=prepare_control_segment(updated,node.start_pose().pose)
                        replacement_has_more=replacement_tail is not None
                        request=follow_path_request(replacement_path,replacement_has_more,selected_pose)
                        replacement=client.send_goal_async(request)
                        resume_pending=True
                        resume_observation=pause_had_observation_fault
                    continue
                if controller_replan_active and not completion.done():
                    gateway.send(0.,0.)
                    if tick-controller_cancel_at>2.:
                        raise RuntimeError('重新规划前控制器未及时确认停止')
                    continue
                if completion.done() and has_more:
                    gateway.send(0.,0.)
                    if replacement is None:
                        if controller_replan_active and tick<recovery_retry_at:
                            continue
                        force=not segment_replan_started
                        segment_replan_started=True
                        updated=try_recovery_path(force,tick) if controller_replan_active else pending_path
                        if updated is not None:
                            start=node.start_pose()
                            replacement_path,replacement_tail=prepare_control_segment(updated,start.pose)
                            if turn_anchor is not None and not controller_replan_active and not is_turn_segment(replacement_path):
                                if handoff_since is None:
                                    handoff_since=tick
                                twist=node.odom.twist.twist
                                if abs(twist.angular.z)>.18 or abs(twist.linear.x)>.12:
                                    handoff_still_since=None
                                elif handoff_still_since is None:
                                    handoff_still_since=tick
                                local=runtime.fresh_local_costmap()
                                if local is None or handoff_still_since is None or tick-handoff_still_since<.15:
                                    if tick-handoff_since>1.5:
                                        request_controller_replan('转向后位姿或局部地图尚未稳定')
                                    continue
                                replacement_path=rejoin_after_turn(replacement_path,start,local)
                                if replacement_path is None:
                                    request_controller_replan('实测位姿无法安全接回下一行走段')
                                    continue
                                result['turn_handoffs_rejoined']+=1
                            replacement_full_path=updated
                            replacement_has_more=replacement_tail is not None
                            request=follow_path_request(replacement_path,replacement_has_more,selected_pose)
                            replacement=client.send_goal_async(request);segment_pending=True
                    continue
                pose=node.start_pose().pose
                if turn_anchor is not None and math.hypot(pose.position.x-turn_anchor.x,pose.position.y-turn_anchor.y)>.2:
                    raise RuntimeError('原地转向漂移超过20厘米，已停车')
                if free_goal and turn_anchor is None and translation_progress.update(pose):
                    request_controller_replan('行走段转向过多且没有前进')
                    continue
                dx=pose.position.x-initial.position.x
                dy=pose.position.y-initial.position.y
                displacement=math.hypot(dx,dy)
                result['displacement_m']=displacement
                result['last_position']=[pose.position.x,pose.position.y]
                if free_goal:
                    if min(math.dist((pose.position.x,pose.position.y),p) for p in path_xy)>.25:
                        raise RuntimeError('Robot deviated from the planned path')
                elif displacement>.55:
                    raise RuntimeError('Route distance limit exceeded')
                q=initial.orientation
                heading=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.z*q.z+q.y*q.y))
                if not free_goal and abs(-dx*math.sin(heading)+dy*math.cos(heading))>.12:
                    raise RuntimeError('Lateral route limit exceeded')
                if (not free_goal and displacement>=.44) or completion.done():
                    result['execution_end']='controller_finished' if completion.done() else 'goal_threshold'
                    break
                if not free_goal and time.monotonic()-began>3. and displacement<.015:
                    raise RuntimeError('No physical progress from navigation commands')
                latest={s:runtime.latest.get(s) for s in ('raw','filtered')}
                if any(r is None or r[0]<command_epoch for r in latest.values()):
                    if time.monotonic_ns()-command_epoch>500_000_000:
                        raise RuntimeError('No fresh navigation output after goal acceptance')
                    gateway.send(0.,0.)
                    continue
                if any((time.monotonic_ns()-r[0])>200_000_000 for r in latest.values()):
                    gateway.send(0.,0.)
                    if not free_goal:
                        raise RuntimeError('Raw or filtered navigation output expired')
                    if stale_output_since is None:
                        stale_output_since=tick
                    elif tick-stale_output_since>.5:
                        request_controller_replan('导航速度输出持续过期')
                    continue
                stale_output_since=None
                raw=latest['filtered']
                if turn_anchor is not None and (abs(raw[2])>1e-4 or abs(latest['raw'][2])>1e-4):
                    gateway.send(0.,0.)
                    if turn_stop_since is None:turn_stop_since=tick
                    if tick-turn_stop_since>2.:
                        raise RuntimeError('转向前直行速度未能归零，已停车')
                    continue
                turn_stop_since=None
                vx=max(0.,min(MAX_FORWARD_MPS,raw[2]))
                wz=max(-MAX_YAW_RADPS,min(MAX_YAW_RADPS,raw[4]))
                if free_goal and turn_anchor is None and vx<.02 and wz:
                    vx=wz=0.
                ack=gateway.send(vx,wz)
                if (vx or wz) and 'selection_to_first_command_s' not in result:
                    selected_at=getattr(node,'goal_selected_at',None)
                    if selected_at is not None:
                        result['selection_to_first_command_s']=(time.monotonic_ns()-selected_at)*1e-9
                    result['follow_path_to_first_command_s']=(time.monotonic_ns()-submitted_at)*1e-9
                    callback=getattr(node,'navigation_event',None)
                    if callback:
                        callback('latency',goal_id=getattr(node,'goal_revision',None),
                            selection_to_first_command_s=result.get('selection_to_first_command_s'),
                            follow_path_to_first_command_s=result['follow_path_to_first_command_s'])
                callback=getattr(node,'navigation_event',None)
                if callback:
                    callback('execution',vx=vx,wz=wz,mode=ack['mode'],seq=ack['seq'],
                        motion_mode=ack.get('motion_mode'),motor_status=ack.get('motor_status'),
                        measured_vx=node.odom.twist.twist.linear.x,measured_wz=node.odom.twist.twist.angular.z,
                        feedback_fresh=ack['feedback_fresh'])
            else:
                if gateway:result['execution_end']='time_limit'
        finally:
            node.navigation_waiting=False
            node.navigation_observation_waiting=False
            node.grid.recovery_clearing=False
            result['obstacle_wait_s']=round(obstacle_wait.total,3)
            result['observation_outage_s']=round(observation_total,3)
            close_gateway()
            if gateway:
                result['motion_packets_sent']=gateway.seq
            cancel_pending()
            result['follow_path_final_status'] = node.wait(completion,6).status
            settle=time.monotonic()+1.2
            while time.monotonic()<settle:
                rclpy.spin_once(node,timeout_sec=.04)
            result['final_lio_position']=[node.odom.pose.pose.position.x,node.odom.pose.pose.position.y]
            linear=node.odom.twist.twist.linear
            result['stop_linear_speed_estimate_m_s']=math.hypot(linear.x,linear.y)
            result['stop_pose_age_s']=(node.get_clock().now().nanoseconds-node.grid.last_ns)*1e-9
            import json
            (out/'velocity.json').write_text(json.dumps(trace))
            result['velocity_stages'] = {s: {'samples':len(values),'peak_abs_vx':max([abs(r[2]) for r in values],default=None),
                'peak_abs_wz':max([abs(r[4]) for r in values],default=None)}
                for s in ('raw','smoothed','filtered') for values in [[r for r in trace if r[1]==s]]}
        if gateway and result.get('execution_end')=='time_limit':
            raise RuntimeError('Navigation session time limit reached')
