import base64, json, math, struct, time, zlib
import sys, os, signal
signal.signal(signal.SIGPIPE, signal.SIG_DFL)
sys.path.insert(0,'tools')
import numpy as np
import rclpy
from desktop_session_map import cloud_xyz
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from geometry_msgs.msg import PoseStamped, PolygonStamped
from visualization_msgs.msg import MarkerArray
from sensor_msgs.msg import PointCloud2
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
rclpy.init()
node=rclpy.create_node('l1_workbench_readonly')
last={}
grid_cache={}
GRID_INTERVALS={'map':.8,'local_map':0.,'global_cost':.45,'local_cost':.45}
fast_map_at=0.
def emit(kind,data,period):
    now=time.monotonic()
    if now-last.get(kind,0)<period:
        return
    last[kind]=now
    print(json.dumps([kind,data],separators=(',',':'),allow_nan=False),flush=True)
def occupancy(msg,kind):
    period=GRID_INTERVALS[kind]
    if msg.header.frame_id != 'terrain_odom' or time.monotonic()-last.get(kind,0)<period:
        return
    w,h=msg.info.width,msg.info.height
    if not 0<w*h<=1000000:
        return
    p=msg.info.origin.position
    cells=np.asarray(msg.data,dtype=np.int8)
    signature=(w,h,p.x,p.y,msg.info.resolution,cells.tobytes())
    previous=grid_cache.get(kind)
    if previous and previous[0]==signature:
        emit(kind,previous[1],period)
        return
    rows=cells.reshape(h,w)[::-1]
    rgba=np.zeros((h,w,4),dtype=np.uint8)
    rgba[rows>=0]=(36,84,89,180)
    rgba[rows>=45]=(209,123,50,205)
    rgba[rows>=95]=(233,82,78,235)
    raw=b''.join(b'\x00'+row.tobytes() for row in rgba)
    def chunk(name,data):
        return struct.pack('!I',len(data))+name+data+struct.pack('!I',zlib.crc32(name+data))
    png=b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('!IIBBBBB',w,h,8,6,0,0,0))+chunk(b'IDAT',zlib.compress(raw))+chunk(b'IEND',b'')
    grid=dict(png=base64.b64encode(png).decode(),origin=[p.x,p.y],size=[w,h],resolution=msg.info.resolution)
    grid_cache[kind]=(signature,grid)
    emit(kind,grid,period)
def cloud(msg):
    if msg.header.frame_id != 'terrain_odom':
        return
    a=cloud_xyz(msg)
    a=a[np.isfinite(a).all(axis=1)]
    emit('cloud',a[::max(1,(len(a)+999)//1000)].round(3).tolist(),0.)
def odom(msg):
    if msg.header.frame_id != 'terrain_odom':
        return
    p=msg.pose.pose.position
    q=msg.pose.pose.orientation
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    if all(map(math.isfinite,(p.x,p.y,yaw))):
        emit('odom',dict(x=p.x,y=p.y,yaw=yaw),.075)
qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
def local_map(msg,fast):
    global fast_map_at
    now=time.monotonic()
    if fast:
        fast_map_at=now
    if fast or now-fast_map_at>.5:
        occupancy(msg,'local_map')

node.create_subscription(OccupancyGrid,'/navigation/global_map',lambda msg:occupancy(msg,'map'),qos)
node.create_subscription(OccupancyGrid,'/navigation/local_map',lambda msg:local_map(msg,False),qos)
node.create_subscription(OccupancyGrid,'/navigation/workbench_local_map',lambda msg:local_map(msg,True),qos)
node.create_subscription(PointCloud2,'/navigation/display_cloud',cloud,qos_profile_sensor_data)
node.create_subscription(Odometry,'/terrain/odom',odom,qos_profile_sensor_data)
def path_points(msg,key):
    if msg.header.frame_id=='terrain_odom' and time.monotonic()-last.get(key,0)>=.2:
        poses=msg.poses
        emit(key,[[p.pose.position.x,p.pose.position.y] for p in poses[::max(1,(len(poses)+1999)//2000)]],0.2)
def target(msg):
    if msg.header.frame_id!='terrain_odom':
        return
    p=msg.pose.position
    q=msg.pose.orientation
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    emit('selected_goal',dict(x=p.x,y=p.y,yaw=yaw),0)
def polygon(msg,key):
    if msg.header.frame_id in ('terrain_base','terrain_odom'):
        emit(key,dict(frame=msg.header.frame_id,points=[[p.x,p.y] for p in msg.polygon.points]),0.25)
def markers(msg):
    emit('markers',[m.text for m in msg.markers if m.action==0 and m.text][:8],0.2)
node.create_subscription(OccupancyGrid,'/global_costmap/costmap',lambda m:occupancy(m,'global_cost'),qos)
node.create_subscription(OccupancyGrid,'/local_costmap/costmap',lambda m:occupancy(m,'local_cost'),qos)
node.create_subscription(Path,'/navigation/live_path',lambda m:path_points(m,'planned_path'),qos)
node.create_subscription(Path,'/navigation/actual_trajectory',lambda m:path_points(m,'actual_path'),qos)
node.create_subscription(PoseStamped,'/navigation/selected_goal',target,qos)
node.create_subscription(MarkerArray,'/navigation/status_markers',markers,qos)
node.create_subscription(PolygonStamped,'/StopZone',lambda m:polygon(m,'stop_zone'),10)
node.create_subscription(PolygonStamped,'/ApproachZone',lambda m:polygon(m,'approach_zone'),10)
node.create_timer(1.0,lambda:emit('heartbeat',True,0))
emit('bridge','subscribed',0)
rclpy.spin(node)
