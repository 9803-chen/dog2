"""Bounded cumulative LIO cloud for display/export; no navigation or loop closure."""
from pathlib import Path
import math,time
import numpy as np

class VoxelCloud:
 def __init__(self,resolution=.10,max_points=500000):
  self.resolution=resolution;self.max_points=max_points;self.points={};self.frames=0;self.capped=False
 def add(self,xyz):
  xyz=np.asarray(xyz,dtype=np.float32).reshape(-1,3)
  xyz=xyz[np.isfinite(xyz).all(axis=1)]
  if not len(xyz):return
  scaled=np.floor(xyz.astype(np.float64)/self.resolution)
  if np.any(np.abs(scaled)>2**31-1):raise ValueError('Point coordinates exceed export limits')
  keys=scaled.astype(np.int32);_,indices=np.unique(keys,axis=0,return_index=True)
  for i in indices:
   k=tuple(keys[i])
   if k not in self.points:
    if len(self.points)>=self.max_points:self.capped=True;continue
    self.points[k]=tuple(float(v) for v in xyz[i])
  self.frames+=1
 def array(self):return np.asarray(list(self.points.values()),dtype='<f4').reshape(-1,3)

def cloud_xyz(msg):
 fields={v.name:v for v in msg.fields}
 if not all(name in fields and fields[name].datatype==7 and fields[name].count==1 for name in ['x','y','z']):raise ValueError('XYZ float32 fields required')
 if msg.point_step<=0 or msg.width*msg.height>120000 or msg.row_step<msg.point_step*msg.width or len(msg.data)<msg.row_step*msg.height:raise ValueError('Invalid cloud layout')
 if any(fields[n].offset<0 or fields[n].offset+4>msg.point_step for n in ['x','y','z']):raise ValueError('XYZ offsets out of bounds')
 dtype=np.dtype({'names':['x','y','z'],'formats':[('>' if msg.is_bigendian else '<')+'f4']*3,'offsets':[fields[n].offset for n in ['x','y','z']],'itemsize':msg.point_step})
 arr=np.ndarray((msg.height,msg.width),dtype=dtype,buffer=bytes(msg.data),strides=(msg.row_step,msg.point_step))
 return np.stack([arr[n].ravel() for n in ['x','y','z']],axis=1)

class SessionMap:
 def __init__(self,node):
  from sensor_msgs.msg import PointCloud2
  from nav_msgs.msg import Odometry,Path
  from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy,qos_profile_sensor_data
  self.node=node;self.cloud=VoxelCloud();self.last_stamp=0;self.trajectory=[];self.distance=0.;self.epoch=None;self.epoch_changed=False
  self.rejected_clouds=0;self.last_publish=0.;self.header=None
  qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
  self.pub=node.create_publisher(PointCloud2,'/terrain/desktop/cumulative_cloud',qos)
  self.path_pub=node.create_publisher(Path,'/terrain/desktop/trajectory',qos)
  self.cloud_sub=node.create_subscription(PointCloud2,'/terrain/points_odom',self.receive,qos_profile_sensor_data)
  self.odom_sub=node.create_subscription(Odometry,'/terrain/odom',self.receive_odom,qos_profile_sensor_data)
 def receive(self,msg):
  stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
  age=(self.node.get_clock().now().nanoseconds-stamp)*1e-9
  if msg.header.frame_id!='terrain_odom' or stamp<=self.last_stamp or age<-.1 or age>1. or self.epoch_changed:
   self.rejected_clouds+=1;return
  try:self.cloud.add(cloud_xyz(msg))
  except (ValueError,TypeError,OverflowError):self.rejected_clouds+=1;return
  self.last_stamp=stamp;self.header=msg.header
 def receive_odom(self,msg):
  if msg.header.frame_id!='terrain_odom' or self.epoch_changed:return
  p=msg.pose.pose.position;q=msg.pose.pose.orientation;values=[p.x,p.y,p.z,q.x,q.y,q.z,q.w]
  stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
  if not all(math.isfinite(v) for v in values):return
  if self.trajectory:
   prev=self.trajectory[-1]
   if stamp<=prev[0] or stamp-prev[0]<200000000:return
   self.distance+=math.dist(values[:3],prev[1:4])
  if len(self.trajectory)<10000:self.trajectory.append((stamp,*values))
 def set_epoch(self,value):
  if value is None:return
  if self.epoch is None:self.epoch=value
  elif self.epoch!=value:self.epoch_changed=True
 def publish(self):
  if self.header is None or time.monotonic()-self.last_publish<2:return
  from sensor_msgs.msg import PointCloud2,PointField
  from geometry_msgs.msg import PoseStamped
  from nav_msgs.msg import Path
  points=self.cloud.array();msg=PointCloud2();msg.header=self.header;msg.height=1;msg.width=len(points)
  msg.fields=[PointField(name=n,offset=i*4,datatype=7,count=1) for i,n in enumerate(['x','y','z'])]
  msg.point_step=12;msg.row_step=12*len(points);msg.is_dense=True;msg.data=points.tobytes();self.pub.publish(msg)
  path=Path();path.header=self.header
  for ns,x,y,z,qx,qy,qz,qw in self.trajectory:
   pose=PoseStamped();pose.header.frame_id='terrain_odom';pose.header.stamp.sec=ns//10**9;pose.header.stamp.nanosec=ns%10**9
   pose.pose.position.x=x;pose.pose.position.y=y;pose.pose.position.z=z
   pose.pose.orientation.x=qx;pose.pose.orientation.y=qy;pose.pose.orientation.z=qz;pose.pose.orientation.w=qw
   path.poses.append(pose)
  self.path_pub.publish(path);self.last_publish=time.monotonic()
 def save(self,session):
  from session_durability import atomic_write,write_json,filesystem_barrier
  p=Path(session)/'cumulative_map';p.mkdir(exist_ok=True);points=self.cloud.array()
  if not len(points) or self.epoch_changed:raise RuntimeError('Cumulative cloud empty or coordinate epoch changed')
  header=('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n'%(len(points),len(points))).encode()
  cloud_hash=atomic_write(p/'cumulative_cloud.pcd',header+points.tobytes())
  rows=['stamp_ns,x,y,z,qx,qy,qz,qw']+[','.join(str(v) for v in row) for row in self.trajectory]
  atomic_write(p/'trajectory.csv',('\n'.join(rows)+'\n').encode())
  result={'points':len(points),'frames':self.cloud.frames,'voxel_resolution_m':self.cloud.resolution,'capacity_points':self.cloud.max_points,'capacity_reached':self.cloud.capped,
   'frame':'terrain_odom','coordinate_epoch':self.epoch,'last_input_unix_ns':self.last_stamp,'bounds_xyz_m':[points.min(axis=0).tolist(),points.max(axis=0).tolist()],
   'trajectory_samples':len(self.trajectory),'trajectory_length_m':self.distance,'loop_closure':False,'localization_restored':False,'navigation_map':False,'pcd_sha256':cloud_hash}
  write_json(p/'metadata.json',result);filesystem_barrier(p)
  return {'success':True,'path':str(p),**result}
