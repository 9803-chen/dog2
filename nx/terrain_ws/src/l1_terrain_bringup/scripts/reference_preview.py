#!/usr/bin/env python3
"""Current-session static surface preview; no actuator or navigation output."""
import array,collections,json,os,signal,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import PointCloud2,PointField
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from l1_terrain_interfaces.msg import SurfaceSeed
from terrain_math import stamp_ns,cloud_xyz,rotation
from reference_math import fit_clicked_reference
from reference_surface import ReferenceSurface

class Preview(Node):
 def __init__(self):
  if os.environ.get('ROS_DOMAIN_ID')!='102' or os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('RMW_IMPLEMENTATION')!='rmw_fastrtps_cpp':raise RuntimeError('Private preview environment required')
  super().__init__('terrain_reference_preview');self.session=Path(self.declare_parameter('session','').value).resolve()
  if not self.session.is_dir():raise ValueError('Existing session required')
  self.write_status_file=self.declare_parameter('write_status_file',True).value
  self.core=ReferenceSurface();self.pending=[collections.OrderedDict(),collections.OrderedDict()];self.health=None;self.last_pair=None;self.clock_ns=None;self.id=None;self.pair_count=0;self.drops=0
  self.cloud_pubs=[self.create_publisher(PointCloud2,t,1) for t in ('/terrain/reference/near_plane','/terrain/reference/raised','/terrain/reference/unclassified')]
  self.status_pub=self.create_publisher(String,'/terrain/reference/status',5)
  self.seed_pub=self.create_publisher(SurfaceSeed,'/terrain/reference/seed',5);self.mapping=None;self.seed_capture_ns=0
  self.create_subscription(String,'/terrain/mapping_status',self.mapping_state,5)
  self.create_subscription(PointCloud2,'/terrain/points_odom',lambda m:self.receive(0,m),qos_profile_sensor_data)
  self.create_subscription(Odometry,'/terrain/odom',lambda m:self.receive(1,m),10)
  self.create_subscription(String,'/terrain/state_status',self.state,10)
  self.create_subscription(String,'/terrain/calibration/status',self.reference,5)
  self.create_timer(.2,self.tick)
 # State status is published at 1Hz; allow scheduling jitter. The independent
 # exact cloud/odom watchdog remains 0.6s and immediate FAULT still revokes.
 def healthy(self):return self.health and time.monotonic()-self.health[0]<=2.5 and self.health[1].get('state')=='PREVIEW_ONLY' and not self.health[1].get('fault')
 def mapping_state(self,m):
  try:
   r=json.loads(m.data)
   if r.get('reference_session_id')==self.session.name and isinstance(r.get('epoch'),int) and r['epoch']>=0:
    changed=self.mapping is not None and r['epoch']!=self.mapping[1]['epoch']
    self.mapping=(time.monotonic(),r)
    if changed:
     self.seed_capture_ns=0;self.clear('MAP_EPOCH_CHANGED_REQUIRES_NEW_REFERENCE')
  except ValueError:pass
 def publish_seed(self):
  if not self.mapping:return
  m=SurfaceSeed();m.header.frame_id='terrain_odom';m.session_id=self.session.name;m.map_epoch=int(self.mapping[1]['epoch']);m.capture_ns=self.seed_capture_ns
  if self.core.anchor is not None and self.healthy() and time.monotonic()-self.mapping[0]<=1:
   n,d,q,pos,rot,ns=self.core.anchor;m.active=True;m.center=q.tolist();m.normal=n.tolist();m.base_xyz=pos.tolist();m.offset_d_m=d;m.radius_m=.3
   stamp=self.core.last_ns or ns;m.header.stamp.sec=stamp//1000000000;m.header.stamp.nanosec=stamp%1000000000
  self.seed_pub.publish(m)
 def state(self,m):
  try:self.health=(time.monotonic(),json.loads(m.data))
  except ValueError:self.health=None
  if not self.healthy():self.clear('SOURCE_NOT_HEALTHY')
 def clear(self,reason):
  self.core.invalidate(reason);self.last_pair=None;self.pending[0].clear();self.pending[1].clear();self.empty();self.publish_seed()
 def reference(self,m):
  try:
   status=json.loads(m.data);identifier=status.get('id')
   if not identifier:return
   if not str(identifier).isdigit():raise ValueError('INVALID_REFERENCE_ID')
   if self.id is not None and int(identifier)<=int(self.id):return
   self.id=identifier;self.clear('NEW_REFERENCE_PENDING')
   if status.get('state')!='PLANE_PATCH_SAVED':raise ValueError('REFERENCE_NOT_ACCEPTED')
   expected=self.session/'reference_captures'/identifier/'reference.json';path=Path(status['reference_file']).resolve()
   if path!=expected:raise ValueError('REFERENCE_SESSION_MISMATCH')
   data=json.loads(path.read_text());ns=int(data['click_ns']);now=self.get_clock().now().nanoseconds
   if not self.healthy() or not 0<=now-ns<=2_000_000_000:raise ValueError('REFERENCE_NOT_FRESH_OR_HEALTHY')
   if data.get('id')!=identifier or data.get('state')!='PLANE_PATCH_SAVED' or data.get('click_frame')!='terrain_odom' or data.get('calibration_applied') is not False or data.get('geometry_verified') is not False:raise ValueError('REFERENCE_CONTRACT_MISMATCH')
   # Capture performs exact-time, stationary and geometric checks. Refit from
   # preserved returns rather than trusting a plane copied into a status string.
   import csv
   rows=list(csv.DictReader((path.parent/'observed_patch.csv').open()))
   if len(rows)>120000 or len(rows)!=data['raw_patch_points']:raise ValueError('REFERENCE_POINT_COUNT_MISMATCH')
   points=np.array([[float(row[k]) for k in ('x_m','y_m','z_m')] for row in rows]);plane=fit_clicked_reference(points,data['click_xyz'])
   frames=data['exact_paired_frames'];frame=frames[-1]
   if len(frames)<5 or not 0<=ns-int(frame['observation_ns'])<=500_000_000:raise ValueError('REFERENCE_POSE_MISMATCH')
   stamps=np.array([int(row['observation_ns']) for row in rows]);times=[int(f['observation_ns']) for f in frames]
   if times!=sorted(set(times)) or ns-times[0]>1_500_000_000 or set(stamps)!=set(t for t,f in zip(times,frames) if f['point_count']):raise ValueError('REFERENCE_HISTORY_MISMATCH')
   self.core.set_anchor(plane['normal_xyz'],plane['offset_d_m'],data['click_xyz'],frame['pose_xyz'],rotation(frame['pose_qxyzw']),ns)
   for t,f in zip(times,frames):
    subset=points[stamps==t]
    if len(subset)!=f['point_count']:raise ValueError('REFERENCE_HISTORY_COUNT_MISMATCH')
    self.core.process(subset,t,f['pose_xyz'],rotation(f['pose_qxyzw']))
   if self.core.anchor is None:raise ValueError('REFERENCE_HISTORY_NOT_STATIONARY')
   self.seed_capture_ns=ns
   self.last_pair=(time.monotonic(),times[-1])
  except (ValueError,KeyError,TypeError,OSError) as e:self.clear(str(e));self.get_logger().warning(str(e))
 def receive(self,stream,m):
  now=self.get_clock().now().nanoseconds;ns=stamp_ns(m.header.stamp)
  if m.header.frame_id!='terrain_odom' or (stream==1 and m.child_frame_id!='terrain_base') or not 0<=now-ns<=1_000_000_000:self.drops+=1;return
  if self.core.last_ns is not None and ns<=self.core.last_ns:self.drops+=1;return
  self.pending[stream][ns]=m
  while len(self.pending[stream])>20:self.pending[stream].popitem(last=False);self.drops+=1
  for timestamp in sorted(self.pending[0].keys()&self.pending[1].keys()):
   cloud=self.pending[0].pop(timestamp);odom=self.pending[1].pop(timestamp)
   if not self.healthy():self.clear('SOURCE_NOT_HEALTHY');return
   try:
    p=cloud_xyz(cloud);pose=odom.pose.pose;xyz=[pose.position.x,pose.position.y,pose.position.z];q=pose.orientation
    labels=self.core.process(p,timestamp,xyz,rotation([q.x,q.y,q.z,q.w]));self.last_pair=(time.monotonic(),timestamp);self.pair_count+=1
    self.publish(p,labels,cloud.header.stamp)
   except ValueError as e:self.clear(str(e));self.drops+=1;return
 def publish(self,points,labels,stamp):
  for i,pub in enumerate(self.cloud_pubs):
   xyz=np.asarray(points[labels==i],dtype='<f4');m=PointCloud2();m.header.frame_id='terrain_odom';m.header.stamp=stamp;m.height=1;m.width=len(xyz);m.point_step=12;m.row_step=12*len(xyz);m.is_dense=True
   m.fields=[PointField(name=k,offset=j*4,datatype=7,count=1) for j,k in enumerate(('x','y','z'))];m.data=array.array('B',xyz.tobytes());pub.publish(m)
 def empty(self):self.publish(np.empty((0,3)),np.empty(0),self.get_clock().now().to_msg())
 def tick(self):
  now=self.get_clock().now().nanoseconds
  if self.clock_ns is not None and now<self.clock_ns:self.clear('CLOCK_ROLLBACK_REQUIRES_NEW_REFERENCE');self.core.last_ns=None
  self.clock_ns=now
  if not self.healthy():self.clear('SOURCE_NOT_HEALTHY')
  elif self.id is None:self.core.reason='WAITING_CURRENT_SESSION_REFERENCE'
  elif self.last_pair and (time.monotonic()-self.last_pair[0]>.6 or now-self.last_pair[1]>1_000_000_000):self.clear('STALE_INPUT_REQUIRES_NEW_REFERENCE')
  self.publish_seed()
  result={'state':self.core.reason,'session_id':self.session.name,'capture_id':self.id,'capture_ns':self.seed_capture_ns,'anchor_active':self.core.anchor is not None,
          'radius_m':self.core.radius,'minimum_scans_per_cell':self.core.minimum_scans,'exact_pairs':self.pair_count,'input_drops':self.drops,
          'source_status_age_s':time.monotonic()-self.health[0] if self.health else None,'source_status_timeout_s':2.5,
          'floor_identity_verified':False,'geometry_verified':False,'capabilities_verified':False,'traversability_authorized':False,
          'actuator_connected':False,'live_terrain_map_modified':False,**self.core.counts()}
  self.status_pub.publish(String(data=json.dumps(result)))
  if self.write_status_file:
   temp=self.session/'reference_preview_status.json.tmp';temp.write_text(json.dumps(result,indent=2));temp.replace(self.session/'reference_preview_status.json')

def main():
 # Publish final empty outputs before shutting down the ROS context.
 rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=Preview();running=True
 def stop(sig,frame):
  nonlocal running
  running=False
 for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,stop)
 try:
  while running and rclpy.ok():rclpy.spin_once(node,timeout_sec=.1)
 except KeyboardInterrupt:pass
 finally:
  if rclpy.ok():
   node.empty();node.core.invalidate('ENDED_PREVIEW');node.publish_seed()
  node.destroy_node()
  if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
