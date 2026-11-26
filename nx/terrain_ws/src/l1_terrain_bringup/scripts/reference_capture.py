#!/usr/bin/env python3
"""Capture an operator-selected reference patch with exact observation-pose pairs."""
import collections,csv,json,os,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy,qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PointStamped
from std_msgs.msg import String
from terrain_math import stamp_ns,cloud_xyz,rotation
from reference_math import fit_clicked_reference
class Capture(Node):
 def __init__(self):
  if os.environ.get('ROS_DOMAIN_ID')!='102' or os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('RMW_IMPLEMENTATION')!='rmw_fastrtps_cpp':raise RuntimeError('Private capture environment required')
  super().__init__('terrain_reference_capture');self.session=Path(self.declare_parameter('session','').value)
  if not self.session.is_dir():raise ValueError('Existing session directory required')
  self.pending=[collections.OrderedDict(),collections.OrderedDict()];self.frames=collections.deque(maxlen=20);self.health=None
  self.pub=self.create_publisher(String,'/terrain/calibration/status',5)
  self.create_subscription(PointCloud2,'/terrain/points_odom',lambda m:self.receive(0,m),qos_profile_sensor_data)
  self.create_subscription(Odometry,'/terrain/odom',lambda m:self.receive(1,m),QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE))
  self.create_subscription(String,'/terrain/state_status',self.state,5)
  self.create_subscription(PointStamped,'/clicked_point',self.click,5)
  self.last_status={'state':'WAITING_OPERATOR_POINT','message':'Click an observed point on a known floor. Keep robot stationary.','actuator_connected':False}
  self.create_timer(1.,self.report)
 def state(self,m):
  try:self.health=(time.monotonic(),json.loads(m.data))
  except ValueError:pass
 def receive(self,stream,m):
  ns=stamp_ns(m.header.stamp);self.pending[stream][ns]=m
  while len(self.pending[stream])>20:self.pending[stream].popitem(last=False)
  both=sorted(self.pending[0].keys()&self.pending[1].keys())
  for k in both:
   cloud=self.pending[0].pop(k);odom=self.pending[1].pop(k)
   if cloud.header.frame_id!='terrain_odom' or odom.header.frame_id!=cloud.header.frame_id:continue
   self.frames.append((k,cloud_xyz(cloud),odom))
 def report(self):self.pub.publish(String(data=json.dumps(self.last_status)))
 def click(self,m):
  identifier=str(time.time_ns());directory=self.session/'reference_captures'/identifier;directory.mkdir(parents=True)
  result={'id':identifier,'operator_intent':'known_floor_reference','floor_identity_verified':False,'geometry_verified':False,'capabilities_verified':False,
          'calibration_applied':False,'actuator_connected':False,'click_frame':m.header.frame_id,'click_xyz':[m.point.x,m.point.y,m.point.z]}
  try:
   ns=stamp_ns(m.header.stamp);now=self.get_clock().now().nanoseconds
   if m.header.frame_id!='terrain_odom':raise ValueError('CLICK_FRAME_MISMATCH')
   if now-ns>1000000000 or ns-now>100000000:raise ValueError('STALE_CLICK')
   if not self.health or time.monotonic()-self.health[0]>2 or self.health[1].get('state')!='PREVIEW_ONLY' or self.health[1].get('fault'):raise ValueError('LIO_NOT_READY')
   frames=sorted([v for v in self.frames if 0<=ns-v[0]<=1500000000],key=lambda v:v[0])
   if len(frames)<5 or frames[-1][0]-frames[0][0]<300000000:raise ValueError('INSUFFICIENT_EXACT_PAIRED_HISTORY')
   if now-frames[-1][0]>500000000:raise ValueError('STALE_OBSERVATIONS')
   positions=np.array([[v[2].pose.pose.position.x,v[2].pose.pose.position.y,v[2].pose.pose.position.z] for v in frames])
   if np.max(np.linalg.norm(positions-positions[-1],axis=1))>.02:raise ValueError('ROBOT_NOT_STATIONARY')
   rotations=[]
   for v in frames:
    q=v[2].pose.pose.orientation;rotations.append(rotation([q.x,q.y,q.z,q.w]))
   if max(np.arccos(np.clip((np.trace(r.T@rotations[-1])-1)/2,-1,1)) for r in rotations)>.03:raise ValueError('ROBOT_ROTATED')
   clicked=np.array(result['click_xyz']);all_points=[];counts=[]
   if not np.isfinite(clicked).all():raise ValueError('NONFINITE_CLICK')
   for timestamp,points,odom in frames:
    roi=points[np.linalg.norm(points-clicked,axis=1)<=.3];all_points.append(roi);counts.append({'observation_ns':timestamp,'point_count':len(roi),'pose_xyz':[odom.pose.pose.position.x,odom.pose.pose.position.y,odom.pose.pose.position.z],'pose_qxyzw':[odom.pose.pose.orientation.x,odom.pose.pose.orientation.y,odom.pose.pose.orientation.z,odom.pose.pose.orientation.w]})
   points=np.concatenate(all_points,axis=0)
   with (directory/'observed_patch.csv').open('w',newline='') as f:
    writer=csv.writer(f);writer.writerow(['observation_ns','x_m','y_m','z_m'])
    for v,pts in zip(counts,all_points):
     for p in pts:writer.writerow([v['observation_ns'],float(p[0]),float(p[1]),float(p[2])])
   # Preserve the full 30cm ROI even when only a smaller clean patch can be fit.
   result.update(click_ns=ns,exact_paired_frames=counts,raw_patch_points=len(points))
   result.update(plane=fit_clicked_reference(points,clicked),state='PLANE_PATCH_SAVED',
                 note='Operator-labelled patch; no measured ground truth, no extrinsic update, no passage permission')
  except Exception as e:result.update(state='REFERENCE_REJECTED',reason=str(e))
  (directory/'reference.json').write_text(json.dumps(result,indent=2))
  self.last_status={'id':identifier,'state':result['state'],'reason':result.get('reason'),'message':'仅保存平面样本，地面身份待核对' if result['state']=='PLANE_PATCH_SAVED' else '参照采样条件不足，未应用标定','floor_identity_verified':False,'reference_file':str(directory/'reference.json'),'actuator_connected':False}
  temporary=self.session/'calibration_status.json.tmp';temporary.write_text(json.dumps(self.last_status));temporary.replace(self.session/'calibration_status.json')
  self.get_logger().info(json.dumps(self.last_status));self.report()
def main():
 rclpy.init();n=Capture()
 try:rclpy.spin(n)
 except KeyboardInterrupt:pass
 finally:
  n.destroy_node()
  if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
