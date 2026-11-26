#!/usr/bin/env python3
"""Existing RS subscriber -> Unix socket -> quarantined private raw preview."""
import argparse,collections,json,os,signal,socket,struct,threading,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message,deserialize_message
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from terrain_math import stamp_ns,cloud_xyz
MAX_PACKET=16*1024*1024

def environment(role):
 expected={'ROS_DOMAIN_ID':'24','RMW_IMPLEMENTATION':'rmw_zenoh_cpp'} if role=='source' else {'ROS_DOMAIN_ID':'102','RMW_IMPLEMENTATION':'rmw_fastrtps_cpp','ROS_LOCALHOST_ONLY':'1'}
 if any(os.environ.get(k)!=v for k,v in expected.items()):raise RuntimeError('RS role middleware isolation violated')
def receive_exact(conn,size,stop):
 data=bytearray()
 while len(data)<size:
  if stop.is_set():raise EOFError('Preview ending')
  try:part=conn.recv(size-len(data))
  except socket.timeout:continue
  if not part:raise EOFError('RS source disconnected')
  data.extend(part)
 return bytes(data)
class RawSink(Node):
 def __init__(self,args):
  super().__init__('terrain_rs_raw_preview');self.args=args;self.stop=threading.Event();self.queue=collections.deque(maxlen=2);self.closed=False;self.read_error=None;self.fault=None
  self.count=0;self.queue_drops=0;self.last_ns=0;self.last_arrival=None;self.began=time.monotonic();self.last_points=0;self.last_age=None;self.empty_sent=False
  self.pub=self.create_publisher(PointCloud2,'/terrain/rs/raw_points',1);self.status_pub=self.create_publisher(String,'/terrain/rs/status',5)
  self.server=socket.socket(socket.AF_UNIX,socket.SOCK_STREAM);self.server.bind(args.socket);os.chmod(args.socket,0o600);self.server.listen(1);self.server.settimeout(10);self.conn=None
  self.thread=threading.Thread(target=self.receive,daemon=True);self.thread.start();self.create_timer(.02,self.pump);self.create_timer(.2,self.report)
 def receive(self):
  try:
   self.conn,_=self.server.accept();self.conn.settimeout(.2)
   while not self.stop.is_set():
    size=struct.unpack('!I',receive_exact(self.conn,4,self.stop))[0]
    if not 0<size<=MAX_PACKET:raise ValueError('Invalid RS packet size')
    data=receive_exact(self.conn,size,self.stop)
    if len(self.queue)==self.queue.maxlen:self.queue_drops+=1
    self.queue.append(data)
  except (OSError,EOFError,ValueError) as e:self.read_error=str(e)
  finally:self.closed=True
 def empty(self):
  m=PointCloud2();m.header.frame_id='rs_native_unverified';m.header.stamp=self.get_clock().now().to_msg();m.height=1;self.pub.publish(m);self.empty_sent=True
 def pump(self):
  if self.closed and not Path(self.args.stop_file).is_file():self.fault=self.read_error or 'RS socket closed';raise RuntimeError(self.fault)
  while self.queue:
   m=deserialize_message(self.queue.popleft(),PointCloud2);ns=stamp_ns(m.header.stamp);age=(self.get_clock().now().nanoseconds-ns)*1e-9
   if m.header.frame_id!='base_link':raise ValueError('RS declared frame changed; re-audit source')
   if ns<=self.last_ns or ns<=0 or not -.1<=age<=1:raise ValueError(f'RS invalid observation timestamp: current_ns={ns} previous_ns={self.last_ns} age_s={age:.9f}')
   xyz=cloud_xyz(m)
   if not len(xyz):raise ValueError('RS cloud has no finite returns')
   self.last_points=len(xyz);self.last_age=age;self.last_ns=ns;self.last_arrival=time.monotonic();self.count+=1;self.empty_sent=False
   # Quarantine the ambiguous source label; values and original stamp remain
   # unchanged. There is deliberately no transform to terrain_base or odom.
   m.header.frame_id='rs_native_unverified';self.pub.publish(m)
  if self.last_arrival is None:
   if time.monotonic()-self.began>10:raise RuntimeError('RS startup received no valid cloud')
  else:
   age=time.monotonic()-self.last_arrival
   if age>.6 and not self.empty_sent:self.empty()
   if age>2 and not Path(self.args.stop_file).is_file():raise RuntimeError('RS raw stream stalled')
 def report(self):
  stale=self.last_arrival is not None and time.monotonic()-self.last_arrival>.6
  r={'state':'FAULT' if self.fault else 'STALE' if stale else 'RAW_PREVIEW_ONLY' if self.count else 'WAITING_SOURCE',
   'source_topic':'/rs_pointcloud','source_declared_frame':'base_link','output_frame':'rs_native_unverified',
   'accepted_clouds':self.count,'last_observation_ns':self.last_ns,'last_finite_points':self.last_points,'last_arrival_age_s':self.last_age,'bridge_queue_drops':self.queue_drops,
   'fault':self.fault,
   'geometry_verified':False,'frame_extrinsics_verified':False,'sensor_exposure_clock_verified':False,
   'point_stamp_preserved':True,'point_payload_preserved':True,'calibration_applied':False,'terrain_fusion_enabled':False,'actuator_connected':False,'motion_enabled':False}
  self.status_pub.publish(String(data=json.dumps(r)))
  p=Path(self.args.session)/'rs_status.json';temp=p.with_suffix('.tmp');temp.write_text(json.dumps(r,indent=2));temp.replace(p)
 def close(self):
  self.stop.set();self.empty()
  for stream in (self.conn,self.server):
   if stream:
    try:stream.shutdown(socket.SHUT_RDWR)
    except OSError:pass
    stream.close()
  self.thread.join(timeout=1)

def main():
 ap=argparse.ArgumentParser();ap.add_argument('role',choices=['source','sink']);ap.add_argument('--socket',required=True);ap.add_argument('--stop-file',required=True);ap.add_argument('--session',required=True);a=ap.parse_args();environment(a.role)
 if len(a.socket.encode())>=108 or not Path(a.session).is_dir():raise ValueError('Invalid RS preview session or socket')
 running=True
 def stop(sig,frame):
  nonlocal running
  running=False
 rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
 for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,stop)
 node=None;conn=None
 try:
  if a.role=='source':
   conn=socket.socket(socket.AF_UNIX,socket.SOCK_STREAM);conn.settimeout(.5);deadline=time.monotonic()+10
   while True:
    try:conn.connect(a.socket);break
    except (FileNotFoundError,ConnectionRefusedError):
     if time.monotonic()>deadline:raise
     time.sleep(.05)
   node=rclpy.create_node('terrain_rs_factory_subscriber',enable_rosout=False,start_parameter_services=False)
   def callback(m):
    data=serialize_message(m)
    if not 0<len(data)<=MAX_PACKET:raise ValueError('RS packet outside allowed bound')
    conn.sendall(struct.pack('!I',len(data))+data)
   sub=node.create_subscription(PointCloud2,'/rs_pointcloud',callback,qos_profile_sensor_data)
  else:node=RawSink(a)
  while running and rclpy.ok():rclpy.spin_once(node,timeout_sec=.05)
 except Exception as error:
  if a.role=='sink' and node is not None:node.fault=str(error);node.report()
  raise
 finally:
  if a.role=='sink' and node is not None:node.close()
  if node is not None:node.destroy_node()
  if conn:conn.close()
  if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
