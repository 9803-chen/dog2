#!/usr/bin/env python3
"""Atomic terrain costs; incomplete physical evidence always vetoes authorization."""
import array,collections,copy,json,os,pathlib,time,signal
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from grid_map_msgs.msg import GridMap
from std_msgs.msg import String,Float32MultiArray
from l1_terrain_interfaces.msg import TerrainContract
from cost_engine import compute,capabilities_valid,Reason
from cost_grid import decode,allocate_epoch

PROOFS=('ground_classification_verified','variance_calibrated','geometry_thresholds_validated',
        'clearance_verified','self_filter_verified')

class Producer(Node):
 def __init__(self,**kwargs):
  super().__init__('terrain_cost_producer',**kwargs)
  path=self.declare_parameter('capabilities_file','').value
  self.caps=yaml.safe_load(pathlib.Path(path).read_text())
  if not isinstance(self.caps,dict):raise ValueError('Missing capability record')
  self.directory=self.declare_parameter('epoch_directory','/home/robot/project_code/official_repos/terrain_ws/state').value
  self.epoch=allocate_epoch(self.directory,time.time_ns());self.map_epoch=None
  self.maps=collections.OrderedDict();self.statuses=collections.OrderedDict();self.last=None
  self.last_stamp=0;self.last_progress=0.;self.last_clock=0;self.rejected=0;self.count=0;self.reason='WAITING_MAP'
  self.pub=self.create_publisher(TerrainContract,'/terrain/nav_contract',1)
  self.status_pub=self.create_publisher(String,'/terrain/cost_status',5)
  self.create_subscription(GridMap,'/terrain/local_map',self.grid,1)
  self.create_subscription(String,'/terrain/mapping_status',self.status,5)
  self.create_timer(.1,self.watchdog)
 def grid(self,g):
  stamp=g.header.stamp.sec*1000000000+g.header.stamp.nanosec
  self.maps[(g.header.frame_id,stamp)]=g
  while len(self.maps)>4:self.maps.popitem(last=False)
  self.pair((g.header.frame_id,stamp))
 def status(self,m):
  try:
   s=json.loads(m.data);stamp=s['last_input_ns'];frame=s['frame']
   if isinstance(stamp,bool) or not isinstance(stamp,int) or not isinstance(frame,str):raise ValueError('Invalid status key')
  except (ValueError,TypeError,KeyError):self.reject('INVALID_STATUS');return
  self.statuses[(frame,stamp)]=s
  while len(self.statuses)>4:self.statuses.popitem(last=False)
  self.pair((frame,stamp))
 def reject(self,why):
  self.reason=why;self.rejected+=1
  if self.last is not None:
   m=copy.deepcopy(self.last);m.geometry_verified=False;m.source_healthy=False;m.capabilities_verified=False
   m.grid.data[0].data=array.array('f',[255.])*len(m.grid.data[0].data);self.pub.publish(m)
  self.publish_status(0,0,0,{})
 def pair(self,key):
  if key not in self.maps or key not in self.statuses:return
  g=self.maps.pop(key);s=self.statuses.pop(key);stamp=key[1];clock=self.get_clock().now().nanoseconds
  try:
   epoch=s['epoch']
   if isinstance(epoch,bool) or not isinstance(epoch,int) or not 0<=epoch<2**64:raise ValueError('INVALID_MAP_EPOCH')
   if self.map_epoch is not None and epoch<self.map_epoch:raise ValueError('MAP_EPOCH_ROLLBACK')
   if self.map_epoch is not None and epoch>self.map_epoch:
    self.epoch=allocate_epoch(self.directory,time.time_ns());self.last_stamp=0;self.last=None
   self.map_epoch=epoch
   if stamp<self.last_stamp:raise ValueError('MAP_TIME_REVERSED')
   if stamp>clock+100000000 or clock-stamp>500000000:raise ValueError('STALE_OR_FUTURE_MAP')
   layers=decode(g,s,clock)
   healthy=s.get('state')=='PREVIEW_ONLY' and time.monotonic()-self.last_progress<.5
   if stamp>self.last_stamp:self.last_progress=time.monotonic();healthy=s.get('state')=='PREVIEW_ONLY'
   required=('ground_candidate','ground_variance','ground_step','ground_last_observed',
             'ground_slope','ground_roughness','clearance_free_height','clearance_last_observed')
   verified=all(s.get(k) is True for k in PROOFS) and all(k in g.layers for k in required)
   costs,reasons=compute(layers,g.info.resolution,self.caps,geometry_verified=verified,source_healthy=healthy)
   m=TerrainContract();m.header=copy.deepcopy(g.header);m.epoch=self.epoch
   m.geometry_verified=verified;m.capabilities_verified=capabilities_valid(self.caps);m.source_healthy=healthy
   m.grid.header=copy.deepcopy(g.header);m.grid.info=copy.deepcopy(g.info)
   m.grid.layers=['nav_cost'];m.grid.basic_layers=['nav_cost']
   # Our mapper recreates a zero-start map; unsupported circular layouts fail in decode.
   a=Float32MultiArray();a.layout=copy.deepcopy(g.data[0].layout)
   a.data=array.array('f',costs.astype(np.float32).ravel(order='F'));m.grid.data=[a]
   self.last_stamp=stamp;self.last=m;self.count+=1;self.pub.publish(m)
   self.reason='VERIFIED_COSTS' if verified and m.capabilities_verified and healthy else 'UNVERIFIED_TERRAIN'
   counts={r.name:int(np.count_nonzero(reasons&int(r))) for r in Reason if r!=Reason.NONE}
   self.publish_status(int(np.count_nonzero(costs<253)),int(np.count_nonzero(costs==254)),int(np.count_nonzero(costs==255)),counts)
  except (ValueError,KeyError,TypeError,OverflowError) as exc:self.reject(str(exc))
 def publish_status(self,free,lethal,unknown,reasons):
  m=String();m.data=json.dumps({'reason':self.reason,'epoch':self.epoch,'paired_maps':self.count,'rejected':self.rejected,
   'permissible_cost_cells':free,'lethal_cells':lethal,'unknown_cells':unknown,'cell_reason_counts':reasons,
   'motion_enabled':False,'actuator_connected':False,'last_input_ns':self.last_stamp});self.status_pub.publish(m)
 def watchdog(self):
  clock=self.get_clock().now().nanoseconds
  if self.last_clock and clock<self.last_clock:
   self.maps.clear();self.statuses.clear();self.reject('CLOCK_REVERSED_RESTART_REQUIRED')
   # Latch until restart; old coordinate authority cannot resume after rewind.
   self.map_epoch=2**64;self.last_clock=clock;return
  self.last_clock=clock
  if self.last is not None and (time.monotonic()-self.last_progress>.5 or clock-self.last_stamp>500000000):self.reject('STALE_MAP')

def main():
 if any(os.environ.get(k)!=v for k,v in [('ROS_DOMAIN_ID','102'),('ROS_LOCALHOST_ONLY','1'),('RMW_IMPLEMENTATION','rmw_fastrtps_cpp')]):
  raise RuntimeError('Cost producer requires private domain102/localhost/FastDDS')
 from rclpy.signals import SignalHandlerOptions
 rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
 stopping=[False]
 def stop(*_):stopping[0]=True
 signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
 node=None
 try:
  node=Producer()
  while rclpy.ok() and not stopping[0]:rclpy.spin_once(node,timeout_sec=.1)
 finally:
  if node is not None:
   if rclpy.ok():node.reject('PRODUCER_ENDED')
   node.destroy_node()
  if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
