#!/usr/bin/env python3
"""Diagnostic envelope only: verification flags are always false, never motion authority."""
import array,collections,copy,json,os
import rclpy
from rclpy.node import Node
from grid_map_msgs.msg import GridMap
from std_msgs.msg import String,Float32MultiArray
from l1_terrain_interfaces.msg import TerrainContract
if (os.environ.get('ROS_DOMAIN_ID')!='102' or os.environ.get('ROS_LOCALHOST_ONLY')!='1'
        or os.environ.get('RMW_IMPLEMENTATION')!='rmw_fastrtps_cpp'):
 raise RuntimeError('Preview contract exporter requires isolated domain102/localhost/FastDDS')
class Preview(Node):
 def __init__(self):
  super().__init__('terrain_preview_contract')
  self.maps=collections.OrderedDict();self.statuses=collections.OrderedDict()
  self.pub=self.create_publisher(TerrainContract,'/terrain/nav_contract_preview',1)
  self.create_subscription(GridMap,'/terrain/local_map',self.grid,1)
  self.create_subscription(String,'/terrain/mapping_status',self.status,5)
 def grid(self,m):
  stamp=m.header.stamp.sec*1000000000+m.header.stamp.nanosec
  if stamp<=0 or not m.data or len(m.data[0].data)>1000000:return
  self.maps[stamp]=m
  while len(self.maps)>4:self.maps.popitem(last=False)
  self.publish(stamp)
 def status(self,m):
  try:s=json.loads(m.data);stamp=int(s['last_input_ns'])
  except (ValueError,KeyError,TypeError):return
  self.statuses[stamp]=s
  while len(self.statuses)>4:self.statuses.popitem(last=False)
  self.publish(stamp)
 def publish(self,stamp):
  if stamp not in self.maps or stamp not in self.statuses:return
  g=self.maps.pop(stamp);s=self.statuses.pop(stamp)
  if s.get('frame')!=g.header.frame_id:return
  epoch=int(s['epoch'])
  if not 0<=epoch<2**64:return
  msg=TerrainContract();msg.header=copy.deepcopy(g.header);msg.epoch=epoch
  msg.geometry_verified=False;msg.capabilities_verified=False
  msg.source_healthy=s.get('state')=='PREVIEW_ONLY'
  msg.grid.header=copy.deepcopy(g.header);msg.grid.info=copy.deepcopy(g.info)
  msg.grid.layers=['nav_cost'];msg.grid.basic_layers=['nav_cost']
  msg.grid.outer_start_index=g.outer_start_index;msg.grid.inner_start_index=g.inner_start_index
  data=Float32MultiArray();data.layout=copy.deepcopy(g.data[0].layout)
  data.data=array.array('f',[float('nan')])*len(g.data[0].data);msg.grid.data=[data]
  self.pub.publish(msg)
def main():
 rclpy.init();n=Preview()
 try:rclpy.spin(n)
 except KeyboardInterrupt:pass
 finally:
  n.destroy_node()
  if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
