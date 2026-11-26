#!/usr/bin/env python3
"""Read-only independent LIO receiver; never transforms or republishes data."""
import json,time
import rclpy
from rclpy.qos import QoSProfile
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
rclpy.init();n=rclpy.create_node('terrain_raw_probe');rows={};subs=[]
def receive(key,m):
 s=rows.setdefault(key,{'count':0,'reversals':0,'last_ns':-1})
 ns=m.header.stamp.sec*1000000000+m.header.stamp.nanosec
 if ns<=s['last_ns']:s['reversals']+=1
 s.update(count=s['count']+1,last_ns=ns,wall_arrival=time.monotonic())
for key,topic,typ in [('odom','/terrain/lio/odom',Odometry),('cloud','/terrain/lio/body_cloud',PointCloud2)]:
 subs.append(n.create_subscription(typ,topic,lambda m,k=key:receive(k,m),QoSProfile(depth=20)))
def report():print(json.dumps({'wall':time.monotonic(),'clock_ns':n.get_clock().now().nanoseconds,'streams':rows}),flush=True)
n.create_timer(.5,report)
try:rclpy.spin(n)
except KeyboardInterrupt:pass
finally:
 report();n.destroy_node()
 if rclpy.ok():rclpy.shutdown()
