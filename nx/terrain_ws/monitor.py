#!/usr/bin/env python3
"""Read-only runtime evidence, including exact-stamp pairing and TF source ownership."""
import argparse, collections, json, math, os, pathlib, signal, statistics, time
import rclpy
import numpy as np
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from grid_map_msgs.msg import GridMap
from tf2_msgs.msg import TFMessage

p=argparse.ArgumentParser();p.add_argument('output');p.add_argument('--seconds',type=float,default=40)
a,rosargs=p.parse_known_args()
rclpy.init(args=rosargs);n=rclpy.create_node('terrain_evidence_observer')
rows={};subs=[];paired={'odom':set(),'points':set()};edges={};statuses={};last_map={};edge_gids={}
def stamp(h):return h.stamp.sec*1000000000+h.stamp.nanosec
def receive(topic,m):
    now=time.monotonic();row=rows.setdefault(topic,{'arrivals':collections.deque(maxlen=3000),'messages':0,'latency_ms':collections.deque(maxlen=3000)})
    row['messages']+=1;row['arrivals'].append(now)
    if hasattr(m,'header'):
        row['frame']=m.header.frame_id
        if stamp(m.header)>0:
            row['latency_ms'].append((n.get_clock().now().nanoseconds-stamp(m.header))/1e6)
    if isinstance(m,PointCloud2):
        row['points']=m.width*m.height
        if topic=='/terrain/points_odom':paired['points'].add(stamp(m.header))
    if isinstance(m,Odometry):
        paired['odom'].add(stamp(m.header));q=m.pose.pose.orientation
        row['last_pose']=[m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z,q.x,q.y,q.z,q.w]
    if isinstance(m,String):
        try:statuses[topic]=json.loads(m.data)
        except ValueError:statuses[topic]=m.data
    if isinstance(m,GridMap):
        last_map.update(frame=m.header.frame_id,layers=m.layers,resolution=m.info.resolution,length=[m.info.length_x,m.info.length_y],basic_layers=m.basic_layers)
        for layer,data in zip(m.layers,m.data):
            values=np.asarray(data.data,dtype=np.float32);finite=values[np.isfinite(values)]
            last_map[layer]=dict(total=int(values.size),finite=int(finite.size),minimum=float(finite.min()) if finite.size else None,maximum=float(finite.max()) if finite.size else None)
    if isinstance(m,TFMessage):
        for t in m.transforms:edges.setdefault(t.header.frame_id+' -> '+t.child_frame_id,set()).add(topic)
for topic,typ in [('/terrain/odom',Odometry),('/terrain/points_odom',PointCloud2),('/terrain/elevation_points',PointCloud2),('/terrain/obstacle_points',PointCloud2),('/terrain/lower_surface_points',PointCloud2),('/terrain/ground_candidate_points',PointCloud2),('/terrain/spatial_obstacle_points',PointCloud2),('/terrain/unclassified_points',PointCloud2),('/terrain/local_map',GridMap),('/terrain/state_status',String),('/terrain/mapping_status',String),('/tf',TFMessage),('/tf_static',TFMessage)]:
    qos=qos_profile_sensor_data
    if topic=='/terrain/local_map':qos=QoSProfile(depth=1)
    if topic=='/tf_static':qos=QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    cb=lambda msg,t=topic:receive(t,msg)
    subs.append(n.create_subscription(typ,topic,cb,qos))
started=time.monotonic()
while time.monotonic()-started<a.seconds:rclpy.spin_once(n,timeout_sec=.1)
result={'actuator_connected':False,'duration_wall_s':time.monotonic()-started,'statuses':statuses,'map':last_map,'topics':{}}
for topic,row in rows.items():
    ts=list(row.pop('arrivals'));ls=sorted(row.pop('latency_ms'))
    row['arrival_hz']=(len(ts)-1)/(ts[-1]-ts[0]) if len(ts)>1 else None
    row['latency_ms']={k:ls[min(len(ls)-1,int((len(ls)-1)*v))] if ls else None for k,v in [('p50',.5),('p95',.95),('p99',.99),('max',1)]}
    result['topics'][topic]=row
result['exact_stamp_pairs']=len(paired['odom'] & paired['points'])
result['tf_edges']={k:sorted(v) for k,v in edges.items()}
result['tf_edge_gid_audit']='Use separate native rclcpp audit; Humble rclpy callback has no MessageInfo'
result['publishers']={t:[{'node':x.node_namespace+x.node_name,'gid':list(x.endpoint_gid)} for x in n.get_publishers_info_by_topic(t)] for t in ['/tf','/tf_static','/terrain/local_map','/cmd_vel','/highlevel_cmd']}
result['nodes']=n.get_node_names_and_namespaces()
pathlib.Path(a.output).write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))
n.destroy_node();rclpy.shutdown()
