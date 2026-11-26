#!/usr/bin/env python3
"""Independent reliable IMU witness and post-close bag coverage check."""
import argparse,json,os,pathlib,signal,sqlite3,time
from session_durability import write_json

def compare_headers(observed,recorded):
 if not observed or not recorded:raise ValueError('Missing IMU evidence')
 for a in (observed,recorded):
  if any(isinstance(x,bool) or not isinstance(x,int) or x<=0 for x in a):raise ValueError('Invalid timestamp')
  if any(b<=a for a,b in zip(a,a[1:])):raise ValueError('IMU timestamps duplicate or reverse')
 lo=max(observed[0],recorded[0]);hi=min(observed[-1],recorded[-1]);w=[x for x in observed if lo<=x<=hi];r=[x for x in recorded if lo<=x<=hi]
 if hi-lo<3000000000 or len(w)<100:raise ValueError('Insufficient witness overlap')
 missing=sorted(set(w)-set(r));wg=max((b-a for a,b in zip(w,w[1:])),default=0)*1e-9;rg=max((b-a for a,b in zip(r,r[1:])),default=0)*1e-9
 return {'passed':not missing and wg<=.2 and rg<=.2,'scope':'complete within independent observer overlap, not proof of all physical source samples',
  'overlap_ns':[lo,hi],'overlap_seconds':(hi-lo)*1e-9,'observed_overlap_messages':len(w),'recorded_overlap_messages':len(r),
  'missing_observed_messages':len(missing),'first_missing_ns':missing[:10],'witness_max_gap_s':wg,'recorded_max_gap_s':rg,'gap_limit_s':.2}

def check_bag(bag,witness):
 from rclpy.serialization import deserialize_message
 from sensor_msgs.msg import Imu
 saved=json.loads(pathlib.Path(witness).read_text());observed=saved['header_ns'];records=[]
 for db in sorted(pathlib.Path(bag).glob('*.db3')):
  with sqlite3.connect(db.resolve().as_uri()+'?mode=ro',uri=True) as c:
   row=c.execute("SELECT id FROM topics WHERE name='/front_lidar/imu'").fetchone()
   if row:
    for data, in c.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp',(row[0],)):
     m=deserialize_message(data,Imu);records.append(m.header.stamp.sec*1000000000+m.header.stamp.nanosec)
 result=compare_headers(observed,records);result.update(witness_kind=saved['kind'],bag=str(bag),total_recorded_imu=len(records),total_observed_imu=len(observed),motion_enabled=False)
 return result

def observe(out,stopfile):
 import rclpy
 from rclpy.signals import SignalHandlerOptions
 from rclpy.qos import QoSProfile,ReliabilityPolicy
 from sensor_msgs.msg import Imu
 if any(os.environ.get(k)!=v for k,v in [('ROS_DOMAIN_ID','102'),('ROS_LOCALHOST_ONLY','1'),('RMW_IMPLEMENTATION','rmw_fastrtps_cpp')]):raise RuntimeError('Private witness only')
 rclpy.init(signal_handler_options=SignalHandlerOptions.NO);n=rclpy.create_node('terrain_recording_imu_witness',enable_rosout=False,start_parameter_services=False);headers=[];running=[True]
 def receive(m):
  if len(headers)>=2000000:raise RuntimeError('IMU audit capacity exceeded; split the session')
  headers.append(m.header.stamp.sec*1000000000+m.header.stamp.nanosec)
 sub=n.create_subscription(Imu,'/front_lidar/imu',receive,QoSProfile(depth=1000,reliability=ReliabilityPolicy.RELIABLE))
 def stop(*_):running[0]=False
 for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,stop)
 try:
  while rclpy.ok() and running[0] and not pathlib.Path(stopfile).exists():rclpy.spin_once(n,timeout_sec=.05)
 finally:
  write_json(out,{'kind':'independent private reliable IMU observer','header_ns':headers});n.destroy_node()
  if rclpy.ok():rclpy.shutdown()

def main():
 ap=argparse.ArgumentParser();ap.add_argument('mode',choices=['observe','check']);ap.add_argument('--out',type=pathlib.Path,required=True);ap.add_argument('--stop-file');ap.add_argument('--bag',type=pathlib.Path);ap.add_argument('--witness',type=pathlib.Path);a=ap.parse_args()
 if a.mode=='observe':return observe(a.out,a.stop_file)
 try:r=check_bag(a.bag,a.witness)
 except (ValueError,KeyError,FileNotFoundError,sqlite3.DatabaseError) as e:r={'passed':False,'error':str(e),'motion_enabled':False}
 write_json(a.out,r);print(json.dumps(r));raise SystemExit(0 if r['passed'] else 1)

if __name__=='__main__':main()
