"""Forward existing compressed ROS images; keep at most the latest sample."""
import json,os,struct,sys,threading,time

# Keep ROS and Zenoh diagnostics out of the binary SSH frame stream.
wire=os.fdopen(os.dup(sys.stdout.fileno()),'wb')
os.dup2(sys.stderr.fileno(),sys.stdout.fileno())
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

ALLOWED={'/rs_rgb_img/compressed','/rs_ir_left/compressed','/front_camera/image_compressed','/rs_depth_img/compressed','/terrain_camera/overlay/compressed'}
topic=sys.argv[1] if len(sys.argv)>1 else '/rs_rgb_img/compressed'
if topic not in ALLOWED:raise SystemExit('Unsupported image topic')
rclpy.init();node=rclpy.create_node('nx_camera_fast_stream_'+str(__import__('os').getpid()))
condition=threading.Condition();latest=None;sequence=0
def receive(msg):
 global latest,sequence
 with condition:
  sequence+=1
  latest=(sequence,msg)
  condition.notify()
subscription=node.create_subscription(CompressedImage,topic,receive,qos_profile_sensor_data)
def spin():
 try:rclpy.spin(node)
 except rclpy.executors.ExternalShutdownException:pass
ros_thread=threading.Thread(target=spin,daemon=True);ros_thread.start()
try:
 while rclpy.ok():
  with condition:
   condition.wait_for(lambda:latest is not None,timeout=1)
   if latest is None:continue
   seq,msg=latest;latest=None
  info=json.dumps({'seq':seq,'stamp':msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,'topic':topic,'format':msg.format},separators=(',',':')).encode()
  data=bytes(msg.data)
  wire.write(struct.pack('!4sII',b'NXIM',len(info),len(data))+info+data)
  wire.flush()
except (BrokenPipeError,KeyboardInterrupt):
 pass
finally:
 # Avoid Python flushing the broken pipe a second time.
 try:wire.close()
 except BrokenPipeError:pass
 rclpy.try_shutdown();ros_thread.join(timeout=2);node.destroy_node()
