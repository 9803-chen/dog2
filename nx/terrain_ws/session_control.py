#!/usr/bin/env python3
"""Persistent local service clients; deliberate end never changes an existing fault."""
import json,pathlib,sys,time
import rclpy
from std_srvs.srv import Trigger

session=pathlib.Path(sys.argv[1]);rclpy.init(args=sys.argv[2:])
node=rclpy.create_node('terrain_session_control')
end=node.create_client(Trigger,'/terrain/end_preview')
save=node.create_client(Trigger,'/terrain/save_map')
try:
    while rclpy.ok() and not (session/'save_requested').exists():rclpy.spin_once(node,timeout_sec=.02)
    result={'success':False}
    for name,client in [('end',end),('save',save)]:
        if not client.service_is_ready():raise RuntimeError(name+' service unavailable')
        future=client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node,future,timeout_sec=10)
        if not future.done() or future.result() is None:raise RuntimeError(name+' service timeout')
        response=future.result();result[name]={'success':response.success,'message':response.message}
        if not response.success:raise RuntimeError(name+' rejected: '+response.message)
    result['success']=True
except KeyboardInterrupt:
    result={'success':False,'error':'interrupted'}
except Exception as e:
    result={'success':False,'error':str(e)}
finally:
    temporary=session/'save_result.json.tmp'
    temporary.write_text(json.dumps(result,indent=2))
    temporary.replace(session/'save_result.json')
    node.destroy_node()
    if rclpy.ok():rclpy.shutdown()
sys.exit(0 if result['success'] else 1)
