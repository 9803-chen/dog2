"""Bounded receiver for the operator-selected half-metre route."""
import json
import math
from pathlib import Path
import re
import select
import socket
import struct
import sys
import time
from navigation_motion_profile import MAX_FORWARD_MPS,MAX_YAW_RADPS

token = sys.argv[1]
lease_seconds=float(sys.argv[2]) if len(sys.argv)>2 else 16.
if not 1<=lease_seconds<=300:
    raise ValueError('Invalid session duration')
lifeline = [sys.stdin] if sys.argv[3:] == ['--gui-lifeline'] else []


def cancelled(timeout=0.):
    if not lifeline:
        if timeout:
            time.sleep(timeout)
        return False
    return bool(select.select(lifeline, [], [], timeout)[0])


pid = next(p for p in Path('/proc').glob('[0-9]*') if (p/'comm').read_text().strip() == 'mc_ctrl')
end=time.monotonic()+30
reported_wait = False
while True:
    if cancelled():
        sys.exit(0)
    with (pid/'fd/1').open('rb') as f:
        f.seek(0,2)
        f.seek(max(0,f.tell()-32768))
        raw=f.read()
        raw=raw.split(b'Data loaded from file:')[-1]
        states = re.findall(rb'Operating Mode:\s*([^\r\n]+)', raw)
    if states and states[-1].strip()==b'NORMAL in RL_MIX':
        break
    if time.monotonic()>end:
        raise RuntimeError('Current controller log does not report RL_MIX')
    if lifeline and not reported_wait:
        print('RECEIVER_WAIT_MODE', flush=True)
        reported_wait = True
    if cancelled(.10):
        sys.exit(0)

def packet(vx, wz):
    raw = struct.pack('<HH6fHHH2xI',0x5AA5,40,vx,0.,0.,0.,wz,0.,0,18,1,0)
    return raw[:-4]+struct.pack('<I',sum(raw[:8]))

with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as motor, socket.socket() as server, socket.socket(socket.AF_PACKET,socket.SOCK_DGRAM,socket.htons(0x0800)) as monitor:
    motor.bind(('192.168.234.1',43988))
    motor.setblocking(False)
    monitor.setblocking(False)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(('192.168.234.1',44007))
    server.listen(1)
    server.settimeout(60)
    print('RECEIVER_READY',flush=True)
    if lifeline:
        ready, _, _ = select.select([server, *lifeline], [], [], 60.)
        if sys.stdin in ready:
            sys.exit(0)
        if server not in ready:
            raise TimeoutError('No navigation connection within 60 seconds')
    conn,peer = server.accept()
    conn.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
    if peer[0] != '192.168.234.234':
        raise RuntimeError('Unexpected navigation host')
    used = False
    rows = []
    flows=[]
    reason = 'disconnected'
    try:
        with conn:
            conn.setblocking(False)
            buffer=b''
            last=time.monotonic()
            end=last+lease_seconds
            seq=-1
            feedback_at=0.
            mode=None
            motion_mode=None
            motor_status=None
            while time.monotonic()<end:
                if time.monotonic()-last>.25:
                    reason='navigation_input_expired'
                    break
                readable,_,_=select.select([conn,monitor,*lifeline],[],[],.04)
                if lifeline and sys.stdin in readable:
                    reason='desktop_cancelled'
                    break
                if monitor in readable:
                    raw,_=monitor.recvfrom(65535)
                    data=b''
                    if len(raw)>=28 and raw[0]>>4==4 and raw[9]==17 and raw[12:16]==socket.inet_aton('192.168.234.1'):
                        h=(raw[0]&15)*4
                        if len(raw)>=h+8:
                            sp,dp,size,_=struct.unpack_from('!HHHH',raw,h)
                            if (sp in (43997,43988) or dp in (43997,43988)) and len(flows)<30:
                                flows.append([sp,dp,size,len(raw),raw[h+8:h+12].hex()])
                            if dp==43988:
                                data=raw[h+8:h+size]
                    if len(data)==560 and data[:4]==struct.pack('<HH',0x5AA5,560):
                        mode=struct.unpack_from('<I',data,364)[0]
                        motion_mode=struct.unpack_from('<I',data,368)[0]
                        motor_status=struct.unpack_from('<I',data,500)[0]
                        rejected=struct.unpack_from('<I',data,504)[0]
                        feedback_at=time.monotonic()
                        if mode!=18 or rejected:
                            reason='controller_mode_or_header_rejected'
                            break
                        if motor_status:
                            reason='motor_data_check_failed'
                            break
                if conn not in readable:
                    continue
                data=conn.recv(4096)
                if not data:break
                buffer+=data
                if len(buffer)>8192:raise ValueError('Oversized request')
                while b'\n' in buffer:
                    line,buffer=buffer.split(b'\n',1)
                    cmd=json.loads(line)
                    vx,wz=cmd['vx'],cmd['wz']
                    age=(time.time_ns()-cmd['unix_ns'])*1e-9
                    if cmd['token']!=token or cmd['seq']<=seq or not -.10<=age<=.25:
                        raise ValueError('Invalid session, sequence or command age')
                    if not all(math.isfinite(v) for v in (vx,wz)) or not 0<=vx<=MAX_FORWARD_MPS or abs(wz)>MAX_YAW_RADPS:
                        raise ValueError('Command outside route limits')
                    fresh=mode==18 and time.monotonic()-feedback_at<.25
                    if (vx or wz) and not fresh:raise ValueError('Controller feedback expired')
                    motor.sendto(packet(vx,wz),('192.168.234.1',43997))
                    used=True
                    last=time.monotonic()
                    seq=cmd['seq']
                    rows.append([time.time_ns(),seq,vx,wz,mode])
                    conn.sendall((json.dumps({'seq':seq,'feedback_fresh':fresh,'mode':mode,
                        'motion_mode':motion_mode,'motor_status':motor_status})+'\n').encode())
            else:
                reason='session_time_limit'
    finally:
        if used:
            for _ in range(20):
                motor.sendto(packet(0.,0.),('192.168.234.1',43997))
                time.sleep(.05)
        print(json.dumps({'reason':reason,'commands':rows,'stop_packets':20 if used else 0,'flows':flows}),flush=True)
