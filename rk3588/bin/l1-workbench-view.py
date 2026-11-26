import base64
import json
import math
import os
import struct
import subprocess
import threading
import time
from pathlib import Path
import gi
gi.require_version('Gtk','3.0')
gi.require_version('WebKit2','4.0')
from gi.repository import Gtk, GLib, WebKit2

home = Path.home()
state = home / '.local/state/l1-navigation'
window = Gtk.Window(title="L1 Workbench Live")
view = WebKit2.WebView()
view.get_settings().set_hardware_acceleration_policy(WebKit2.HardwareAccelerationPolicy.NEVER)
manager = view.get_user_content_manager()
manager.register_script_message_handler("l1")
window.set_default_size(1280,800)
window.add(view)
process = None
nav_proc = None
nav_message = ''
image = None
ready = False
log_path = None
next_log_scan = 0.
next_log_read = 0.
log_owner = None
offset = 0
latest = {}
trace = []
sent_meta = None
sent_events = {}
sent_trace = None
sent_image = None
view_update_pending = False
layout_check = os.environ.get('L1_LAYOUT_CHECK') == '1'
if layout_check:
    window.set_accept_focus(False)
    window.set_skip_taskbar_hint(True)
    window.set_opacity(0)

ros_data = {}
ros_command = 'cd /home/robot/project_code/official_repos/terrain_ws && source env.sh >/dev/null && exec /usr/bin/python3 -u -'
ros_proc = None
def start_ros():
    global ros_proc
    proc = subprocess.Popen(['ssh','-T','-o','BatchMode=yes','nx','bash -lc '+__import__('shlex').quote(ros_command)],stdin=subprocess.PIPE,stdout=subprocess.PIPE)
    ros_proc = proc
    proc.stdin.write((home/'.local/bin/l1-workbench-ros.py').read_bytes())
    proc.stdin.close()
    def read_ros():
        for line in proc.stdout:
            try:
                kind, data = json.loads(line)
                if proc is not ros_proc:
                    break
                ros_data[kind] = (time.monotonic(),data)
                if kind == 'bridge':
                    print('NX ROS subscriptions ready',flush=True)
            except (ValueError,TypeError):
                continue
    threading.Thread(target=read_ros,daemon=True).start()

def stop_ros():
    global ros_proc
    proc, ros_proc = ros_proc, None
    if proc and proc.poll() is None:
        proc.terminate()
    ros_data.clear()

def camera(topic, frame_interval=.16):
    global process, image
    if process and process.poll() is None:
        process.terminate()
    image = None
    proc = subprocess.Popen(['ssh','-T','-o','BatchMode=yes','nx','/home/robot/.local/bin/nx-camera-stream',topic],stdout=subprocess.PIPE)
    process = proc
    def read_frames():
        global image
        last_frame = 0
        with proc.stdout as stream:
            while proc is process:
                header = stream.read(12)
                if len(header) != 12:
                    break
                magic, meta, length = struct.unpack('!4sII',header)
                if magic != b'NXIM' or meta > 4096 or length > 8000000:
                    break
                stream.read(meta)
                frame = stream.read(length)
                if len(frame) == length and proc is process and frame.startswith(b'\xff\xd8'):
                    now = time.monotonic()
                    if now-last_frame >= frame_interval:
                        image = (now,base64.b64encode(frame).decode())
                        last_frame = now
        if proc.poll() is None:
            proc.terminate()
        proc.wait()
    threading.Thread(target=read_frames,daemon=True).start()

def nav_running():
    return nav_proc is not None and nav_proc.poll() is None


def goal_ready():
    pose = latest.get('pose', {})
    collision = latest.get('collision', {})
    now_ns = time.time_ns()
    return (
        nav_running() and log_owner == nav_proc.pid and 'ready' in latest
        and not any(key in latest for key in ('closed','disconnected'))
        and not pose.get('fault') and pose.get('age',99) < .5
        and abs(now_ns-pose.get('unix_ns',0)) < 1_000_000_000
        and collision.get('sources_valid',False)
        and abs(now_ns-collision.get('unix_ns',0)) < 1_000_000_000
    )


def nav_action(command, success):
    global nav_message
    if not nav_running():
        nav_message = '请先从工作台启动导航。'
        return
    try:
        nav_proc.stdin.write(json.dumps(command)+'\n')
        nav_proc.stdin.flush()
    except OSError:
        nav_message = '导航连接已中断，请重新启动。'
    else:
        nav_message = success


def action(_, result):
    global nav_proc, nav_message, process, image
    name = result.get_js_value().to_string()
    if layout_check:
        print('L1 layout action: '+name,flush=True)
        return
    if name == 'start' and not nav_running():
        try:
            nav_proc = subprocess.Popen(
                ['/usr/bin/python3',str(home/'.local/bin/nx-semantic-navigation'),'--workbench'],
                stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,
            )
        except OSError as exc:
            nav_message = f'导航启动失败：{exc}'
        else:
            nav_message = '正在启动导航，等待定位和避障就绪。'
    elif name == 'stop':
        nav_action({'action':'stop'},'已请求停止导航。')
    elif name.startswith('goal:'):
        if not goal_ready():
            nav_message = '定位或避障数据未就绪，请稍后重新选点。'
            return
        try:
            x,y,yaw = json.loads(name[5:])
            if (not all(type(v) in (int,float) and math.isfinite(v) for v in (x,y,yaw))
                    or max(abs(x),abs(y))>1000 or abs(yaw)>math.pi):
                raise ValueError
        except (ValueError,TypeError,OverflowError):
            nav_message = '目标坐标或朝向无效，请重新选点。'
            return
        nav_action({'action':'workbench_goal','x':x,'y':y,'yaw':yaw},'已提交目标，等待导航接收。')
    elif name == 'overlay':
        camera('/terrain_camera/overlay/compressed', .05)
    elif name == 'overlay-preview':
        camera('/terrain_camera/overlay/compressed', .05)
    elif name == 'raw':
        camera('/rs_rgb_img/compressed')
    elif name == 'camera-stop':
        camera_proc, process = process, None
        image = None
        if camera_proc and camera_proc.poll() is None:
            camera_proc.terminate()

def update():
    global offset, log_path, log_owner, next_log_scan, next_log_read
    global sent_meta, sent_trace, sent_image, nav_proc, nav_message, view_update_pending
    if not ready or layout_check:
        return True
    if nav_proc is not None and nav_proc.poll() is not None:
        exit_code = nav_proc.returncode
        if exit_code == 2:
            nav_message = '已有导航会话，请结束该会话后再从工作台启动。'
        elif not latest.get('error'):
            nav_message = '导航会话已结束。' if exit_code == 0 else '导航启动失败，请查看导航日志。'
        nav_proc.stdin.close()
        nav_proc.stdout.close()
        nav_proc = None
    now = time.monotonic()
    if now >= next_log_scan:
        next_log_scan = now+1.
        path = max(state.glob('desktop_*.jsonl'),default=None)
        if path != log_path:
            log_path = path
            log_owner = None
            latest.clear()
            trace.clear()
            offset = 0
            next_log_read = 0.
    path = log_path
    try:
        active = path is not None and time.time()-path.stat().st_mtime < 3
    except FileNotFoundError:
        active = False
    if active and now >= next_log_read:
        next_log_read = now+.20
        with path.open('rb') as handle:
            handle.seek(offset)
            while True:
                line = handle.readline()
                if not line.endswith(b'\n'):
                    break
                offset = handle.tell()
                try:
                    row = json.loads(line)
                    kind = row.get('event')
                    if kind == 'session':
                        latest.clear()
                        trace.clear()
                    elif kind == 'workbench_session':
                        log_owner = row.get('pid')
                    if kind in ('pose','path','goal','collision','map','map_status','state','ready','closed','disconnected','error','goal_received','result'):
                        latest[kind] = row
                    if nav_running() and log_owner == nav_proc.pid:
                        if kind == 'ready':
                            nav_message = '导航已就绪，点击「选点并执行」。'
                        elif kind == 'goal_received':
                            latest.pop('error',None)
                            nav_message = '目标已接收，正在规划。'
                        elif kind == 'result':
                            nav_message = row.get('error') or row.get('state','导航已结束。')
                        elif kind == 'error':
                            nav_message = row.get('text','导航失败，请查看日志。')
                        elif kind == 'state' and row.get('text') == '已请求归零停止':
                            nav_message = '导航已停止。'
                    if kind == 'pose':
                        point = [row['x'],row['y']]
                        if not trace or math.dist(point,trace[-1]) >= .015:
                            trace.append(point)
                except (ValueError,KeyError):
                    continue
        del trace[:-900]
    live_pose = latest.get('pose',{})
    streaming = active and 'ready' in latest and not any(k in latest for k in ('closed','disconnected')) and live_pose.get('age',99) < 1 and not live_pose.get('fault')
    if streaming and (ros_proc is None or ros_proc.poll() is not None):
        start_ros()
    elif not streaming and ros_proc is not None:
        stop_ros()
    if view_update_pending:
        return True
    current = {k:v for k,(stamp,v) in ros_data.copy().items() if k in ('selected_goal','planned_path','actual_path','markers') or now-stamp < 3}
    events = dict(latest) if active else {}
    events.update({k:current[k] for k in ('map','local_map','global_cost','local_cost','cloud','selected_goal','planned_path','actual_path','markers','stop_zone','approach_zone') if k in current})
    if 'odom' in current:
        events['pose'] = {**events.get('pose',{}),**current['odom']}
    meta = dict(
        active=active or 'odom' in current,error=latest.get('error',{}).get('text',''),
        navRunning=nav_running(),goalReady=goal_ready(),navMessage=nav_message,
    )
    patch = {k:v for k,v in events.items() if sent_events.get(k) != v}
    removed = [k for k in sent_events if k not in events]
    current_trace = trace[-500:] if active and 'actual_path' not in events else []
    payload = {}
    if meta != sent_meta:
        payload.update(meta)
        sent_meta = meta
    if patch or removed:
        payload.update(events=patch,removed=removed)
        for key in removed:
            del sent_events[key]
        sent_events.update(patch)
    if current_trace != sent_trace:
        payload['trace'] = current_trace
        sent_trace = current_trace
    script = []
    if payload:
        script.append('window.l1Update('+json.dumps(payload,separators=(',',':'))+')')
    frame = image
    if frame and now-frame[0] >= 2:
        frame = None
    stamp = frame[0] if frame else None
    if stamp != sent_image:
        sent_image = stamp
        script.append('window.l1Image('+json.dumps(frame[1] if frame else None)+')')
    if script:
        view_update_pending = True
        view.run_javascript(';'.join(script)+';true',None,update_finished)
    return True


def update_finished(widget, result, *_):
    global view_update_pending, sent_meta, sent_trace, sent_image
    view_update_pending = False
    try:
        widget.run_javascript_finish(result)
    except GLib.Error as exc:
        sent_meta = sent_trace = sent_image = None
        sent_events.clear()
        print(f'Workbench display update failed: {exc}',flush=True)

def loaded(_, event):
    global ready
    if event == WebKit2.LoadEvent.FINISHED:
        ready = True
        print('L1 live UI loaded',flush=True)
        if layout_check:
            def checked(widget, result, *_):
                try:
                    print(widget.run_javascript_finish(result).get_js_value().to_string(),flush=True)
                finally:
                    window.destroy()
            def check_layout():
                probe = """openModule(1);
                    const waiting=goalButton.disabled;
                    startButton.click();
                    window.l1Update({active:true,goalReady:true,navRunning:true,events:{pose:{x:0,y:0,yaw:0}}});
                    goalButton.click();
                    const armed=goalButton.getAttribute('aria-pressed')==='true';
                    const click={offsetX:w/2+s,offsetY:h*.54,button:0,isPrimary:true,pointerId:1,
                      stopImmediatePropagation(){}};
                    const capture=canvas.setPointerCapture;
                    canvas.setPointerCapture=()=>{};
                    armPointer(click);finishPointer(click);
                    canvas.setPointerCapture=capture;
                    stopButton.click();
                    let terrainFrames=0,navigationFrames=0;
                    const originalTerrain=paintTerrain,originalNavigation=paintNavigation;
                    const originalFrame=window.requestAnimationFrame,frames=[];
                    paintTerrain=()=>{terrainFrames++;originalTerrain();};
                    paintNavigation=()=>{navigationFrames++;originalNavigation();};
                    window.requestAnimationFrame=callback=>frames.push(callback);
                    drawQueued=false;mapDirty=false;
                    paintedPose=real.events.pose;
                    window.l1Update({events:{pose:{x:.1,y:0,yaw:0}}});
                    frames.splice(0).forEach(callback=>callback(0));
                    const poseOnly=terrainFrames===0&&navigationFrames===1;
                    window.l1Update({events:{cloud:[[1,0,0]]}});
                    frames.splice(0).forEach(callback=>callback(0));
                    const cloudRepaint=terrainFrames===1&&navigationFrames===2;
                    paintTerrain=originalTerrain;paintNavigation=originalNavigation;
                    window.requestAnimationFrame=originalFrame;
                    JSON.stringify({waiting,armed,oneShot:tool==='view',toolbar:navActions.getBoundingClientRect().width>0,
                      poseOnly,cloudRepaint,layersAligned:navigationDrawing.width===canvas.width&&navigationDrawing.height===canvas.height})"""
                view.run_javascript(probe,None,checked)
                return False
            GLib.timeout_add(500,check_layout)

def close(*_):
    if process and process.poll() is None:
        process.terminate()
    stop_ros()
    if nav_running():
        nav_proc.stdin.close()
    Gtk.main_quit()
manager.connect('script-message-received::l1',action)
view.connect('load-changed',loaded)
window.connect('destroy',close)
html_path = Path(__file__).resolve().with_name('l1-live.html') if layout_check else home/'l1-live.html'
view.load_uri(html_path.as_uri())
GLib.timeout_add(33,update)
window.show_all()
Gtk.main()
