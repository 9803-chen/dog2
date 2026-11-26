#!/usr/bin/env python3
"""Isolated P1/P2 preview sessions. No chassis SDK or command publisher."""
import argparse, ctypes, datetime, fcntl, json, os, pathlib, shlex, math
import signal, subprocess, sys, tempfile, time
from preview_preflight import readonly_tf_listener

W = pathlib.Path(__file__).resolve().parent
BASE = W.parent / 'indoor_ws'
sys.path.insert(0,str(W/'tools'))
from session_durability import write_json,write_text,finalize_session

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode', choices=['live', 'replay', 'rs-preview'])
    p.add_argument('--bag', type=pathlib.Path)
    p.add_argument('--seconds', type=float, default=0)
    p.add_argument('--record', action='store_true')
    p.add_argument('--terrain-publish-hz',type=float,default=5.0)
    p.add_argument('--diagnostic', action='store_true')
    p.add_argument('--calibration-capture',action='store_true')
    p.add_argument('--ground-workbench',action='store_true')
    p.add_argument('--calibration-file', default='/ota/calibration_results.yaml')
    a = p.parse_args()
    if not math.isfinite(a.terrain_publish_hz) or a.terrain_publish_hz<=0:p.error('Terrain publication frequency must be positive')
    if a.calibration_capture and a.mode!='live':p.error('Reference capture requires live preview')
    if a.ground_workbench and not a.calibration_capture:p.error('Ground workbench requires current-session reference capture')
    if 'Orin NX' not in pathlib.Path('/proc/device-tree/model').read_text():
        p.error('Run the core pipeline on NX')
    if a.mode == 'replay' and (not a.bag or not (a.bag / 'metadata.yaml').is_file()):
        p.error('--bag must be an existing rosbag2 directory')
    if a.mode!='rs-preview' and not pathlib.Path(a.calibration_file).is_file():
        p.error('Actual calibration is required')
    locks=[]
    for file in [BASE / 'session.lock', W / 'session.lock']:
        f=file.open('a+'); fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB); locks.append(f)
    session=W/'sessions'/datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    session.mkdir(parents=True)
    write_text(W/('current_rs_preview.txt' if a.mode=='rs-preview' else 'current_session.txt'),str(session))
    config=dict(mode=a.mode, domain=102, actuator_connected=False,
                status='PREVIEW_ONLY', use_sim_time=a.mode=='replay',
                bag=str(a.bag) if a.bag else None, calibration_file=a.calibration_file if a.mode!='rs-preview' else None,calibration_capture=a.calibration_capture,ground_workbench=a.ground_workbench)
    write_json(session/'session.json',config)
    write_text(session/'manager.pid',str(os.getpid()))
    import hashlib
    source_paths=[v for v in (W/'src').rglob('*') if v.is_file() and '__pycache__' not in v.parts and v.suffix in ('.py','.cpp','.hpp','.yaml','.xml','.rviz','.txt')]
    source_paths += [W/v for v in ['run.py','env.sh','session_control.py','monitor.py','preview_preflight.py','record_qos.yaml','replay_qos.yaml','tools/recording_audit.py','tools/session_durability.py']]
    if a.ground_workbench:source_paths += [W/'tools'/v for v in ['ground_workbench_status.py','ground_workbench_math.py','footprint_audit_math.py']]
    fingerprints={str(v.relative_to(W)):hashlib.sha256(v.read_bytes()).hexdigest() for v in source_paths}
    for name,path in [('compiled_elevation_mapper',W/'install/l1_elevation_mapping/lib/l1_elevation_mapping/elevation_mapper'),('compiled_fastlio',BASE/'install/fast_lio/lib/fast_lio/fastlio_mapping')]:
        fingerprints[name]=hashlib.sha256(path.read_bytes()).hexdigest()
    write_json(session/'source_manifest.json',{'sha256':fingerprints,'calibration_sha256':hashlib.sha256(pathlib.Path(a.calibration_file).read_bytes()).hexdigest() if a.mode!='rs-preview' else None,'actuator_connected':False})
    workers=[]; logs=[]; stopping=False; fault=None; ended=False; int_signaled=set()
    def stop(sig,frame):
        nonlocal stopping
        stopping=True
    for sig in [signal.SIGINT, signal.SIGTERM, signal.SIGHUP]: signal.signal(sig,stop)
    def command(args, factory=False):
        setup='set -e; source '+shlex.quote(str(W/'env.sh'))+'; '
        if factory: setup+='export ROS_DOMAIN_ID=24 RMW_IMPLEMENTATION=rmw_zenoh_cpp; unset ROS_LOCALHOST_ONLY; '
        return ['bash','--noprofile','--norc','-c',setup+'exec '+shlex.join([str(v) for v in args])]
    def start(name,args,factory=False):
        log=(session/(name+'.log')).open('w'); logs.append(log)
        def death(): ctypes.CDLL(None).prctl(1,signal.SIGTERM)
        child=subprocess.Popen(command(args,factory), stdin=subprocess.DEVNULL,
                               stdout=log,stderr=subprocess.STDOUT,start_new_session=True,preexec_fn=death)
        workers.append((name,child))
        write_json(session/'worker_groups.json',[c.pid for _,c in workers])
        return child
    def tool(args,timeout=20):
        return subprocess.run(command(args),stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT,text=True,timeout=timeout)
    def signal_worker(name,sig):
        if sig==signal.SIGINT:
            if name in int_signaled:return
            int_signaled.add(name)
        for n,c in workers:
            if n==name:
                if name=='record_audit' and c.poll() is not None:continue
                try:
                    # ros2 launch forwards shutdown to its children itself.
                    if sig==signal.SIGINT and name=='algorithm':c.send_signal(sig)
                    else:os.killpg(c.pid,sig)
                except ProcessLookupError: pass
    print('SESSION='+str(session),flush=True)
    print('PREVIEW_ONLY domain102; chassis disconnected; keep robot stationary during initialization.',flush=True)
    with tempfile.TemporaryDirectory(prefix='l1-terrain-') as td:
        watch=subprocess.Popen([sys.executable,str(BASE/'watchdog.py'),str(os.getpid()),str(session/'worker_groups.json')],start_new_session=True)
        try:
            check=tool(['ros2','node','list','--no-daemon'],timeout=12)
            (session/'preflight-nodes.txt').write_text(check.stdout)
            discovered=[s.strip() for s in check.stdout.splitlines() if s.strip()]
            rviz_names=('/rviz','/rviz2','/ground_reference_rviz','/reference_surface_rviz','/reference_growth_rviz','/rs_native_preview_rviz')
            rviz_present=any(s in rviz_names for s in discovered);unexpected=[]
            for name in discovered:
                if name in rviz_names:continue
                if name.startswith('/transform_listener_impl_'):
                    info=tool(['ros2','node','info',name],timeout=12)
                    with (session/'preflight-listeners.txt').open('a') as f:f.write(info.stdout+'\n')
                    if info.returncode==0 and readonly_tf_listener(name,info.stdout,rviz_present):continue
                unexpected.append(name)
            if check.returncode or unexpected:raise RuntimeError('Domain102 is busy or discovery failed; inspect preflight-nodes.txt')
            if a.mode=='live':
                socket=td+'/s'
                start('sink',[str(W/'install/l1_terrain_bringup/lib/l1_terrain_bringup/sensor_sink.py'),'--ros-args','-p','socket:='+socket,'-p','stop_file:='+td+'/stopping'])
                start('source',[str(BASE/'install/l1_indoor_bringup/lib/l1_indoor_bringup/sensor_source'),'--ros-args','-p','mode:=fastlio','-p','socket:='+socket],True)
            if a.mode=='rs-preview':
                rs=str(W/'install/l1_terrain_bringup/lib/l1_terrain_bringup/rs_cloud_preview.py')
                args=['--socket',td+'/rs','--stop-file',td+'/stopping','--session',str(session)]
                start('sink',[rs,'sink']+args);start('source',[rs,'source']+args,True)
            else:
                start('algorithm',['ros2','launch','l1_terrain_bringup','pipeline.launch.py',
                 'use_sim_time:='+str(a.mode=='replay').lower(), 'calibration_file:='+a.calibration_file,
                 'terrain_publish_hz:='+str(a.terrain_publish_hz),
                 'map_file:='+str(session/'lio_map.pcd'), 'save_path:='+str(session/'terrain_snapshot'),
                 'require_reference_seed:='+str(a.calibration_capture).lower(),'reference_session_id:='+session.name])
            # The current-session token binds the seed to this LIO origin.
                start('control',[sys.executable,str(W/'session_control.py'),str(session),
                    '--ros-args','-p','use_sim_time:='+str(a.mode=='replay').lower()])
            if a.calibration_capture:
                start('reference_capture',[str(W/'install/l1_terrain_bringup/lib/l1_terrain_bringup/reference_capture.py'),'--ros-args','-p','session:='+str(session)])
                start('reference_preview',[str(W/'install/l1_terrain_bringup/lib/l1_terrain_bringup/reference_preview.py'),'--ros-args','-p','session:='+str(session)])
                if a.ground_workbench:start('ground_status',[sys.executable,str(W/'tools/ground_workbench_status.py'),str(session)])
            if a.record:
                if a.mode=='rs-preview':start('record',['ros2','bag','record','--storage-preset-profile','resilient','-o',str(session/'raw_private'),'/terrain/rs/raw_points','/terrain/rs/status'])
                else:start('record',['ros2','bag','record','--storage-preset-profile','resilient','--qos-profile-overrides-path',str(W/'record_qos.yaml'),'-o',str(session/'raw_private'),
                     '/front_lidar','/front_lidar/imu','/terrain/odom','/terrain/state_status','/terrain/mapping_status','/terrain/cost_status','/terrain/nav_contract','/tf','/tf_static']+
                     (['/clicked_point','/terrain/calibration/status','/terrain/reference/status','/terrain/reference/seed','/terrain/reference/near_plane','/terrain/reference/raised','/terrain/reference/unclassified'] if a.calibration_capture else [])+
                     (['/terrain/workbench/status'] if a.ground_workbench else []))
                if a.mode!='rs-preview':start('record_audit',[sys.executable,str(W/'tools/recording_audit.py'),'observe','--out',str(session/'imu_witness.json'),'--stop-file',td+'/stopping'])
            if a.mode=='replay':
                if a.diagnostic:
                    start('raw_probe',[sys.executable,str(W/'raw_probe.py'),'--ros-args','-p','use_sim_time:=true'])
                time.sleep(2)
                start('play',['ros2','bag','play',str(a.bag.resolve()),'--clock','100','--delay','2',
                    '--qos-profile-overrides-path',str(W/'replay_qos.yaml'),'--topics','/front_lidar','/front_lidar/imu'])
            began=time.monotonic()
            capture_id=None
            while not stopping and (not a.seconds or time.monotonic()-began<a.seconds):
                status_file=session/'calibration_status.json'
                if a.calibration_capture and status_file.exists():
                    status=json.loads(status_file.read_text())
                    if status.get('id')!=capture_id:
                        capture_id=status['id'];print('REFERENCE_PATCH='+json.dumps(status,ensure_ascii=False),flush=True)
                for name,c in workers:
                    if c.poll() is not None:
                        if name=='play' and c.returncode==0: ended=True; stopping=True; break
                        raise RuntimeError('Worker exited: '+name+' code='+str(c.returncode))
                time.sleep(.2)
            if a.mode!='rs-preview':
                # Save with sensing still live; paused replay cannot fabricate fresh data.
                (session/'save_requested').touch()
                deadline=time.monotonic()+20
                while time.monotonic()<deadline and not (session/'save_result.json').exists():time.sleep(.02)
                saved=json.loads((session/'save_result.json').read_text()) if (session/'save_result.json').exists() else {}
                if not saved.get('success'): raise RuntimeError('Terrain save not confirmed: '+str(saved))
                for name,child in workers:
                    if name=='control' and child.wait(timeout=5)!=0:raise RuntimeError('Save client failed during shutdown')
                print('SAVED_TERRAIN='+str(session/'terrain_snapshot'),flush=True)
        except BaseException as exc:
            fault=str(exc); print('ERROR: '+fault,flush=True)
        finally:
            pathlib.Path(td,'stopping').touch()
            # The direct Python audit child exits on this file. Let it finish
            # writing before a redundant SIGINT can hit interpreter teardown.
            for name,c in workers:
                if name=='record_audit':
                    try:c.wait(timeout=3)
                    except subprocess.TimeoutExpired:pass
            # Source first, exactly as the proven old receiver shutdown contract requires.
            for name in ['source','play']:
                signal_worker(name,signal.SIGINT)
                for n,c in workers:
                    if n==name:
                        try:c.wait(timeout=5)
                        except subprocess.TimeoutExpired:pass
            for name,c in reversed(workers): signal_worker(name,signal.SIGINT)
            deadline=time.monotonic()+10
            while time.monotonic()<deadline and any(c.poll() is None for _,c in workers):time.sleep(.1)
            for sig in [signal.SIGTERM,signal.SIGKILL]:
                for name,c in reversed(workers): signal_worker(name,sig)
                time.sleep(.5)
            for _,c in workers:
                try:c.wait(timeout=2)
                except subprocess.TimeoutExpired:pass
            for log in logs:log.close()
            bad=[n+':'+str(c.returncode) for n,c in workers if c.returncode!=0]
            import re
            core_nonzero=re.findall(r'process has died .*?exit code (-?\d+)',(session/'algorithm.log').read_text() if (session/'algorithm.log').exists() else '')
            if core_nonzero:bad.append('core_nodes:'+','.join(core_nonzero))
            if bad and fault is None: fault='Worker shutdown failed: '+','.join(bad)
            recording_verified=None
            if a.record and a.mode!='rs-preview':
                try:
                    checked=tool([sys.executable,str(W/'tools/recording_audit.py'),'check','--out',str(session/'recording_integrity.json'),
                        '--bag',str(session/'raw_private'),'--witness',str(session/'imu_witness.json')],timeout=60)
                    (session/'recording_audit_check.log').write_text(checked.stdout)
                    recording_verified=checked.returncode==0
                    if not recording_verified and fault is None:fault='IMU recording integrity not confirmed; inspect recording_integrity.json'
                except Exception as exc:
                    recording_verified=False
                    if fault is None:fault='IMU recording audit failed: '+str(exc)
            if a.mode=='rs-preview' and fault is None:
                status=json.loads((session/'rs_status.json').read_text()) if (session/'rs_status.json').exists() else {}
                if status.get('accepted_clouds',0)==0 or (a.record and not (session/'raw_private/metadata.yaml').is_file()):fault='Raw RS recording not confirmed'
                else:
                    (session/'save_result.json').write_text(json.dumps({'success':True,'raw_private':str(session/'raw_private') if a.record else None,'actuator_connected':False},indent=2))
                    print('SAVED_RS_PREVIEW='+str(session),flush=True)
            result=dict(error=fault,actuator_connected=False,replay_ended=ended,core_nonzero_exit_codes=core_nonzero,recording_integrity_verified=recording_verified,
                        workers=[dict(name=n,pid=c.pid,exit=c.returncode) for n,c in workers])
            finalize_session(session,result)
            fault=result['error']
            if fault:write_text(session/'FAILED.txt',fault)
            else:print('DURABLE_SESSION='+str(session),flush=True)
            watch.terminate();watch.wait(timeout=3)
    return 1 if fault else 0

if __name__=='__main__': sys.exit(main())
