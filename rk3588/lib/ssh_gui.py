#!/usr/bin/python3
"""Use VirtualGL JPEG over an SSH reverse tunnel, with the X11 path as fallback."""
import os,pathlib,re,shlex,subprocess,sys
if len(sys.argv)<2:raise SystemExit('Usage: nx-ssh-gui <remote command> [args]')
arguments=sys.argv[1:]
ssh=['ssh','-Y','-o','ExitOnForwardFailure=yes','-o','Compression=no']
if os.environ.get('NX_GUI_PROXY')=='1':os.execvp('ssh',ssh+['nx',shlex.join(arguments)])
try:
 home=pathlib.Path.home();log=home/'.local/state/nx-virtualgl/client.log';log.parent.mkdir(parents=True,exist_ok=True)
 client=home/'.local/lib/nx-virtualgl/bin/vglclient'
 result=subprocess.run([str(client),'-display',os.environ.get('DISPLAY',':0'),'-x','-detach','-l',str(log)],capture_output=True,text=True,timeout=10,check=True)
 ports=re.findall(r'^([0-9]+)$',result.stdout,re.M)
 if not ports:raise RuntimeError('VirtualGL client did not return a port')
 local_port=int(ports[-1])
 result=subprocess.run(['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=8','nx','/opt/VirtualGL/bin/nettest -findport'],capture_output=True,text=True,timeout=12,check=True)
 remote_port=int(result.stdout.strip())
 if not (1024<=local_port<=65535 and 1024<=remote_port<=65535):raise RuntimeError('Invalid tunnel port')
except (OSError,ValueError,RuntimeError,subprocess.SubprocessError) as exc:
 print('Compressed display unavailable, using the existing display path:',str(exc),file=sys.stderr)
 os.execvp('ssh',ssh+['nx',shlex.join(arguments)])
remote=['env','NX_VGL_JPEG=1','VGL_CLIENT=localhost','VGL_PORT='+str(remote_port),'__VGL_SSHTUNNEL=1',*arguments]
os.execvp('ssh',ssh+['-R',f'127.0.0.1:{remote_port}:localhost:{local_port}','nx',shlex.join(remote)])
