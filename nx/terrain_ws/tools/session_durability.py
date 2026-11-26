"""Atomic metadata and an explicit Linux filesystem barrier before completion."""
import hashlib,json,os,pathlib,subprocess,time

def atomic_write(path,data):
 p=pathlib.Path(path);tmp=p.with_name('.'+p.name+'.tmp-'+str(os.getpid()))
 try:
  with tmp.open('wb') as f:f.write(data);f.flush();os.fsync(f.fileno())
  os.replace(tmp,p)
  if os.name=='posix':
   fd=os.open(p.parent,os.O_DIRECTORY)
   try:os.fsync(fd)
   finally:os.close(fd)
 finally:
  if tmp.exists():tmp.unlink()
 return hashlib.sha256(data).hexdigest()

def write_json(path,data):return atomic_write(path,json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False).encode('utf-8'))
def write_text(path,text):return atomic_write(path,text.encode('utf-8'))

def filesystem_barrier(path):
 subprocess.run(['sync','-f',str(path)],check=True,stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=120)

def finalize_session(session,result,barrier=filesystem_barrier):
 p=pathlib.Path(session);exit_hash=write_json(p/'exit.json',result)
 try:barrier(p)
 except Exception as exc:
  result['error']=result.get('error') or 'Session filesystem sync not confirmed: '+str(exc)
  write_json(p/'exit.json',result);return False
 write_json(p/'durability.json',{'filesystem_sync_completed':True,'exit_sha256':exit_hash,
  'operation_success':result.get('error') is None,'directory_metadata_fsynced':os.name=='posix','completed_unix_ns':time.time_ns(),
  'scope':'OS filesystem barrier completed; not a claim about hardware failure immunity'})
 return result.get('error') is None
