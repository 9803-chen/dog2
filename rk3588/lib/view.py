#!/usr/bin/python3
"""Local GTK viewer for the existing encrypted compressed image stream."""
import argparse,collections,json,os,pathlib,shlex,signal,struct,subprocess,sys,threading,time
import gi
gi.require_version('Gtk','3.0');gi.require_version('Gdk','3.0')
from gi.repository import Gtk,Gdk,GdkPixbuf,GLib

TOPICS=[('D435 彩色','/rs_rgb_img/compressed'),('D435 左红外','/rs_ir_left/compressed'),('前置彩色','/front_camera/image_compressed'),('D435 分割叠图','/terrain_camera/overlay/compressed')]
class Viewer(Gtk.Window):
 def __init__(self,initial=0):
  super().__init__(title='机器狗相机 · 流畅预览')
  semantic = TOPICS[initial][1] == '/terrain_camera/overlay/compressed'
  self.topics=[TOPICS[0], TOPICS[initial]] if semantic else TOPICS
  if semantic: self.set_title('D435 彩色 · 实时分割')
  self.set_default_size(*( (760,500) if semantic else (1000,700) ));self.proc=None;self.generation=0;self.lock=threading.Lock();self.pending=None;self.queued=False;self.pixbuf=None;self.frames=collections.deque();self.last=0;self.count=0;self.errors=0
  self.metrics={'started':time.time(),'display_times':[],'source_sequences':[],'image_sizes':[]}
  box=Gtk.Box(orientation=Gtk.Orientation.VERTICAL,spacing=8);box.set_border_width(10);self.add(box)
  toolbar=Gtk.Box(spacing=12);box.pack_start(toolbar,False,False,0)
  self.combo=Gtk.ComboBoxText()
  for label,_ in self.topics:self.combo.append_text(label)
  self.combo.set_active(1 if semantic else initial);toolbar.pack_start(self.combo,False,False,0)
  self.status=Gtk.Label(label='正在连接…');self.status.set_xalign(0);toolbar.pack_start(self.status,True,True,0)
  self.area=Gtk.DrawingArea();self.area.set_hexpand(True);self.area.set_vexpand(True);self.area.connect('draw',self.draw);box.pack_start(self.area,True,True,0)
  self.note=Gtk.Label(label='显示当前相机数据；帧率由相机发布频率决定。');self.note.set_xalign(0);box.pack_start(self.note,False,False,0)
  self.combo.connect('changed',lambda *_:self.start());self.connect('destroy',self.close)
  GLib.timeout_add(1000,self.tick);self.show_all();self.start()
 def start(self):
  self.generation+=1;gen=self.generation
  if self.proc and self.proc.poll() is None:self.proc.terminate()
  with self.lock:self.pending=None
  self.frames.clear();self.last=0;self.pixbuf=None;self.status.set_text('正在连接…');self.area.queue_draw()
  topic=self.topics[self.combo.get_active()][1]
  if topic == '/terrain_camera/overlay/compressed':
   self.note.set_text('绿色：草地　橙色：碎石　下拉菜单可切换 D435 彩色原图。')
  else:
   self.note.set_text('显示当前相机数据；帧率由相机发布频率决定。')
  command=shlex.join(['/home/robot/.local/bin/nx-camera-stream',topic])
  self.proc=subprocess.Popen(['ssh','-T','-o','BatchMode=yes','-o','Compression=no','-o','ServerAliveInterval=5','-o','ServerAliveCountMax=2','nx',command],stdout=subprocess.PIPE,stderr=subprocess.PIPE)
  proc=self.proc
  threading.Thread(target=self.read,args=(proc,gen),daemon=True).start()
  threading.Thread(target=self.read_errors,args=(proc,gen),daemon=True).start()
 def read_errors(self,proc,gen):
  for line in proc.stderr:
   print(line.decode(errors='replace').rstrip(),file=sys.stderr,flush=True)
 def exact(self,stream,n):
  parts=[]
  while n:
   data=stream.read(n)
   if not data:raise EOFError()
   parts.append(data);n-=len(data)
  return b''.join(parts)
 def read(self,proc,gen):
  try:
   while gen==self.generation:
    magic,meta_len,data_len=struct.unpack('!4sII',self.exact(proc.stdout,12))
    if magic!=b'NXIM' or meta_len>4096 or data_len>32*1024*1024:raise ValueError('Invalid image stream')
    meta=json.loads(self.exact(proc.stdout,meta_len));data=self.exact(proc.stdout,data_len)
    with self.lock:
     if gen!=self.generation:return
     self.pending=(gen,meta,data)
     if not self.queued:self.queued=True;GLib.idle_add(self.paint)
  except (EOFError,OSError,ValueError) as exc:
   print('Image stream ended:',str(exc),file=sys.stderr,flush=True)
  finally:
   if proc.poll() is None:proc.terminate()
   proc.wait()
 def paint(self):
  with self.lock:sample=self.pending;self.pending=None;self.queued=False
  if not sample or sample[0]!=self.generation:return False
  _,meta,data=sample
  try:
   loader=GdkPixbuf.PixbufLoader();loader.write(data);loader.close();self.pixbuf=loader.get_pixbuf()
  except GLib.Error as exc:
   self.errors+=1;print('Image decode error:',str(exc),file=sys.stderr,flush=True);return False
  now=time.monotonic();self.last=now;self.frames.append(now);self.count+=1
  if os.environ.get('NX_CAMERA_METRICS'):
   self.metrics['display_times'].append(now);self.metrics['source_sequences'].append(meta['seq'])
  size=[self.pixbuf.get_width(),self.pixbuf.get_height()]
  if size not in self.metrics['image_sizes']:self.metrics['image_sizes'].append(size)
  if self.count == 1:print(f'First live frame: {size[0]} x {size[1]}',flush=True)
  self.area.queue_draw();return False
 def draw(self,widget,cr):
  cr.set_source_rgb(.07,.08,.10);cr.paint()
  if self.pixbuf:
   w,h=widget.get_allocated_width(),widget.get_allocated_height();pw,ph=self.pixbuf.get_width(),self.pixbuf.get_height();scale=min(w/pw,h/ph)
   cr.translate((w-pw*scale)/2,(h-ph*scale)/2);cr.scale(scale,scale);Gdk.cairo_set_source_pixbuf(cr,self.pixbuf,0,0);cr.paint()
  return False
 def tick(self):
  now=time.monotonic()
  while self.frames and now-self.frames[0]>3:self.frames.popleft()
  if not self.last:self.status.set_text('等待相机数据…' if self.proc.poll() is None else '连接已中断，请重新选择相机')
  elif now-self.last>2:self.status.set_text('画面已停更，请检查相机连接')
  else:
   fps=(len(self.frames)-1)/(self.frames[-1]-self.frames[0]) if len(self.frames)>1 else 0
   self.status.set_text(f'{self.pixbuf.get_width()} × {self.pixbuf.get_height()}  ·  {fps:.1f} 帧/秒')
  self.save_metrics();return True
 def save_metrics(self):
  output=os.environ.get('NX_CAMERA_METRICS')
  if output:
   self.metrics.update(displayed=self.count,decode_errors=self.errors)
   path=pathlib.Path(output);tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(self.metrics));tmp.replace(path)
 def close(self,*_):
  self.generation+=1
  if self.proc and self.proc.poll() is None:self.proc.terminate()
  self.save_metrics();Gtk.main_quit()

if __name__=='__main__':
 parser=argparse.ArgumentParser();parser.add_argument('--topic',choices=[topic for _,topic in TOPICS],default=TOPICS[0][1]);args=parser.parse_args()
 viewer=Viewer([topic for _,topic in TOPICS].index(args.topic))
 GLib.unix_signal_add(GLib.PRIORITY_DEFAULT,signal.SIGTERM,lambda:(viewer.close(),False)[1])
 Gtk.main()
