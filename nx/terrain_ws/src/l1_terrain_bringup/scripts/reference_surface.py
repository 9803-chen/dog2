"""Bounded static reference diagnostics; never a traversability classifier."""
import numpy as np

class ReferenceSurface:
 def __init__(self):
  self.resolution=.05;self.ttl=2.;self.radius=.30;self.minimum_scans=3
  self.anchor=None;self.cells={};self.last_ns=None;self.reason='WAITING_CURRENT_SESSION_REFERENCE'
 def invalidate(self,reason):
  self.anchor=None;self.cells.clear();self.reason=reason
 def set_anchor(self,normal,d,click,position,rotation,click_ns):
  n=np.asarray(normal,dtype=float);q=np.asarray(click,dtype=float);pos=np.asarray(position,dtype=float);rot=np.asarray(rotation,dtype=float)
  if n.shape!=(3,) or q.shape!=(3,) or pos.shape!=(3,) or rot.shape!=(3,3) or not all(np.isfinite(v).all() for v in (n,q,pos,rot)) or not np.isfinite(d):raise ValueError('INVALID_REFERENCE_GEOMETRY')
  if abs(np.linalg.norm(n)-1)>1e-5 or n[2]<np.cos(np.deg2rad(30)) or abs(n@q+d)>.03 or not np.allclose(rot.T@rot,np.eye(3),atol=1e-5) or not np.isclose(np.linalg.det(rot),1):raise ValueError('INVALID_REFERENCE_GEOMETRY')
  if max(np.abs(q))>1e5 or max(np.abs(pos))>1e5 or click_ns<=0:raise ValueError('INVALID_REFERENCE_TIME_OR_POSITION')
  self.anchor=(n.copy(),float(d),q.copy(),pos.copy(),rot.copy(),int(click_ns));self.cells.clear();self.last_ns=None;self.reason='STATIC_LOCAL_HYPOTHESIS_ONLY'
 def process(self,points,ns,position,rotation):
  p=np.asarray(points,dtype=float);pos=np.asarray(position,dtype=float);rot=np.asarray(rotation,dtype=float)
  if p.ndim!=2 or p.shape[1]!=3 or pos.shape!=(3,) or rot.shape!=(3,3) or not all(np.isfinite(v).all() for v in (p,pos,rot)):raise ValueError('INVALID_OBSERVATION')
  ns=int(ns)
  if ns<=0:raise ValueError('INVALID_OBSERVATION_TIME')
  if self.last_ns is not None and ns<=self.last_ns:
   self.invalidate('NONINCREASING_OBSERVATION_TIME');raise ValueError(self.reason)
  if self.last_ns is not None and ns-self.last_ns>1_000_000_000:self.invalidate('OBSERVATION_GAP_REQUIRES_NEW_REFERENCE')
  self.last_ns=ns;labels=np.full(len(p),2,dtype=np.uint8)
  if self.anchor is None:return labels
  n,d,q,initial_pos,initial_rot,click_ns=self.anchor
  angle=np.arccos(np.clip((np.trace(rot.T@initial_rot)-1)/2,-1,1))
  if np.linalg.norm(pos-initial_pos)>.02 or angle>.03:
   self.invalidate('POSE_CHANGED_REQUIRES_NEW_REFERENCE');return labels
  # Historical capture frames may prime support, but cannot publish classified
  # output as a fresh live observation. The ROS node publishes only new pairs.
  historical=ns<click_ns-200_000_000
  # History includes actual returns only. Each stamp contributes at most once
  # to each label in a cell; a tall return never counts as ground support.
  cutoff=ns-int(self.ttl*1e9)
  for key in list(self.cells):
   for evidence in self.cells[key]:
    while evidence and evidence[0]<cutoff:evidence.pop(0)
   if not any(self.cells[key]):del self.cells[key]
  within=np.linalg.norm(p-q,axis=1)<=self.radius;height=p@n+d
  raw=np.full(len(p),2,dtype=np.uint8);raw[within&(np.abs(height)<=.02)]=0;raw[within&(height>.08)]=1
  keys=np.zeros((len(p),2),dtype=np.int64);keys[within]=np.floor(p[within,:2]/self.resolution).astype(np.int64)
  observed=set()
  for key,label in zip(keys,raw):
   if label<2:observed.add((int(key[0]),int(key[1]),int(label)))
  for x,y,label in observed:
   evidence=self.cells.setdefault((x,y),[[],[]])[label];evidence.append(ns)
   if len(evidence)>64:del evidence[:-64]
  if historical:return labels
  for i,(key,label) in enumerate(zip(keys,raw)):
   if label<2 and len(self.cells[(int(key[0]),int(key[1]))][int(label)])>=self.minimum_scans:labels[i]=label
  return labels
 def counts(self):
  near=sum(len(v[0])>=self.minimum_scans for v in self.cells.values());raised=sum(len(v[1])>=self.minimum_scans for v in self.cells.values())
  mixed=sum(all(len(x)>=self.minimum_scans for x in v) for v in self.cells.values())
  return {'near_plane_supported_cells':near,'raised_supported_cells':raised,'mixed_supported_cells':mixed}
