"""Conservative terrain cost computation. Inputs must describe observed evidence.

An absent overhead return is not a free column. Free clearance must come from a
separate verified volume observation. No geometry/capability authority is inferred.
"""
import math
from enum import IntFlag
import numpy as np


class Reason(IntFlag):
    NONE=0
    UNVERIFIED=1
    CAPABILITIES=2
    MISSING_GROUND=4
    STALE=8
    UNCERTAIN=16
    SLOPE=32
    ROUGHNESS=64
    STEP=128
    CLEARANCE_UNKNOWN=256
    CLEARANCE_BLOCKED=512
    UNSUPPORTED=1024
    INVALID=2048


FIELDS=('ground','variance','slope','roughness','step','ground_age',
        'clearance_free_height','clearance_age','obstacle_height','obstacle_age')
LIMITS=('body_length_m','body_width_m','swept_support_radius_m',
        'maximum_verified_slope_rad','maximum_verified_step_m',
        'maximum_verified_roughness_m','maximum_verified_surface_variance_m2',
        'minimum_verified_support_area_m2','minimum_verified_overhead_clearance_m')


def capabilities_valid(c):
    if c.get('validated') is not True:return False
    if any(isinstance(c.get(k),bool) or not isinstance(c.get(k),(float,int)) or
           not math.isfinite(c[k]) or c[k]<=0 for k in LIMITS):return False
    r=c['swept_support_radius_m']
    return (r<=2 and r>=math.hypot(c['body_length_m'],c['body_width_m'])/2 and
            c['maximum_verified_slope_rad']<math.pi/2 and
            c['minimum_verified_support_area_m2']<=math.pi*r*r)


def _shift(a,dx,dy,fill):
    """Return a[x+dx,y+dy]; outside the observed map remains unknown."""
    out=np.full(a.shape,fill,dtype=a.dtype);nx,ny=a.shape
    if abs(dx)>=nx or abs(dy)>=ny:return out
    dest=(slice(max(0,-dx),min(nx,nx-dx)),slice(max(0,-dy),min(ny,ny-dy)))
    src=(slice(max(0,dx),min(nx,nx+dx)),slice(max(0,dy),min(ny,ny+dy)))
    out[dest]=a[src];return out


def compute(layers,resolution,caps,*,geometry_verified,source_healthy,max_age=.5):
    if not math.isfinite(resolution) or resolution<=0 or not math.isfinite(max_age) or max_age<=0:
        raise ValueError('Invalid resolution or freshness bound')
    if 'ground' not in layers:raise ValueError('Missing grid geometry')
    ground=np.asarray(layers['ground'],dtype=float)
    if ground.ndim!=2 or not ground.size or ground.size>250000:raise ValueError('Invalid terrain dimensions')
    shape=ground.shape;v={}
    for name in FIELDS:
        a=np.asarray(layers.get(name,np.full(shape,np.nan)),dtype=float)
        if a.shape!=shape:raise ValueError('Layer shape mismatch: '+name)
        v[name]=a
    reason=np.zeros(shape,dtype=np.uint16);cost=np.full(shape,255,dtype=np.uint8)
    if not geometry_verified or not source_healthy:reason|=int(Reason.UNVERIFIED)
    valid_caps=capabilities_valid(caps)
    if not valid_caps:reason|=int(Reason.CAPABILITIES)
    missing=~np.isfinite(v['ground']);reason[missing]|=int(Reason.MISSING_GROUND)
    age=v['ground_age'];bad_age=~np.isfinite(age)|(age<-.05)|(age>max_age)
    reason[bad_age]|=int(Reason.STALE)
    uncertain=~np.isfinite(v['variance'])|(v['variance']<0)
    malformed=np.zeros(shape,dtype=bool)
    for name in ('slope','roughness','step'):
        malformed|=~np.isfinite(v[name])|(v[name]<0)
    reason[malformed]|=int(Reason.INVALID)
    free_age=v['clearance_age'];free=v['clearance_free_height']
    unknown_clearance=~np.isfinite(free)|(free<0)|~np.isfinite(free_age)|(free_age<-.05)|(free_age>max_age)
    obstacle=v['obstacle_height'];oa=v['obstacle_age']
    # A fresh observed overhead hit proves blockage, never free space above it.
    fresh_hit=np.isfinite(obstacle)&(obstacle>=0)&np.isfinite(oa)&(oa>=-.05)&(oa<=max_age)
    hazard=np.zeros(shape,dtype=bool);risk=np.zeros(shape)
    if valid_caps:
        for name,key,why in (('slope','maximum_verified_slope_rad',Reason.SLOPE),
                             ('roughness','maximum_verified_roughness_m',Reason.ROUGHNESS),
                             ('step','maximum_verified_step_m',Reason.STEP)):
            exceeded=np.isfinite(v[name])&(v[name]>caps[key]);reason[exceeded]|=int(why);hazard|=exceeded
            risk=np.maximum(risk,np.nan_to_num(v[name]/caps[key],nan=1.,posinf=1.,neginf=1.))
        uncertain|=v['variance']>caps['maximum_verified_surface_variance_m2']
        risk=np.maximum(risk,np.nan_to_num(v['variance']/caps['maximum_verified_surface_variance_m2'],nan=1.,posinf=1.,neginf=1.))
        unknown_clearance|=free<caps['minimum_verified_overhead_clearance_m']
        blocked=fresh_hit&(obstacle<caps['minimum_verified_overhead_clearance_m'])
        reason[blocked]|=int(Reason.CLEARANCE_BLOCKED);hazard|=blocked
    reason[uncertain]|=int(Reason.UNCERTAIN)
    reason[unknown_clearance]|=int(Reason.CLEARANCE_UNKNOWN)
    if not valid_caps or not geometry_verified or not source_healthy:return cost,reason
    # A yaw-independent swept circle includes body, legs and accessories. Every
    # cell it touches must have fresh support AND observed free clearance. The
    # extra cell diagonal covers subcell offsets, without filling any blind area.
    radius=caps['swept_support_radius_m']+math.sqrt(2)*resolution
    n=math.ceil(radius/resolution)
    if n>100:raise ValueError('Footprint stencil exceeds bounded compute budget')
    offsets=[(x,y) for x in range(-n,n+1) for y in range(-n,n+1) if math.hypot(x,y)*resolution<=radius]
    if len(offsets)*ground.size>60000000:raise ValueError('Map/footprint work budget exceeded')
    if len(offsets)*resolution**2<caps['minimum_verified_support_area_m2']:
        reason|=int(Reason.UNSUPPORTED);return cost,reason
    union=np.zeros(shape,dtype=np.uint16);blocked=np.zeros(shape,dtype=bool);score=np.zeros(shape)
    outside=int(Reason.UNSUPPORTED)
    for dx,dy in offsets:
        union|=_shift(reason,dx,dy,outside)
        blocked|=_shift(hazard,dx,dy,False)
        score=np.maximum(score,_shift(risk,dx,dy,1.))
    cost[union==0]=np.ceil(252*np.clip(score[union==0],0,1)**2).astype(np.uint8)
    # Observed collision wins over an unrelated unknown part of the footprint.
    cost[blocked]=254
    return cost,union
