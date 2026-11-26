"""Strict adapter for the mapper's zero-start Eigen column-major GridMap."""
import math
import numpy as np

NAMES={'ground':'ground_candidate','variance':'ground_variance','slope':'ground_slope',
       'roughness':'ground_roughness','step':'ground_step','ground_age':'ground_last_observed',
       'clearance_free_height':'clearance_free_height','clearance_age':'clearance_last_observed',
       'obstacle_height':'above_surface_min_height','obstacle_age':'above_surface_last_observed'}

def decode(g,status,now_ns):
    info=g.info;q=info.pose.orientation;p=info.pose.position
    if g.outer_start_index or g.inner_start_index:raise ValueError('NONZERO_BUFFER_START_NOT_SUPPORTED')
    if not all(math.isfinite(v) for v in (info.resolution,info.length_x,info.length_y,p.x,p.y,p.z,q.x,q.y,q.z,q.w)):
        raise ValueError('NONFINITE_GEOMETRY')
    if info.resolution<=0 or info.length_x<=0 or info.length_y<=0 or abs(q.x)+abs(q.y)+abs(q.z)>1e-6 or abs(q.w-1)>1e-6:
        raise ValueError('INVALID_GEOMETRY')
    nx=round(info.length_x/info.resolution);ny=round(info.length_y/info.resolution)
    if nx<1 or ny<1 or nx*ny>250000 or abs(nx*info.resolution-info.length_x)>1e-6 or abs(ny*info.resolution-info.length_y)>1e-6:
        raise ValueError('INVALID_DIMENSIONS')
    if len(g.layers)!=len(g.data) or len(set(g.layers))!=len(g.layers) or not 1<=len(g.layers)<=40:
        raise ValueError('INVALID_LAYER_LIST')
    for a in g.data:
        dims=a.layout.dim
        if (a.layout.data_offset!=0 or len(dims)!=2 or dims[0].label!='column_index' or
            dims[1].label!='row_index' or dims[0].size!=ny or dims[1].size!=nx or
            dims[0].stride!=nx*ny or dims[1].stride!=nx or len(a.data)!=nx*ny):
            raise ValueError('INVALID_COLUMN_MAJOR_LAYOUT')
    stamp=g.header.stamp.sec*1000000000+g.header.stamp.nanosec
    if (not g.header.frame_id or g.header.frame_id!=status.get('frame') or
        stamp!=status.get('last_input_ns') or stamp<=0 or g.header.stamp.nanosec>=1000000000):
        raise ValueError('STATUS_MAP_PAIR_MISMATCH')
    origin=status.get('timestamp_reference_unix_ns')
    if isinstance(origin,bool) or not isinstance(origin,int) or not 0<origin<=stamp:
        raise ValueError('INVALID_OBSERVATION_ORIGIN')
    age_origin=(now_ns-origin)*1e-9;layers={}
    for semantic,name in NAMES.items():
        if name not in g.layers:layers[semantic]=np.full((nx,ny),np.nan);continue
        a=g.data[g.layers.index(name)];dims=a.layout.dim
        if (a.layout.data_offset!=0 or len(dims)!=2 or dims[0].label!='column_index' or
            dims[1].label!='row_index' or dims[0].size!=ny or dims[1].size!=nx or
            dims[0].stride!=nx*ny or dims[1].stride!=nx or len(a.data)!=nx*ny):
            raise ValueError('INVALID_COLUMN_MAJOR_LAYOUT')
        value=np.asarray(a.data,dtype=float).reshape((nx,ny),order='F')
        if semantic.endswith('_age'):value=age_origin-value
        layers[semantic]=value
    return layers

def allocate_epoch(directory,now_ns):
    """Durable strictly increasing process/map epoch, including clock rollback."""
    import fcntl,json,os,pathlib
    d=pathlib.Path(directory);d.mkdir(parents=True,exist_ok=True)
    with (d/'cost_epoch.lock').open('a+') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        p=d/'cost_epoch.json';previous=json.loads(p.read_text())['epoch'] if p.exists() else 0
        if isinstance(previous,bool) or not isinstance(previous,int) or previous<0:raise ValueError('Invalid durable epoch')
        epoch=max(previous+1,int(now_ns))
        if not 0<epoch<2**64:raise ValueError('Epoch exhausted')
        temp=d/'cost_epoch.json.tmp'
        with temp.open('w') as f:f.write(json.dumps({'epoch':epoch}));f.flush();os.fsync(f.fileno())
        os.replace(temp,p)
        fd=os.open(d,os.O_DIRECTORY)
        try:os.fsync(fd)
        finally:os.close(fd)
        return epoch
