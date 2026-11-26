"""Geometric fit for an operator-labelled reference patch. No calibration authority."""
import numpy as np

# Conservative engineering checks, not measured sensor error bounds.
MIN_INLIER_RATIO = .8
def fit_reference(points,clicked):
 p=np.asarray(points,dtype=float);q=np.asarray(clicked,dtype=float)
 if p.ndim!=2 or p.shape[1]!=3 or q.shape!=(3,) or not np.isfinite(p).all() or not np.isfinite(q).all():raise ValueError('INVALID_REFERENCE_POINTS')
 if len(p)<30:raise ValueError('INSUFFICIENT_OBSERVED_POINTS')
 if np.linalg.norm(p-q,axis=1).min()>.05:raise ValueError('CLICK_NOT_NEAR_OBSERVED_RETURN')
 # Repeated scans of the same spot do not inflate the effective sample count.
 _,idx=np.unique(np.floor(p/.01).astype(np.int64),axis=0,return_index=True);p=p[np.sort(idx)]
 if len(p)<30:raise ValueError('INSUFFICIENT_DISTINCT_POINTS')
 if len(p)>3000:p=p[np.linspace(0,len(p)-1,3000,dtype=int)]
 rng=np.random.default_rng(0);best=None;score=0
 for _ in range(128):
  a,b,c=p[rng.choice(len(p),3,replace=False)];n=np.cross(b-a,c-a);norm=np.linalg.norm(n)
  if norm<1e-8:continue
  n=n/norm
  if n[2]<0:n=-n
  if n[2]<np.cos(np.deg2rad(30)):continue
  d=-n@a
  if abs(n@q+d)>.03:continue
  mask=np.abs(p@n+d)<=.02;count=int(mask.sum())
  if count>score:best=mask;score=count
 if best is None or score<30:raise ValueError('NO_SUFFICIENT_NEAR_HORIZONTAL_PATCH')
 a=p[best];center=a.mean(axis=0);_,singular,vt=np.linalg.svd(a-center,full_matrices=False)
 if len(singular)<2 or singular[1]/np.sqrt(len(a))<.02:raise ValueError('REFERENCE_PATCH_TOO_NARROW')
 n=vt[-1]
 if n[2]<0:n=-n
 d=-n@center;residual=np.abs(p@n+d);mask=residual<=.02
 if n[2]<np.cos(np.deg2rad(30)) or abs(n@q+d)>.03 or int(mask.sum())<30:raise ValueError('REFINED_PATCH_INCONSISTENT')
 ratio=float(mask.mean())
 if ratio<MIN_INLIER_RATIO:raise ValueError('MIXED_SURFACES_IN_REFERENCE_PATCH')
 return {'normal_xyz':n.tolist(),'offset_d_m':float(d),'equation':'n dot xyz + d = 0','centroid_xyz':center.tolist(),
         'distinct_points_used':len(p),'inlier_points':int(mask.sum()),'inlier_ratio':ratio,'minimum_inlier_ratio':MIN_INLIER_RATIO,
         'residual_rms_m':float(np.sqrt(np.mean(residual[mask]**2))),
         'residual_p95_m':float(np.quantile(residual[mask],.95)),'slope_rad':float(np.arccos(np.clip(n[2],-1,1))),
         'geometry_verified':False,'capabilities_verified':False,'traversability_authorized':False}

def fit_clicked_reference(points,clicked):
 """Try fixed nested radii; require a dominant local plane, never force level."""
 p=np.asarray(points,dtype=float);q=np.asarray(clicked,dtype=float)
 if p.ndim!=2 or p.shape[1]!=3 or q.shape!=(3,) or not np.isfinite(p).all() or not np.isfinite(q).all():raise ValueError('INVALID_REFERENCE_POINTS')
 attempts=[];selected=None
 for radius in (.10,.15,.20,.30):
  local=p[np.linalg.norm(p-q,axis=1)<=radius]
  try:
   plane=fit_reference(local,q)
   attempts.append({'radius_m':radius,'raw_points':len(local),'accepted':True,
                    'inlier_ratio':plane['inlier_ratio'],'slope_rad':plane['slope_rad']})
   if selected is None:selected=(radius,plane)
  except ValueError as e:attempts.append({'radius_m':radius,'raw_points':len(local),'accepted':False,'reason':str(e)})
 if selected is None:raise ValueError('NO_DOMINANT_CLICKED_PATCH: '+str(attempts))
 radius,plane=selected
 plane.update(selected_radius_m=radius,selection_policy='smallest fixed radius with sufficient distinct spread and >=80% inliers',
              radius_checks=attempts,quality_gate_calibrated=False)
 return plane
