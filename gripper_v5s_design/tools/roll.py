"""Conservative separation of nominal camera, arm, and reducer envelopes.
Only the saved J1-J5 pose. No wiring, heat sink beyond the listed package volumes or payload.
"""
from scene import *
def cutradius(v,t,z):
 inside=v[:,2]<=z
 r=np.linalg.norm(v[inside,:2],axis=1)
 m=float(r.max()) if len(r)else 0.
 if inside.all() or not inside.any():return m
 for a,b in [(0,1),(1,2),(2,0)]:
  sel=t[inside[t[:,a]]!=inside[t[:,b]]]
  if not len(sel):continue
  x,y=v[sel[:,a]],v[sel[:,b]]
  f=((z-x[:,2])/(y[:,2]-x[:,2]))[:,None]
  m=max(m,float(np.max(np.linalg.norm((x+(y-x)*f)[:,:2],axis=1))))
 return m
if __name__=='__main__':
 refs=json.loads((WORK/'arm/leaves.json').read_text('utf8'))
 assert len(refs)==180
 # The central J6 shaft (147) belongs to the motor/harmonic assembly, not the outer camera envelope.
 close={n:q for n,(title,q) in refs.items() if q[5]> -33.09}
 assert set(close)=={'147','168','169','170'},close
 for n in ('169','170'):
  y=min(abs(close[n][2]),abs(close[n][3]))
  assert y>101.0
  # These two parts are outside even the entire unclipped rotation envelope at any height.
 rmin=min(abs(close['168'][2]),abs(close['168'][3]))
 zmax=close['168'][5]
 angle_step=.5;pad=.58
 report={'frames':'Original fixed pose, full J6 rotation, camera angle 40..54 deg. Mesh interpolation with 0.58 mm allowance for angular interpolation and display mesh rounding. Not a service safety gap.',
 'hardware_behind_plane_mm':max(q[5]for n,(b,q)in refs.items() if n not in close),'base_radius_min':rmin,'base_zmax':zmax}
 for k in 'AB':
  vals=[];worst=0
  for angle in np.arange(40,54.001,angle_step):
   d=scene(k,33,True,angle,include=lambda n:n.startswith('K'))
   rear=min(float(v[:,2].min()) for v,*_ in d.values())
   base=max(cutradius(v,i,zmax+pad)for v,i,c,f in d.values())
   assert max(float(np.linalg.norm(v[:,:2],axis=1).max())for v,*_ in d.values())+pad<101.0
   min_R=min(float(np.linalg.norm(v[:,:2],axis=1).min()) for n,(v,*_) in d.items() if n.startswith('K-REF'))
   for n,(v,*_) in d.items():
    if n.startswith(('K-REF','K01','K-Nut','K-Board','K-Post')):
     worst=max(worst,float(np.linalg.norm(v[:,1:]-[-45.30602261,-2.50380383],axis=1).max()))
   vals.append([angle,rear,base,min_R])
  l=np.array(vals)
  travel=worst*math.pi/180*angle_step*.5
  summary=dict(orientation_samples=len(vals),camera_zmin_mm=round(l[:,1].min(),3),sweep_clip_rmax_mm=round(l[:,2].max(),3),max_half_pitch_step_mm=round(travel,4),z_margin_after_allowance=round(l[:,1].min()+33.1-pad,3),radial_margin_at_base_after_allowance=round(rmin-l[:,2].max()-pad,3))
  print(k,summary,flush=True)
  assert travel<.25 and summary['z_margin_after_allowance']>0 and summary['radial_margin_at_base_after_allowance']>0
  report[k]=summary
 (ROOT/'reports/roll.json').write_text(json.dumps(report,ensure_ascii=False,indent=1),encoding='utf8')
