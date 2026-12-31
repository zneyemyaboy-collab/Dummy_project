"""Lens reprojection and direct triangle visibility. No physical camera or arm access."""
from scene import *
import csv
p=json.loads((ROOT/'reports/k230-intrinsics.json').read_text())
K=np.array(p['camera_matrix']);k1,k2,*_=p['dist_coeffs']
def project(pts,ang):
 eye,R=look(ang)
 t=(np.asarray(pts)-eye)@R
 norm=t[...,:2]/t[...,2:]
 r=(norm**2).sum(-1)
 assert np.min(t[...,2])>0
 res=norm*(1+k1*r+k2*r*r)[...,None]
 return res*np.diag(K)[:2]+K[:2,2]
def margin(pts,ang):
 xy=project(pts,ang)
 return np.minimum(xy,[399,239]-xy).min()
def corners(k,g):
 # Bounding polygon of the new tapered contact surface, not the old rectangular pad.
 h=[(7.35,85.25),(7.35,97.60),(3.02,113.73),(2.92,113.93),(2.71,114.00)]
 return [[x,y,t] for w,t in h for x in(-g/2,g/2) for y in(-w,w)]
def targets(k,g):
 z,Z,q,e=tips(k,g)
 d=dict(mouth=(0.,0.,q),fine=(0.,0.,111.60),approach=(0.,0.,e+14.),threshold=(0.,0.,e+1.))
 for t in (-1,1):
  d[f'face{t}']=(g/2*t,-6.75,q)
  d[f'tip{t}']=(g/2*t,-2.60,Z-.43)
  d[f'fine{t}']=(g/2*t,-3.0,111.60)
 return d
def trace(d,eye,pts):
 names=[]
 target=vec(pts)
 start=np.repeat(vec(eye)[None,:],len(target),axis=0)
 lo=np.minimum(np.min(target,axis=0),vec(eye));hi=np.maximum(np.max(target,axis=0),vec(eye))
 out=np.ones(len(target),np.float32)
 labels=np.zeros(len(target),np.int32)
 for n,(v,f,c,s) in d.items():
  if n.startswith(('K-REF-Barrel','K-REF-Optic','K-REF-Sensor')):continue
  if np.any(v.max(axis=0)<lo) or np.any(v.min(axis=0)>hi):continue
  triangles=np.ascontiguousarray(v[f],dtype=np.float32)
  names.append(n)
  lib.rays(len(target),ptr(start),ptr(target),ptr(out),ptr(labels),len(f),ptr(triangles),len(names))
 dist=np.linalg.norm(target-start,axis=1)*(1-out)
 return [names[q-1] if e>.1 and q>0 else '' for q,e in zip(labels,dist)]
def fast_scene(k,g,ang=None):
 # Discard pieces behind the entrance pupil before converting the two large reducer meshes.
 return scene(k,g,True,ang,include=lambda n:not n.startswith(('REF-Mini8-50','00-Pilot','HW-J6')))
def evaluate(k):
 gaps=list(range(67))
 pitches=np.arange(40,54.001,.25)
 allp=np.vstack([corners(k,g) for g in gaps]);ahead=np.vstack([list(targets(k,g).values())for g in gaps])
 w=[]
 for a in pitches:
  w.append([float(a),round(float(margin(allp,a)),2),round(float(margin(ahead,a)),2)])
 save={'sensor':'400x240; k1,k2. No inference for 640x480','projection_margin_by_pitch_deg_pad_then_targets':w}
 print(k,'best by pad and approach',max(w,key=lambda v:min(v[1:])),flush=True)
 a=ANGLE[k]
 visible={};rows=[];min_h=999;min_v=999
 for g in gaps:
  t=targets(k,g)
  d=fast_scene(k,g)
  labels=trace(d,look(a)[0],list(t.values()))
  c=project(corners(k,g),a)
  min_h=min(min_h,c[:,0].min(),399-c[:,0].max());min_v=min(min_v,c[:,1].min(),239-c[:,1].max())
  m=project(list(t.values()),a)
  for j,n in enumerate(t):
   ok=0<=m[j,0]<=399 and 0<=m[j,1]<=239
   if labels[j] or not ok:visible.setdefault(n,[]).append([g,labels[j] or 'out-of-frame'])
   rows.append([g,n,*[round(float(x),3)for x in m[j]],ok,labels[j] or '-'])
 print(a,'deg',k,'min',round(min_h,2),round(min_v,2), {n:[len(v),v[:2]] for n,v in visible.items()},flush=True)
 with (OUT/'camera'/f'{k}-视线逐毫米.csv').open('w',encoding='utf-8-sig',newline='') as f:
  wr=csv.writer(f);wr.writerow(['净开度 mm','目标点','横像素','纵像素','落在画面内','前方遮挡零件']);wr.writerows(rows)
 save.update(pitch_deg=a,blocked_or_out=visible,min_pad_horizontal_px=round(float(min_h),2),min_pad_vertical_px=round(float(min_v),2),
            pose_count=len(gaps),rays=len(rows),eye=look(a)[0].tolist(),matrix=look(a)[1].tolist())
 return save
if __name__=='__main__':
 results={k:evaluate(k)for k in 'B'}
 (ROOT/'reports/fov.json').write_text(json.dumps(results,indent=1),encoding='utf8')
