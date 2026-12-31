"""只读检查 B 的既有轴伸包络，不修改机械工程。数据写到当前工作文件夹。"""
import os,sys,math,json,hashlib
from pathlib import Path
import cadquery as cq
b=Path(__file__).resolve().parents[1]
d=b/'work/cadB'
meta=json.loads((d/'list.json').read_text('utf8'))
def solid(n):
    obj=cq.Shape.importBrep(str(d/(n+'.brep')))
    assert obj.isValid()
    assert abs(obj.Volume()-meta[n]['mm3'])<max(.001,abs(obj.Volume())*.00005)
    return obj
def bounds(s):
    a=s.BoundingBox()
    return [round(x,5) for x in [a.xmin,a.xmax,a.ymin,a.ymax,a.zmin,a.zmax]]
def volume(s,t):
    return round(sum(abs(q.Volume())for q in s.intersect(t).Solids()),6)
sha=solid('REF-2830-Shaft')
front=solid('REF-2830-Nose')
z0=bounds(sha)[4]+.2
assert abs(z0-49.6)<.001 and abs(bounds(front)[-1]-z0-2)<.001
names=['B07-Spine','REF-Rail-5x108','HW-Rail-3','B05-Pinion','HW-Grub']
obs={n:solid(n)for n in names}
face=bounds(obs['B07-Spine'])[4]-z0
rows=[]
for L in (14.2,14.85,15.,20.,20.5):
    # Existing D-shaft, 5 mm cylinder and 0.5 mm flat starting 4 mm from the mounting face.
    # This is a length-only screen, not a market SKU drawing.
    test=cq.Solid.makeCylinder(2.5,L+.2,cq.Vector(0,0,z0-.2)).cut(cq.Solid.makeBox(8.,4.,L,cq.Vector(-4,2,z0+4)))
    if L==14.2:
        assert abs(test.Volume()-sha.Volume())<.001
    rows.append(dict(shaft_mm=L,clearance_to_beam_mm=round(face-L,3),common_mm3={n:volume(test,t)for n,t in obs.items()}))
def side(n):
    x,X,y,Y,_,_=meta['REF-28D-'+n]['bounds']
    return max([(abs(c),k)for k,c in zip(['X-','X+','Y-','Y+'],[x,X,y,Y])])[1]
out={'existing_assembly':'GV5C-B-33.step','sha256':hashlib.sha256((b/'output/B/GV5C-B-33.step').read_bytes()).hexdigest(),
     'model_mount_plane_z_mm':z0,'model_shaft_to_B07_limit_mm':round(face,3),'model_port_placement':{n:side(n)for n in ['J1-Power','J2-Motor','J3-CAN']},
     'body_nominal_mm':30,'results':rows,'status':'conditional interference only. No real motor measurement. Current front seat retained unchanged.'}
assert all(v==0 for v in rows[0]['common_mm3'].values()) and rows[-1]['common_mm3']['B07-Spine']>0 and rows[-1]['common_mm3']['REF-Rail-5x108']>0
print(json.dumps(out,ensure_ascii=False),flush=True)
(b/'decision'/'fit_audit.json').write_text(json.dumps(out,ensure_ascii=False,indent=2),'utf8')
