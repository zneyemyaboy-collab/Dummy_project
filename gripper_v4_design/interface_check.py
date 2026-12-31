"""Inspect the actual cached OCC geometry in the old module's flange coordinates."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'gripper_v3_design'/'cad'))
import build_gripper as old
import cadquery as cq
import math
def xyz(t): return tuple(round(v,4) for v in t)
def bounds(s):
 b=s.BoundingBox()
 return xyz([b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax])
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
def overlap(a,b):
 v=0.
 for p in a.Solids():
  r=p.BoundingBox()
  for q in b.Solids():
   t=q.BoundingBox()
   if min(min(getattr(r,i+'max'),getattr(t,i+'max'))-max(getattr(r,i+'min'),getattr(t,i+'min')) for i in 'xyz')<1e-5: continue
   op=BRepAlgoAPI_Common(p.wrapped,q.wrapped)
   if not op.IsDone(): raise ValueError('boolean failed')
   v+=sum(abs(i.Volume()) for i in cq.Shape.cast(op.Shape()).Solids())
 return v
def actual():
 # Recenter nominally coaxial cached models via measured axes instead of rounded G basis
 motor=old.dummy_part_in_g('leaf_35-20*')
 body=old.dummy_part_in_g('leaf_Dummy-0003*')
 m=old.mini8_at_j6()
 def datum(s,r):
  for f in s.Faces():
   if f.geomType()=='CYLINDER':
    cyl=f._geomAdaptor().Cylinder()
    if abs(cyl.Radius()-r)<.0001 and abs(cyl.Axis().Direction().Z())>.999:
     x,y,_=cyl.Location().Coord()
     if abs(x)+abs(y)<.05:return x,y
  raise ValueError(r)
 x,y=datum(m,2.5)
 v,w=datum(body,13.05)
 dz=-27.5-body.BoundingBox().zmax
 return m.translate((-x,-y,-m.BoundingBox().zmax)),motor.translate((-v,-w,dz)),body.translate((-v,-w,dz))
if __name__=='__main__':
 m,motor,body=actual()
 for name,s in [('mini8',m),('motor',motor),('J6',body)]:
  print(name,len(s.Solids()),bounds(s))
  for i,solid in enumerate(s.Solids()):
   if solid.BoundingBox().zmin<-18:
    print(i,bounds(solid))
 for d in (5.6,6.0,0):
  p=m.translate((0,0,d))
  print('spacer',d,'motor',overlap(p,motor),'body',overlap(p,body))
