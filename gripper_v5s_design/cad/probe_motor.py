from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent/'base'))
from reuse import *
def probe(s,k):
 print(k,'b',bounds(s), len(s.Solids()), s.isValid(), round(s.Volume(),1))
 import collections
 u=collections.Counter()
 for f in s.Faces():
  if f.geomType()=='CYLINDER':
   c=f._geomAdaptor().Cylinder()
   if c.Radius()<.57:continue
   bb=f.BoundingBox()
   r=np.array(c.Location().Coord());a=np.argmax(np.abs(c.Axis().Direction().Coord()));r[a]=0.
   if abs(c.Axis().Direction().Coord()[a])<.999 or f.Area()<2:continue
   k=(round(c.Radius(),3),'xyz'[a],*np.round(np.delete(r,a),3), round(getattr(bb,'xyz'[a]+'min'),3),round(getattr(bb,'xyz'[a]+'max'),3))
   u[k]+=1
 for k in sorted(u):print(*k)
servo=cq.importers.importStep(str(ROOT/'work/supplier/xc330.stp')).val()
for i,s in enumerate(servo.Solids()):probe(s,i)
servo.exportBrep(str(ROOT/'work/supplier/xc330.brep'))
