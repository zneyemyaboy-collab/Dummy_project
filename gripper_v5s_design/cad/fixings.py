from survey import *
for k in (105,131,130):
 b=read(k)
 print('part',k, bounds(b))
 for f in b.Faces():
  if f.geomType()=='CYLINDER':
   c=f._geomAdaptor().Cylinder()
   x,y,z=c.Location().Coord()
   if c.Radius()<.3 or abs(c.Axis().Direction().X())<.999 or y<0:continue
   if k==105 and abs(y-13)>1 and c.Radius()<2.4:continue
   print(qround([y,z,c.Radius()]),bounds(f)[:2])
 if k==105:
  for x in [-25.7,-25.5,-24.5,-23.7,-21.9,-20.81]:
   ss=box(x,x+.002,9.87,16.13,-166.73,-160.47)
   print(x,overlap(ss,b)/.002)
