"""Conservative J6-only roll clearance against the original arm in its saved pose, no motion or cable model."""
from build import *
from into_arm import load_xcaf, TDF_LabelSequence,walk,TopLoc_Location
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
def dist(a,b):
 c=BRepExtrema_DistShapeShape(a.wrapped,b.wrapped);c.Perform()
 if not c.IsDone():raise RuntimeError('clearance')
 return c.Value()
def main():
 # All finger travels stay within r=75 at all openings. Worst box corner at x=57.5,y=26.9, or at rail tip x=62.9.
 # Cover outer corner sqrt(40²+38.7²)<56, screw heads extend to -2 at radius <32.
 swept=fuse(cyl(10.5,-11,.99),cyl(33,-2,1),cyl(58,1,40),cyl(75,40,142))
 doc,tool=load_xcaf(old.DUMMY_STEP);roots=TDF_LabelSequence();tool.GetFreeShapes(roots);lst=[]
 for i in range(roots.Length()):walk(tool,roots.Value(i+1),TopLoc_Location(),[],0,lst)
 hit=[];nearest=999;near=[];count=0
 # Exclusion: J6 motor co-rotating shaft, crossing z=-11 .. +0.5.
 inv=old.invert(tf())
 for names,depth,shape,leaf in lst:
  if not leaf:continue
  count+=1
  n='/'.join(names);s=old.xform(cq.Shape.cast(shape),inv)
  m=s.BoundingBox()
  if m.zmax<-25 or m.zmin>160 or m.xmin>90 or m.xmax<-90 or m.ymin>90 or m.ymax<-90:continue
  if 'J6:' in n and '35-20步进电机' in names[-1]:
   # Remove only the Ø5 shaft, leaving the motor, its pilot and the entire housing as obstacles.
   s=cut(s,cyl(2.502,-12.499,1.0))
  dv=dist(swept,s);v=overlap(swept,s) if dv<.001 else 0
  if v>.001:hit.append((n,v))
  if dv<10:near.append((n,round(dv,5),round(v,4)))
  nearest=min(nearest,dv)
 assert count==180
 r=dict(scope='All J6 roll angles by concentric conservative solid, excluding D shaft. J1-J5 at saved pose only. No cable.',count=count,near=near,overlaps=hit,min_clearance_mm=round(nearest,4))
 write('roll.json',r);print(str(r)[:820])
if __name__=='__main__':main()
