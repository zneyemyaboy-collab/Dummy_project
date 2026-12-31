from source import *
import cadquery as cq
import numpy as np
import math
from probe import r,bb
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

def easy(S):
    print('bbox',r(bb(S)))
    for j,f in enumerate(S.Faces()):
        if f.geomType()=='PLANE' and abs(f.normalAt().z)>.99 and f.Area()>5:
            print('pl',j,round(f.Area(),3),r(bb(f)))
        if f.geomType()=='CYLINDER':
            c=f._geomAdaptor().Cylinder()
            if c.Radius()>6 and f.Area()>80:print('cy',j,round(c.Radius(),3),'axis',r(c.Axis().Direction().Coord()),'C',r(c.Location().Coord()))
def main():
    J1,J2=shape(0),shape(21)
    a=J1.Faces()[58];b=J2.Faces()[235]
    def points(face):return [v.toTuple() for v in face.Vertices()]
    print('J1',points(a));print('J2',points(b))
    z1=a.Center().z; z2=b.Center().z
    overlap=a.intersect(b.translate((0,0,z1-z2)))
    print('pair gap',z2-z1,'area',overlap.Area())
    print('pad',J2.Faces()[128].normalAt(),J2.Faces()[128].Center())
    for face in [J2.Faces()[128], J2.Faces()[129], shape(118).Faces()[57]]:
        print('corners',points(face)[:24])
    for p in STEP.parent.rglob('J1*.step'):
        print('J1 variant',p)
        tmp=WORK/('J1_%d.step'%p.stat().st_size)
        shutil.copyfile(p,tmp)
        s=cq.importers.importStep(str(tmp)).val()
        easy(s)
    base=STEP.parent/'改版'/'Dummy-B.STEP'
    print('revised records')
    if base.exists():
        for s in base.read_text(encoding='latin1').splitlines():
            if 'PRODUCT(' in s and ('J1' in s or '0001' in s or 'J23' in s):print(s[:65])
    # First inboard stop only.  A larger negative move on J2 must penetrate the matching pad.
    obj=cq.Solid.makeBox(11,9,12,(-11,14.5,87))
    test=J1.intersect(obj)
    for d in [0,-.05,-.15,-2.88]:
        c=J2.rotate((35,0,109),(35,1,109),d)
        print('J2',d,'local overlap mm3',test.intersect(c).Volume())
if __name__=='__main__':main()
