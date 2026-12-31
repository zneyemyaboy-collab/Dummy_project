from source import *
import sys,cadquery as cq
from OCP.BRepAdaptor import BRepAdaptor_Surface
import numpy as np
def r(a):return " ".join('%7.2f'%x for x in a)
def bb(s):
    b=s.BoundingBox()
    return [b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax]
def show(i,minarea=28):
    s=shape(i)
    print('PART',i,r(bb(s)))
    for j,f in enumerate(s.Faces()):
        a=f.Area()
        if a<minarea: continue
        surf=BRepAdaptor_Surface(f.wrapped)
        if f.geomType()=='PLANE':
            print('%3d PL'%j,round(a),r(f.normalAt().toTuple()),r(bb(f)))
        if f.geomType()=='CYLINDER':
            c=surf.Cylinder()
            print('%3d CY'%j,round(a),round(c.Radius(),3),'DIR',r(c.Axis().Direction().Coord()),'C',r(c.Location().Coord()),'B',r(bb(f)))
if __name__=='__main__':
    for i in sys.argv[1:]:
        show(int(i))
