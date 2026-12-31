from source import *
import numpy as np, cadquery as cq
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from probe import r,bb
O=(-106.025170638204,-0.,146.787580584969)
def loc(obj):
    return obj.translate(tuple(-x for x in O)).rotate((0,0,0),(0,1,0),-15)
def dist(a,b):
    d=BRepExtrema_DistShapeShape(a.wrapped,b.wrapped)
    if not d.IsDone():return None
    v=d.Value();s1=d.PointOnShape1(1).Coord();s2=d.PointOnShape2(1).Coord()
    return round(v,4),[round(x,2) for x in s1],[round(x,2) for x in s2]
ids=[0,21,13,14,15,26,33,32,89,118,119,142,74,81,88,100,106,130,18]
sh={i:loc(shape(i)) for i in ids}
for i,s in sh.items():print('AABB',i,r(bb(s)))
for i in [21,89,118,142,0]:
    print('--- faces',i)
    for j,f in enumerate(sh[i].Faces()):
        if f.Area()<20 or f.geomType()!='PLANE':continue
        n=f.normalAt().toTuple()
        if abs(n[1])>.985:continue
        print('%3d PL'%j,'%4d'%f.Area(),r(n),r(bb(f)))
for a,b in [(89,21),(89,13),(89,15),(89,33),(89,26),(118,21),(118,18),(118,0),(119,32),(119,13),(119,15),(130,21),(130,13),(142,32),(142,0),(142,21),(142,18),(0,21)]:
    print('sep',a,b,dist(sh[a],sh[b]))
