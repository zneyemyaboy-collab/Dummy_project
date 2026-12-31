from source import *
import numpy as np, sys
import cadquery as cq
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopAbs import TopAbs_REVERSED
from OCP.TopLoc import TopLoc_Location
from OCP.BRep import BRep_Tool
def mesh(s):
    s.mesh(.045,.17)
    a,b=[],[]
    count=0
    for face in s.Faces():
        loc=TopLoc_Location()
        t=BRep_Tool.Triangulation_s(face.wrapped,loc)
        if not t:continue
        tr=loc.Transformation()
        n=t.NbNodes()
        a.extend([t.Node(k).Transformed(tr).Coord() for k in range(1,n+1)])
        tri=np.array([t.Triangle(i).Get() for i in range(1,t.NbTriangles()+1)],np.int32).reshape(-1,3)+count-1
        if face.wrapped.Orientation()==TopAbs_REVERSED:tri=tri[:,::-1]
        b.extend(tri);count+=n
    return np.array(a,np.float64),np.array(b,dtype=np.int32)
def aabb(s):
    vs,fs=mesh(s)
    return vs,fs
if __name__=='__main__':
    pri=[21,118,119,142,89,0,26,13,18,33,32,16,17,105,150,168,169]
    for i in pri+[p['id'] for p in parts() if p['id'] not in pri]:
        f=WORK/('c%03d.npz'%i)
        if f.exists():continue
        v,t=mesh(shape(i));np.savez(f,v=v,t=t)
        if i in pri or i%10==0:print(i,len(v),len(t),flush=True)
