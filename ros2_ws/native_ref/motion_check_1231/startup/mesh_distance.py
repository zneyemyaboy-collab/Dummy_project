"""Refine the smallest projected clearance using the two URDF triangle meshes.
This is a geometry study, not evidence of clearance on a physical arm."""
import check_geometry as geom
from motor_model import HERE,WORK,read,write
import numpy as np
import xml.etree.ElementTree as ET
from scipy.spatial import cKDTree

def dot(u,v):
    return np.einsum('ij,ij->i',u,v)

def narrow(A,B):
    # Disjoint inputs are established by a separate separating-plane test.
    # Minimum over all vertex-to-face, vertex-to-edge and interior edge pairs.
    best=np.full(len(A),np.inf)
    for vertices,faces in ((A,B),(B,A)):
        origin=faces[:,0]
        e1=faces[:,1]-origin
        e2=faces[:,2]-origin
        n=np.cross(e1,e2)
        denom=dot(n,n)
        for idx in range(3):
            point=vertices[:,idx]
            w=point-origin
            u=dot(np.cross(w,e2),n)
            v=dot(np.cross(e1,w),n)
            keep=(denom>1e-25)&(u>=0)&(v>=0)&(u+v<=denom)
            height=dot(w,n)
            best[keep]=np.minimum(best[keep],height[keep]**2/denom[keep])
            for j in range(3):
                p=faces[:,j]
                edge=faces[:,(j+1)%3]-p
                x=point-p
                t=np.clip(dot(x,edge)/np.maximum(1.e-30,dot(edge,edge)),0.,1.)
                d=x-edge*t[:,None]
                best=np.minimum(best,dot(d,d))
    for i in range(3):
        p=A[:,i]
        u=A[:,(i+1)%3]-p
        a=dot(u,u)
        for j in range(3):
            q=B[:,j]
            v=B[:,(j+1)%3]-q
            b=dot(u,v)
            c=dot(v,v)
            r=p-q
            d=dot(u,r)
            e=dot(v,r)
            denom=a*c-b*b
            tx=b*e-c*d
            ty=a*e-b*d
            keep=(denom>1e-13*a*c)&(tx>=0)&(tx<=denom)&(ty>=0)&(ty<=denom)
            dist=r[keep]+(tx[keep,None]*u[keep]-ty[keep,None]*v[keep])/denom[keep,None]
            best[keep]=np.minimum(best[keep],dot(dist,dist))
    return np.sqrt(np.maximum(0,best))

def mesh(name):
    c=ET.parse(geom.URDF).find("link[@name='"+name+"']/collision")
    shape=c.find('geometry/mesh')
    path=geom.DESC/shape.get('filename').split('package://dummy_description/')[1]
    fmt=np.dtype([('n','<f4',(3,)),('v','<f4',(3,3)),('a','<u2')])
    b=path.read_bytes()
    assert len(b)==84+50*int.from_bytes(b[80:84],'little')
    a=np.frombuffer(b,dtype=fmt,offset=84)['v'].astype(float)
    return geom.transform(geom.origin(c.find('origin')),a*geom.vec(shape.get('scale'))*1000)

def minimum_under(x,y,bound,n):
    upper=(x@n).max(1);lower=(y@n).min(1)
    gap=lower.min()-upper.max()
    if gap<=0:
        return None,0
    if gap>bound: return bound,0
    A=x[upper>=lower.min()-bound];B=y[lower<=upper.max()+bound]
    amin,amax=A.min(1),A.max(1)
    bmin,bmax=B.min(1),B.max(1)
    count=0
    for i in range(0,len(A),64):
        dif=np.maximum(0,np.maximum(amin[i:i+64,None]-bmax,bmin-amax[i:i+64,None]))
        r,c=np.nonzero(np.sum(dif*dif,axis=2)<=bound**2)
        if not len(r):continue
        count+=len(r)
        for f in range(0,len(r),10000):
            minima=narrow(A[i+r[f:f+10000]],B[c[f:f+10000]])
            bound=min(bound,float(minima.min()))
    return bound,count

def main():
    model,parts,ignored=geom.arm_model()
    x=mesh('link2');y=mesh('link5')
    sx=next(c for l,t,c in parts if t=='link2.0')
    sy=next(c for l,t,c in parts if t=='link5.0')
    runs={}
    for tag in ('shared_trace','simulation_trace','existing_counterfactual','limit_counterfactual'):
        timeline=geom.samples(tag)
        ts=[geom.fk(model,q) for t,q in timeline]
        relative=[np.linalg.inv(t['link2'])@t['link5'] for t in ts]
        y0=geom.transform(relative[0],y)
        n=geom.plane(sx,geom.transform(relative[0],sy))
        assert n is not None
        projected_0=float(np.min(y0@n)-np.max(x@n))
        # The nearest vertex pair is an upper bound, not a clearance estimate.
        best=float(cKDTree(x.reshape(-1,3)).query(y0.reshape(-1,3))[0].min())+1.e-6
        stamp=0.
        examined=pairs=ambiguous=0
        for (t,q),m in zip(timeline,relative):
            if np.min(geom.transform(m,sy)@n)-np.max(sx@n)>best: continue
            examined+=1
            new,steps=minimum_under(x,geom.transform(m,y),best+1.e-7,n)
            if new is None:
                normal=geom.plane(sx,geom.transform(m,sy))
                if normal is None:
                    ambiguous+=1
                    continue
                new,steps=minimum_under(x,geom.transform(m,y),best+1.e-7,normal)
            pairs+=steps
            if new is None: ambiguous+=1
            elif new<best: best,stamp=new,t
        assert pairs>0 and not ambiguous
        runs[tag]=dict(samples=len(timeline),initial_projection_mm=round(projected_0,5),
            minimum_sampled_mesh_distance_mm=round(best,5),time_at_min_s=stamp,triangle_pairs_evaluated=pairs,
            unresolved=ambiguous,refined_samples=examined)
        print(tag,runs[tag],flush=True)
    write(HERE/'mesh_distance.json',dict(meshes=['link2.0','link5.0'],unit='mm',runs=runs,
          limits='Static models at discrete times. Does not check fixtures, external contacts, manufacturing or calibration tolerances.'))
if __name__=='__main__':main()
