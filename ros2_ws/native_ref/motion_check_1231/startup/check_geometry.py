"""Offline, sampled displacement and conservative convex separation on the existing ROS model.
No contact, support, floor, cable or tool clearance is inferred.
"""
from pathlib import Path
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
import sys
import numpy as np
from scipy.spatial import ConvexHull
from scipy.optimize import linprog
from scipy.spatial.transform import Rotation
import itertools, xml.etree.ElementTree as ET
from motor_model import ROOT,HERE,WORK,REST,read,write,evidence,sha

sys.path.insert(0,str(ROOT/'K230_Dummy_USB/tools/calibration'))
import dummy_fk

DESC=ROOT/'ros2_ws/src/dummy_description'
URDF=DESC/'urdf/dummy_v2b_k230.urdf'
SRDF=ROOT/'ros2_ws/src/dummy_moveit_config/config/dummy_v2_k230.srdf'

def vec(s):
    return np.asarray([float(x) for x in s.split()])

def origin(node):
    x=np.eye(4)
    if node is not None:
        x[:3,:3]=Rotation.from_euler('xyz',vec(node.get('rpy','0 0 0'))).as_matrix()
        x[:3,3]=vec(node.get('xyz','0 0 0'))*1000.
    return x

def rotate(q):
    x=np.eye(4)
    x[:3,:3]=Rotation.from_rotvec([0.,0.,np.deg2rad(q)]).as_matrix()
    return x

def transform(m,pts):
    return pts@m[:3,:3].T+m[:3,3]

def arm_model():
    u=ET.parse(URDF)
    pairs={frozenset((x.get('link1'),x.get('link2'))) for x in ET.parse(SRDF).findall('disable_collisions')}
    joints=[]
    for j in u.findall('joint'):
        fixed=j.get('type')=='fixed'
        if not fixed:
            assert j.get('type')=='revolute' and j.find('axis').get('xyz')=='0 0 1'
        joints.append((j.find('parent').get('link'),j.find('child').get('link'),origin(j.find('origin')),
                       None if fixed else int(j.get('name')[1:])-1))
    parts=[]
    for l in u.findall('link'):
        name=l.get('name')
        for i,c in enumerate(l.findall('collision')):
            g=list(c.find('geometry'))[0]
            if g.tag=='mesh':
                path=DESC/g.get('filename').replace('package://dummy_description/','')
                b=path.read_bytes()
                count=int.from_bytes(b[80:84],'little')
                assert len(b)==84+count*50
                dtype=np.dtype([('n','<f4',(3,)),('v','<f4',(3,3)),('a','<u2')])
                vv=np.frombuffer(b,dtype=dtype,offset=84,count=count)['v'].reshape(-1,3)
                vv=vv.astype(float)*vec(g.get('scale','1 1 1'))*1000.
                vv=np.unique(vv,axis=0)
                vv=vv[ConvexHull(vv).vertices]
            else:
                assert g.tag=='box'
                vv=np.array(list(itertools.product([-.5,.5],repeat=3)))*vec(g.get('size'))*1000.
            parts.append((name,f'{name}.{i}',transform(origin(c.find('origin')),vv)))
    return joints,parts,pairs

def fk(joints,angles):
    d={'base':np.eye(4)}
    for parent,child,o,idx in joints:
        d[child]=d[parent]@o
        if idx is not None:d[child]=d[child]@rotate(angles[idx])
    return d

def samples(key):
    q=evidence()
    if key in ('existing_counterfactual','limit_counterfactual'):
        rows=read(WORK/(key+'.json'))
        return [(0.,q)]+[(r[0],r[1]) for r in rows]
    rows=read(WORK/(key+'.json'))
    return [(0.,q)]+[(r[0],r[2:8]) for r in rows]

def plane(a,b):
    # A single valid separating direction certifies a positive projected gap.
    # Overlap in that direction alone does NOT establish a collision.
    lhs=np.concatenate((np.column_stack((a,-np.ones(len(a)),np.ones(len(a)))),
                        np.column_stack((-b,np.ones(len(b)),np.ones(len(b))))))
    ans=linprog([0.,0.,0.,0.,-1.],A_ub=lhs,b_ub=np.zeros(len(lhs)),
                bounds=[(-1.,1.)]*3+[(None,None)]*2,method='highs')
    if not ans.success or ans.x[4]<1e-6 or np.linalg.norm(ans.x[:3])<1e-9:return None
    return ans.x[:3]/np.linalg.norm(ans.x[:3])

def envelope(joints,parts,ignored,tag):
    records=samples(tag)
    x=[fk(joints,q) for _,q in records]
    check=max(float(np.max(np.abs(t['tcp']-np.asarray(dummy_fk.forward_kinematics(q)['T_base_tcp']))))
              for t,(_,q) in zip(x,records))
    assert check<.001
    tcp=np.array([t['tcp'][:3,3] for t in x])
    camera=np.array([t['k230_camera_optical'][:3,3] for t in x])
    delta=lambda v:np.linalg.norm(v-v[0],axis=1)
    def product(t,m):
        return np.einsum('nij,kj->nki',t[:,:3,:3],m)+t[:,None,:3,3]
    peak={}
    initial={}
    mats={}
    for name,label,cloud in parts:
        t=np.asarray([v[name] for v in x])
        mats[name]=t
        initial[label]=transform(t[0],cloud)
        max_shift=0.
        for b in range(0,len(x),32):
            moved=product(t[b:b+32],cloud)
            max_shift=max(max_shift,float(np.linalg.norm(moved-initial[label],axis=2).max()))
        peak[label]=round(max_shift,4)
    unresolved=[]
    valid={}
    for (n1,a,m1),(n2,b,m2) in itertools.combinations(parts,2):
        if n1==n2 or frozenset((n1,n2)) in ignored:continue
        key=a+' / '+b
        def lowhigh(name,cloud,n):
            t=mats[name]
            v=(n@t[:,:3,:3])@cloud.T
            offset=t[:,:3,3]@n
            return np.min(v,axis=1)+offset,np.max(v,axis=1)+offset
        gap=np.full(len(x),-1e8)
        for f in (0,len(x)-1,len(x)//2):
            n=plane(transform(mats[n1][f],m1),transform(mats[n2][f],m2))
            if n is None:continue
            _,ahigh=lowhigh(n1,m1,n)
            blow,_=lowhigh(n2,m2,n)
            gap=np.maximum(gap,blow-ahigh)
            if gap.min()>.05:break
        if gap.min()>.05:valid[key]=round(float(gap.min()),4)
        else:unresolved.append(key)
    return dict(samples=len(x),step_ms_max=round(max((a[0]-b[0])*1000 for a,b in zip(records[1:],records)),3),
           fk_crosscheck_max=check,initial_tcp_mm=tcp[0].round(3).tolist(),end_tcp_mm=tcp[-1].round(3).tolist(),
           tcp_max_shift_mm=round(float(delta(tcp).max()),3),camera_origin_shift_mm=round(float(delta(camera).max()),3),
           point_displacement_mm=peak,nonadjacent_sampled_pairs=len(valid)+len(unresolved),
           projected_min_separation_mm_at_samples=valid,unresolved=unresolved)

def main():
    model=arm_model()
    report={'URDF':sha(URDF),'SRDF':sha(SRDF),'geometry':'K230 V2B; not a measured scene or a safety certificate'}
    for tag in ['existing_counterfactual','limit_counterfactual','simulation_trace','shared_trace']:
        info=envelope(*model,tag)
        report[tag]=info
        print(tag,info['tcp_max_shift_mm'],info['camera_origin_shift_mm'],max(info['point_displacement_mm'].values()),
              info['nonadjacent_sampled_pairs'],len(info['unresolved']),info['unresolved'][:4])
    write(HERE/'geometry.json',report)
if __name__=='__main__':main()
