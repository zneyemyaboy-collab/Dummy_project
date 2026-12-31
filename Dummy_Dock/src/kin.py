"""Kinematics in mm. Never connect to the robot."""
from source import PROJECT,ROOT,WORK,OUT,parts
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as R
import xml.etree.ElementTree as et
import math
desc=PROJECT/'ros2_ws/src/dummy_description'
u=et.parse(desc/'urdf/dummy_v2b_k230.urdf')
rest=np.array([0.,-75.,180.,0.,0.,0.])
def tf(ori):
    v=np.eye(4)
    if ori is not None:
        v[:3,3]=np.fromstring(ori.get('xyz','0 0 0'),sep=' ')*1000
        v[:3,:3]=R.from_euler('xyz',np.fromstring(ori.get('rpy','0 0 0'),sep=' ')).as_matrix()
    return v
def mats(q):
    m=[np.eye(4)]
    for i,v in enumerate(q):
        rot=np.eye(4); rot[:3,:3]=R.from_euler('z',v,degrees=True).as_matrix()
        m.append(m[-1]@tf(u.find(f"joint[@name='j{i+1}']/origin"))@rot)
    return np.array(m)
def relative(q):return mats(q)@np.linalg.inv(mats(rest))
def apply(M,p):return np.array(p)@M[:3,:3].T+M[:3,3]
def forces(q):
    mm=mats(q)
    names=['base']+['link%d'%i for i in range(1,7)]
    com=[]; w=[]
    for i,n in enumerate(names):
        part=u.find(f"link[@name='{n}']/inertial")
        com.append((mm[i]@tf(part.find('origin')))[:3,3])
        w.append(float(part.find('mass').get('value')))
    w=np.array(w);com=np.array(com)
    print('points',np.round(mm[:,:3,3],2),'com',np.round(com,2))
    for i in [2,3,4,5]:
        r=mm[i,:3,3]
        axis=mm[i,:3,2]
        g=np.vstack([0*w[i:],0*w[i:],-9.80665*w[i:]]).T
        print(i,'M',w[i:].sum(),'Axis',axis.round(3),'combined',np.average(com[i:],axis=0,weights=w[i:]).round(2),'Torque N m',round((np.cross(com[i:]-r,g)@axis).sum()/1000,4))
if __name__=='__main__':
    forces(rest)
    for q in [[0,-77.88,180.21,0,.04,0],[0,-77.88,180,0,0,0],[0,-75,180.2,0,0,0]]:
        print(q)
        M=relative(q)
        for i,p in [(2,[-106,-20,120]),(2,[-85,-20,117]),(3,[-85,28,145]),(3,[-102,0,199]),(4,[10,0,149]),(6,[88,0,149])]:
            print(i,p,(apply(M[i],p)-p).round(3))
