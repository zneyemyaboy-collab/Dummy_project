"""按 URDF 变换原装配体，保留 CAD 曲面法线并烘焙局部环境遮蔽。
细分、裁剪及打光只作用于显示网格，运动学和碰撞数据从不在此修改。
"""
import os
os.environ["OPENBLAS_NUM_THREADS"]="1"
os.environ["OMP_NUM_THREADS"]="1"
os.environ["MKL_NUM_THREADS"]="1"
import gc
from pathlib import Path
import sys,json,math,struct,time,collections
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from embreex.rtcore_scene import EmbreeScene
from embreex.mesh_construction import TriangleMesh
from tessellate import W,ROOT,step
sys.path.insert(0,str(ROOT))
from dummy_studio.motion import frames,PRESETS

# 原 CAD 的访问器是装配体各重复实例共用的原件。按功能及表面处理区分。
MAT={
 0:"red",1:"bolt",2:"motor",3:"washer",4:"cover",5:"motor",6:"motor",
 7:"steel",8:"red",9:"metal",10:"bronze",11:"silver",12:"washer",13:"steel",14:"belt",
 15:"plastic_dark",16:"metal",17:"steel",18:"bolt",19:"bolt",20:"steel",
 21:"bolt",22:"bolt",23:"bolt",24:"washer",25:"cover",26:"motor",27:"bolt",
 28:"plastic_dark",29:"red",30:"bolt",31:"bolt",32:"silver",33:"washer",34:"steel",
 35:"washer",36:"steel",37:"motor",38:"washer",39:"red",40:"plastic_dark",41:"belt",
 42:"bolt",43:"red",44:"bolt",45:"red",46:"bolt",47:"steel",48:"pcb_black",49:"case",
 50:"pcb",51:"bolt",52:"base",53:"base_foot",54:"case",55:"washer",56:"bolt"
}
BOLT={1,18,19,20,21,22,23,27,30,31,42,44,46,51,56}
INTERIOR={2,4,5,6,7,9,10,11,12,13,14,24,25,26,32,33,34,35,36,37,38,41,47,48,49,50,55}
def cad_source():
    glb=step("fine")
    with glb.open("rb") as f:
        f.seek(12)
        n=struct.unpack("<I",f.read(4))[0]
        f.read(4); doc=json.loads(f.read(n))
        f.read(8)
        start=f.tell()
    data=np.memmap(glb,mode='r',dtype='u1')
    def access(i):
        spec=doc["accessors"][i]
        view=doc["bufferViews"][spec["bufferView"]]
        offset=start+view["byteOffset"]+spec.get("byteOffset",0)
        shape=spec["count"],3 if spec["type"]=="VEC3" else 1
        dt={5126:"<f4",5125:"<u4",5123:"<u2"}[spec["componentType"]]
        return np.ndarray(shape=shape,dtype=dt,offset=offset,buffer=data)
    f=frames(PRESETS['resting'])
    reg=np.array([[0.,-1.,0.,35.],[1.,0.,0.,565.],[0.,0.,1.,-1.],[0.,0.,0.,1.]])
    def children(idx,matrix):
        node=doc["nodes"][idx]
        if "matrix" in node:matrix=matrix@np.array(node["matrix"]).reshape(4,4).T
        if "mesh" in node:
            for p in doc["meshes"][node["mesh"]]["primitives"]:
                yield idx,p,matrix
        for j in node.get("children",[]):yield from children(j,matrix)
    for ii in doc["nodes"][0]["children"]:
        group=doc["nodes"][ii]["name"].split(":")[0]
        link={"J1":1,"J2&J3":2,"J4":3,"J5":4,"J6":5,"BASE Moudle-普赢":0}[group]
        align=np.linalg.inv(f["link"+str(link)] if link else np.eye(4))@reg
        for idx,p,m in children(ii,np.eye(4)):
            assert p["mode"]==4
            k=p["attributes"]["POSITION"]
            v,n=access(k),access(p["attributes"]["NORMAL"])
            faces=access(p["indices"]).reshape(-1,3)
            r=(align[:3,:3]@m[:3,:3]).astype("f4")
            o=(align[:3,:3]@(m[:3,3]*1000)+align[:3,3]).astype("f4")
            xyz=np.ascontiguousarray((v@r.T)*1000+o,dtype="f4")
            normals=np.ascontiguousarray(n@r.T,dtype="f4")
            norm=np.linalg.norm(normals,axis=1)
            normals/=np.maximum(norm,1e-8)[:,None]
            yield link,idx,k,xyz,normals,np.asarray(faces,dtype="i4")


def shade(geo, count=21, reach=9.0):
    env=EmbreeScene()
    holders=[TriangleMesh(env,vertices=v,indices=f) for k,v,n,f in geo]
    out=[]
    for k,v,n,f in geo:
        weights=np.zeros(len(n),np.float32)
        visible=np.zeros(len(n),bool)
        for start in range(0,len(n),25000):
            end=min(len(n),start+25000)
            N=n[start:end]
            src=v[start:end]+N*.037
            # Duff 正交基，单位球余弦采样。每个连杆单独计算，遮蔽随关节一起转动。
            sign=np.where(N[:,2]<0,-1.,1.).astype("f4")
            p=-1./(sign+N[:,2]);b=N[:,0]*N[:,1]*p
            t=np.column_stack([1.+sign*N[:,0]**2*p, sign*b,-sign*N[:,0]])
            u=np.column_stack([b,sign+N[:,1]**2*p,-N[:,1]])
            dist=np.full(len(src),1000,dtype=np.float32)
            for j in range(count):
                phi=2.3999632297*j
                radius=math.sqrt(j/count)
                ray=N*math.sqrt(1.-radius*radius)+t*(radius*math.cos(phi))+u*(radius*math.sin(phi))
                dist.fill(1000)
                res=env.run(src,ray,dists=dist,query="DISTANCE")
                visible[start:end] |= res>480.
                weights[start:end]+=np.clip(res/reach,0.,1.)**.56
        weights/=count
        # 不在一片连续 CAD 曲面内删三角形，以免开孔。只略去完全被同一刚体遮住的内部独立表面。
        keep=np.ones(len(f),bool)
        if k in BOLT or k in INTERIOR:
            m=coo_matrix((np.ones(len(f)*2,'b'),(f[:,[0,1]].ravel(),f[:,[1,2]].ravel())),shape=(len(v),len(v)))
            groups,labels=connected_components(m,directed=False)
            seen=np.bincount(labels[visible],minlength=groups)>0
            keep=seen[labels[f[:,0]]]
        if not keep.any():
            out.append(None)
            continue
        chosen=f[keep]
        keys=np.flatnonzero(np.bincount(chosen.reshape(-1),minlength=len(v)))
        reindex=np.zeros(len(v),dtype="i4");reindex[keys]=np.arange(len(keys))
        ao=np.clip(.33+.67*weights**1.2,.33,1.)
        if k in BOLT:ao=np.clip(.24+.76*weights,.24,1.)
        out.append((v[keys],n[keys],reindex[chosen],ao[keys]))
    return out

def pack_link(link,items):
    bucket=collections.defaultdict(list)
    started=time.monotonic()
    before=sum(len(f) for _,_,_,_,f in items)
    print('link',link,"solids",len(items),"triangles",before,"->",flush=True)
    baked=shade([(k,v,n,f) for i,k,v,n,f in items],count=18)
    for (_,k,_,_,_),detail in zip(items,baked):
        if detail is not None:bucket[MAT[k]].append(detail)
    result={}
    for name,sets in bucket.items():
        sizes=np.cumsum([0]+[len(s[0]) for s in sets])
        result[name+"_v"]=np.concatenate([s[0] for s in sets])
        result[name+"_n"]=np.concatenate([s[1] for s in sets])
        result[name+"_f"]=np.concatenate([s[2]+offset for s,offset in zip(sets,sizes)]).astype("i4")
        result[name+"_ao"]=np.concatenate([s[3] for s in sets])
    result["names"]=np.array(list(bucket))
    np.savez(W/f"link{link}.npz",**result)
    remaining=sum(len(result[name+"_f"]) for name in bucket)
    print("kept",remaining,"hidden",before-remaining,round(time.monotonic()-started,2),"seconds",flush=True)

def main():
    items=[]
    current=None
    seen=set();screws=set();count=0
    for l,i,k,v,n,f in cad_source():
        seen.add(i);count+=len(f)
        if k in BOLT:screws.add(i)
        if current!=l:
            if items:pack_link(current,items)
            items=[];gc.collect();current=l
        if not (W/f"link{l}.npz").exists():items.append((i,k,v,n,f))
    if items:pack_link(current,items)
    print("instances",len(seen),"fasteners",len(screws),"source triangles",count,flush=True)
    assert len(screws)==114
if __name__=="__main__":
    main()
