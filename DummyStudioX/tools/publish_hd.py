"""把细分网格、CAD 原始法线和局部遮蔽打包。只写 Studio 展示资源。"""
from pathlib import Path
import os
os.environ["OPENBLAS_NUM_THREADS"]="1"
import struct,sys,json,gzip,math,itertools,time
import numpy as np
from scipy.spatial import cKDTree
import trimesh as tr
from finish_cad import shade, W, ROOT
from detail_parts import tool_meshes,camera_meshes,smooth,rod
from dummy_studio.motion import MODEL,frames,PRESETS

TARGET=ROOT/"build/render"
TARGET.mkdir(exist_ok=True,parents=True)
packed=bytearray()
model={**MODEL,"parts":[],"precision":2,"source":{"step":"Dummy-B v2","chord_mm":0.018,"angle_rad":.095,
      "inputTriangles":7109614,"fastenerInstances":114,"normal":"snorm16","ambientOcclusion":"link-local"}}

def pack(v,n,f,ao):
    def add(buf):
        while len(packed)%4:packed.append(0)
        off=len(packed)
        packed.extend(buf.tobytes())
        return off
    assert np.isfinite(v).all() and np.isfinite(n).all() and np.max(abs(v))<327.655
    assert len(v)==len(n)==len(ao) and np.max(f)<len(v)
    return dict(v=len(v),faces=len(f),xyz=add(np.rint(v*100).astype("<i2")),
                normal=add(np.rint(np.clip(n,-1.,1.)*32767).astype("<i2")),
                occlusion=add(np.rint(np.clip(ao,0,1)*255).astype("u1")),
                index=add(f.astype("<u2" if len(v)<65536 else "<u4")))

def encode(v,n,f,ao,name,link,material,motion="",side=0,lite=True):
    p=pack(v,n,f,ao)
    p.update(name=name,link=link,shade=material,motion=motion,side=side)
    if lite and len(f)>7500:
        cache=W/f"{name}-compact.npz"
        if not cache.is_file():
            mesh=tr.Trimesh(vertices=v,faces=f,process=False)
            mesh.merge_vertices(merge_norm=True)
            ratio=.26 if material in ("red","base","plastic_dark","cover","motor","case") else .096
            obj=mesh.simplify_quadric_decimation(face_count=max(3200,int(len(f)*ratio)))
            obj=smooth(obj,38)
            nn=cKDTree(v).query(obj.vertices)[1]
            np.savez(cache,v=obj.vertices,n=obj.vertex_normals,f=obj.faces,ao=ao[nn])
        with np.load(cache) as c:
            p["lod"]=pack(c['v'],c['n'],c['f'],c['ao'])
    model["parts"].append(p)

def tooling():
    vals=list(tool_meshes())+list(camera_meshes())
    vals.append(("flange","bronze","link6","",0,rod(13,3,(0,0,70.5),n=96,b=.3)))
    path=ROOT.parent/"ros2_ws/src/dummy_description/meshes/camera/camera_pla.stl"
    mount=tr.load_mesh(path)
    mount.apply_scale(1000)
    vals.append(("camera_bracket","case","link5","",0,smooth(mount)))
    # 夹爪铰接件在 25 mm 开口时计算局部遮蔽。各个活动件仍然独立。
    mats=frames(PRESETS["home"])
    tmp=[]
    for nm,shade_name,link,motion,side,obj in vals:
        matrix=mats[link].copy()
        if motion:
            y,z=model["grip"]["pivots"][0 if motion in ("bar0","finger") else 1]
            if motion=="finger":z+=model["grip"]["length"]
            matrix[:3,3]+=matrix[:3,:3]@np.array([0,y*side,z])
        v=(np.asarray(obj.vertices)@matrix[:3,:3].T+matrix[:3,3]).astype("f4")
        n=(np.asarray(obj.vertex_normals)@matrix[:3,:3].T).astype("f4")
        tmp.append((-2,np.ascontiguousarray(v),np.ascontiguousarray(n),np.ascontiguousarray(obj.faces,dtype='i4')))
    baked=shade(tmp,24,5.)
    for (nm,shade_name,link,motion,side,obj),(_,_,_,ao) in zip(vals,baked):
        assert len(ao)==len(obj.vertices)
        encode(np.asarray(obj.vertices),np.asarray(obj.vertex_normals),np.asarray(obj.faces),ao,nm,link,shade_name,motion,side,False)
    print("tool",len(vals),"visual sets",flush=True)

def run():
    for i in [1,2,3,4,5,0]:
        start=time.monotonic()
        path=W/f"link{i}.npz"
        while not path.is_file() and time.monotonic()-start<200:
            time.sleep(2)
        with np.load(path,allow_pickle=False) as data:
            for mat in data["names"]:
                key=str(mat)
                v,n,f,ao=[data[key+"_"+suffix] for suffix in ["v","n","f","ao"]]
                encode(v,n,f,ao,f"body_{i}_{key}",f"link{i}" if i else "base",key)
        print("baked link",i,"bytes",len(packed),"time",round(time.monotonic()-start,1),flush=True)
    tooling()
    model["bytes"]=len(packed)
    summary={"parts":len(model["parts"]),"triangles":sum(p["faces"] for p in model["parts"]),
             "interactive":sum(p.get("lod",p)["faces"] for p in model["parts"]),
             "source":model["source"],"buffer":len(packed)}
    (TARGET/"model.json").write_text(json.dumps(model,ensure_ascii=False,separators=(",",":")),encoding="utf8")
    with (TARGET/"arm.bin.gz").open("wb") as raw:
        with gzip.GzipFile(fileobj=raw,mode="wb",mtime=0,compresslevel=5) as gz:
            gz.write(packed)
    summary["compressed"]=(TARGET/"arm.bin.gz").stat().st_size
    (ROOT/"review/geometry.json").write_text(json.dumps(summary,indent=2),encoding="utf8")
    print(summary,flush=True)
if __name__=="__main__":run()
