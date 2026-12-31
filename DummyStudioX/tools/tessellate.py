"""从整机 STEP 重建可见曲面。所有中间文件保存在本工程的 build 内。"""
from pathlib import Path
import os, shutil, time, sys, hashlib, json
os.environ["OPENBLAS_NUM_THREADS"]="1"
os.environ["OMP_NUM_THREADS"]="1"
ROOT=Path(__file__).resolve().parents[1]
W=ROOT/"build/cad"
W.mkdir(exist_ok=True,parents=True)
CAD=ROOT.parent/"K230_Dummy_USB/workbench/assets/dummy_v2b"
def step(level):
    import cascadio
    cfg=json.loads((CAD/"manifest.json").read_text(encoding="utf8"))
    src=ROOT.parent/cfg["step"]
    readonly=hashlib.sha256(src.read_bytes()).hexdigest()
    if readonly!=cfg["step_sha256"]:
        raise RuntimeError("装配体版本已变化，先重新核对连杆配准")
    target=W/(level+".glb")
    if target.is_file() and target.stat().st_size>1500000:
        print("cached",target,target.stat().st_size,flush=True)
        return target
    local=W/"dummy.step"
    shutil.copyfile(src,local)
    linear,angular={"fine":(.018,.095),"standard":(.10,.25)}[level]
    now=time.monotonic()
    code=cascadio.step_to_glb(str(local),str(target),tol_linear=linear,tol_angular=angular,merge_primitives=True,use_parallel=False)
    if code or not target.is_file():raise RuntimeError("STEP 细分失败")
    print("CAD",level,round(time.monotonic()-now,1),"s",round(target.stat().st_size/2**20,1),"MiB",flush=True)
    return target

def inspect(level):
    import struct,collections
    glb=step(level)
    with glb.open("rb") as f:
        f.seek(12)
        size=struct.unpack("<I",f.read(4))[0]
        f.read(4)
        meta=json.loads(f.read(size))
    def count(mesh):
        return sum(meta["accessors"][p["indices"]]["count"]//3 for p in mesh["primitives"])
    results=[]
    for i,node in enumerate(meta["nodes"]):
        if "mesh" not in node:continue
        name=node.get("name","?")
        try:name=name.encode("latin1").decode("gbk")
        except UnicodeError:pass
        results.append(dict(name=name,faces=count(meta["meshes"][node["mesh"]]),number=i,mesh=node["mesh"]))
    print(len(results),"solids",len(meta["meshes"]),"shapes",sum(r["faces"] for r in results),"triangles")
    (W/(level+".json")).write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding="utf-8")
    print(sorted(results,key=lambda r:-r["faces"])[:4])
if __name__=="__main__":
    inspect(sys.argv[1] if len(sys.argv)>1 else 'fine')
