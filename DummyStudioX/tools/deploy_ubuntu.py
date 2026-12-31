"""在现有 Ubuntu 后台部署同一版 UI。只写入归当前项目所有的 ~/DummyStudioX 路径。"""
import hashlib
import json
from pathlib import Path
import shlex
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from dummy_studio.planner import SSH

def guest(code, payload=None, timeout=90, check=True):
    result=subprocess.run([*SSH, "python3 -B -c "+shlex.quote(code)],input=payload,
                          stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=timeout)
    if result.returncode and check:
        raise RuntimeError(result.stderr.decode("utf8","replace")[-1800:]+result.stdout.decode("utf8","replace")[-450:])
    return result

def payload_files():
    picked=[]
    for pattern in ["dummy_studio/*.py","dummy_studio/static/*","dummy_studio/assets/*","examples/*.py",
                    "examples/*.json","tests/test_offline.py","tests/test_observation.py","tests/test_trial.py",
                    "dummy_studio/refsim/*.py","dummy_studio/refsim/*.json","dummy_studio/refsim/*.cpp","dummy_studio/refsim/*.h",
                    "start-linux.sh","pyproject.toml","README.md"]:
        picked.extend(sorted(p for p in ROOT.glob(pattern) if p.is_file()))
    # 仅分发新试验台的离线资料，完整工程里的现场记录和照片不在清单内。
    guide=["试验台导览.html","试验台操作演示.mp4","试验台验收.md","离线自检.png","轨迹预检.png","虚拟控制.png",
           "冻结拦截.png","抓取特写.png","顶视复核.png","真机前复核.png","视觉抓取.png","策略对比.png","分段回收.png",
           "selfcheck.json","bench_tests.json","trial_ui.json","act_metrics.json","grasp_metrics.json","physics_grid.json",
           "ros_trial.json","portable_ros.json","native_trial.json"]
    picked.extend(ROOT/"review"/name for name in guide if (ROOT/"review"/name).is_file())
    for f in picked:
        raw=f.read_bytes()
        if f.suffix in (".sh",".py",".md"):
            raw=raw.replace(b"\r\n",b"\n")
        yield f.relative_to(ROOT).as_posix(),raw

def deploy():
    chunks=[]
    manifest=[]
    for name,raw in payload_files():
        manifest.append((name,len(raw),hashlib.sha256(raw).hexdigest()))
        chunks.append(raw)
    header=(json.dumps(manifest)+"\n").encode()
    result=guest(DEPLOY,header+b"".join(chunks),timeout=250)
    print(result.stdout.decode("utf-8"),flush=True)
    return json.loads(result.stdout)

DEPLOY=r'''
from pathlib import Path
import os,hashlib,sys,json,tempfile,subprocess
root=Path.home()/"DummyStudioX"
owner=root/".studio-files.json"
if root.is_symlink() or owner.is_symlink() or (root.exists() and not owner.is_file()):
    raise RuntimeError("发现未受管理的同名目录，未改动")
prior=json.loads(owner.read_text("utf-8")) if owner.exists() else {}
items=json.loads(sys.stdin.buffer.readline())
files={}
for name,size,sha in items:
    target=root/name
    if Path(name).is_absolute() or ".." in Path(name).parts or root.resolve() not in target.resolve().parents or target.is_symlink():
        raise ValueError("非法路径")
    block=sys.stdin.buffer.read(size)
    if len(block)!=size or hashlib.sha256(block).hexdigest()!=sha:raise ValueError("校验失败 "+name)
    if target.exists():
        existing=hashlib.sha256(target.read_bytes()).hexdigest()
        if existing!=sha and existing!=prior.get(name):
            raise RuntimeError("保留 Ubuntu 已修改的文件 "+name)
    files[name]=(block,sha)
root.mkdir(exist_ok=True)
with tempfile.TemporaryDirectory(dir=root,prefix=".compile-") as d:
    stage=Path(d)
    for name,(block,sha) in files.items():
        if name.startswith("dummy_studio/refsim/"):
            (stage/Path(name).name).write_bytes(block)
    compiled=subprocess.run([sys.executable,"-B",str(stage/"compile_model.py")],cwd=stage,timeout=100,capture_output=True)
    if compiled.returncode:raise RuntimeError(compiled.stderr.decode("utf8","replace")[-1000:])
    for name in ("dsx_ref.so","dsx_ref.so.sha256"):
        key="dummy_studio/refsim/"+name
        p=root/key
        if p.is_symlink() or root.resolve() not in p.resolve().parents:
            raise ValueError("非法台架库路径")
        raw=(stage/name).read_bytes()
        digest=hashlib.sha256(raw).hexdigest()
        if p.exists() and hashlib.sha256(p.read_bytes()).hexdigest() not in (prior.get(key),digest):
            raise RuntimeError("保留 Ubuntu 已修改文件 "+name)
        files[key]=(raw,digest)
for name,(block,sha) in files.items():
    target=root/name
    target.parent.mkdir(parents=True,exist_ok=True)
    if target.exists() and hashlib.sha256(target.read_bytes()).hexdigest()==sha:
        continue
    with tempfile.NamedTemporaryFile(dir=target.parent,prefix=".studio-",delete=False) as out:
        out.write(block)
    os.replace(out.name,target)
    if hashlib.sha256(target.read_bytes()).hexdigest()!=sha:raise ValueError("写入核对失败 "+name)
(root/"start-linux.sh").chmod(0o755)
owned={name:v[1] for name,v in files.items()}
with tempfile.NamedTemporaryFile(dir=root,prefix=".manifest-",delete=False) as out:
    out.write(json.dumps(owned,indent=2).encode("utf-8"))
os.replace(out.name,owner)
print(json.dumps(dict(installed=str(root),files=len(owned),size=sum(len(v[0]) for v in files.values()),ref=compiled.stdout.decode().strip())))
'''

if __name__=="__main__":
    deploy()
