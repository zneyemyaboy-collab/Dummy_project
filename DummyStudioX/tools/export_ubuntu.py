"""在本机已有共享目录中放置一份可独立校验的离线更新。不会向外发送或启动虚拟机。"""
import hashlib,json,subprocess,sys,tempfile,os
from pathlib import Path
from deploy_ubuntu import ROOT,DEPLOY,payload_files

ENTRY=r'''#!/usr/bin/env python3
import sys,json,hashlib,io,os
from pathlib import Path
base=Path(__file__).resolve().parent
metadata=json.loads((base/".dsx-mirror.json").read_text(encoding="utf8"))
if metadata.get("app")!="Dummy Studio X":raise ValueError("不是 Studio 更新目录")
def load(name,proof):
    file=base/name
    if base not in file.resolve().parents or file.is_symlink():raise ValueError(name)
    data=file.read_bytes()
    if hashlib.sha256(data).hexdigest()!=proof:raise ValueError("文件校验失败 "+name)
    return data
manifest=[];body=[]
for name,proof in metadata["files"].items():
    chunk=load(name,proof)
    manifest.append((name,len(chunk),proof))
    body.append(chunk)
print("已复核 "+str(len(manifest))+" 个更新文件",flush=True)
if sys.argv[1:]==["--check"]:sys.exit(0)
if not sys.platform.startswith("linux"):raise SystemExit("请在 Ubuntu 运行此更新")
if sys.argv[1:] not in ([],["--install-only"]):raise SystemExit("不支持该参数")
stream=io.BytesIO((json.dumps(manifest)+"\n").encode()+b"".join(body))
del body
sys.stdin=io.TextIOWrapper(stream,encoding="utf8")
__INSTALL_CODE__
if "--install-only" not in sys.argv:
    os.execv("/bin/bash",["bash",str(root/"start-linux.sh")])
'''

SH=r'''#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "$0")"
exec /usr/bin/python3 -B ./update_studio.py "$@"
'''

def main():
    base=(ROOT.parent/"DummyShare").resolve(strict=True)
    if base.parent!=ROOT.parent.resolve() or base.name!="DummyShare":raise RuntimeError("请检查已有共享目录")
    mirror=base/"DummyStudioX-1.2.0"
    meta=mirror/".dsx-mirror.json"
    if mirror.is_symlink() or mirror.resolve().parent!=base or meta.is_symlink():raise RuntimeError("拒绝外部路径")
    if mirror.exists() and not meta.is_file():raise RuntimeError("保留已有的同名目录")
    last=json.loads(meta.read_text("utf8")) if meta.is_file() else {}
    if last and last.get("app")!="Dummy Studio X":raise RuntimeError("不覆盖其他项目")
    files=dict(payload_files())
    entry=ENTRY.replace("__INSTALL_CODE__",DEPLOY)
    compile(entry,"update_studio.py","exec")
    scripts={"update_studio.py":entry.encode("utf8"),"更新并启动.sh":SH.encode("utf8")}
    previous={**last.get("files",{}),**last.get("scripts",{})}
    full={**files,**scripts}
    digests={k:hashlib.sha256(v).hexdigest() for k,v in full.items()}
    mirror.mkdir(exist_ok=True)
    for name,data in full.items():
        f=mirror/name
        if f.is_symlink() or mirror.resolve() not in f.resolve().parents:raise RuntimeError("路径异常")
        if f.exists() and hashlib.sha256(f.read_bytes()).hexdigest() not in (digests[name],previous.get(name)):
            raise RuntimeError("保留本地改动 "+name)
    description=dict(app="Dummy Studio X",version="1.2.0",files={k:digests[k] for k in files},scripts={k:digests[k] for k in scripts})
    for name,data in [*full.items(),(meta.name,json.dumps(description,indent=2,ensure_ascii=False).encode("utf8"))]:
        f=mirror/name
        f.parent.mkdir(exist_ok=True,parents=True)
        if f.is_file() and f.read_bytes()==data:continue
        with tempfile.NamedTemporaryFile(dir=f.parent,delete=False) as w:w.write(data)
        os.replace(w.name,f)
    subprocess.run([sys.executable,"-B",str(mirror/"update_studio.py"),"--check"],check=True)
    print(str(mirror),len(files),sum(len(v) for v in files.values()))
if __name__=="__main__":main()
