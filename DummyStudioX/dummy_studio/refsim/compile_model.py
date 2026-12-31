"""在开发时或固定 Ubuntu 工作区部署时编译。桌面启动不调用编译器。"""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

HERE=Path(__file__).resolve().parent
TARGET=HERE/("dsx_ref.dll" if os.name=="nt" else "dsx_ref.so")

def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def build():
    cxx=shutil.which("g++")
    if not cxx:raise RuntimeError("缺少 g++，未编译离线模型")
    refs=json.loads((HERE/"manifest.json").read_text(encoding="utf-8"))["files"]
    for f in ("model.cpp","stream_controller.cpp","stream_controller.h"):
        if digest(HERE/f)!=refs[f]:raise RuntimeError("模型源文件与记录不一致")
    options=["-static","-static-libgcc","-static-libstdc++"] if os.name=="nt" else ["-fPIC"]
    with tempfile.TemporaryDirectory(prefix="ref-twin-",dir=str(HERE)) as d:
        lib=Path(d)/TARGET.name
        subprocess.run([cxx,"-shared","-O2","-std=c++14",*options,"-I.","model.cpp",
                        "stream_controller.cpp","-o",str(lib)],cwd=HERE,timeout=100,check=True)
        os.replace(lib,TARGET)
    (HERE/(TARGET.name+".sha256")).write_text(digest(TARGET),encoding="ascii")
    print(TARGET.name,TARGET.stat().st_size,digest(TARGET),flush=True)

if __name__=="__main__":build()
