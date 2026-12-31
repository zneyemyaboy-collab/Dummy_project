"""Reproducible, isolated build of the REF shadow controller. No flashing, USB or serial I/O."""
from pathlib import Path
import argparse
import difflib
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
K = ROOT / "K230_Dummy_USB"
FW = K / "firmware/dummy-ref-core-fw"
PREV = HERE.parent / "startup"
RELEASE = HERE.parent / "rearm"
WORK = K / "build/ref_return_lab_1231"
SRC = WORK / "source"
OUT = WORK / "arm"
IMAGE = OUT / "Core-STM32F4-fw.bin"
ELF = IMAGE.with_suffix(".elf")
ARM = Path(os.environ.get("LOCALAPPDATA","")) / "Programs/arm-gnu-toolchain/12.3/bin"
BASE_DIGEST = "82ae6112bb042584eaf81c32e05bd25705a90613c729671adfda1f0be7ae3a96"
FILES = ['UserApp','Robot','Core','Drivers','Middlewares','Bsp','startup','3rdParty','USB_DEVICE']
FLAGS = ["-DCMAKE_BUILD_TYPE=RelWithDebInfo","-DDUMMY_STANDBY_POWER=ON",
         "-DDUMMY_DIRECTED_IDLE_CAN=ON","-DDUMMY_RGB_RING=ON"]

def need(ok, why):
    if not ok:
        raise RuntimeError(why)

def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def read(p):
    return json.loads(p.read_bytes())

def write(p, data):
    p.write_text(json.dumps(data, ensure_ascii=False, indent=2)+"\n", encoding="utf8")

def protect():
    need(WORK.resolve() == ROOT/"K230_Dummy_USB/build/ref_return_lab_1231", "unexpected build root")
    for p in (WORK,SRC,OUT):
        need(p.resolve()==p.absolute() and p.resolve().is_relative_to(WORK), "build path alias")
    need(FW.resolve()!=SRC.resolve() and not SRC.resolve().is_relative_to(FW.resolve()), "wrong source")
    need(digest(RELEASE/"REF-rest-hold.bin")==BASE_DIGEST, "installed image provenance")
    sources=read(RELEASE/"validation.json")["files"]
    for key,value in sources.items():
        if key.startswith(("K230_Dummy_USB/firmware/","ros2_ws/src/")):
            need(digest(ROOT/key)==value,"reviewed source changed: "+key)
    need(digest(PREV/"rest_start.h")==read(PREV/"candidate_build.json")["overlay"],"previous bounds changed")
    WORK.mkdir(parents=True,exist_ok=True)

def env():
    values=os.environ.copy()
    if ARM.exists():
        values["PATH"]=str(ARM)+os.pathsep+values["PATH"]
    return values

def run(args, logfile):
    with (WORK/logfile).open("wb") as log:
        result=subprocess.run(args,cwd=ROOT,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,
                              env=env(),timeout=660)
    if result.returncode:
        print((WORK/logfile).read_text("utf8",errors="replace")[-2200:],file=sys.stderr)
        result.check_returncode()

def configure(tag):
    run(["cmake","-G","Ninja","-S",str(SRC),"-B",str(OUT),*FLAGS],tag+".cfg")
    run(["cmake","--build",str(OUT),"-j","3"],tag+".log")

def baseline():
    protect()
    SRC.mkdir(parents=True,exist_ok=True)
    for name in FILES:
        shutil.copytree(FW/name,SRC/name,dirs_exist_ok=True)
    for name in ("CMakeLists.txt","STM32F405RGTx_FLASH.ld"):
        shutil.copy2(FW/name,SRC/name)
    # Only files added by a previous overlay in this isolated tree.
    for p in [SRC/"Robot/instances"/name for name in ADDED]:
        if p.exists():
            need(p.resolve().parent==(SRC/"Robot/instances").resolve() and p.is_file(),"bad overlay path")
            p.unlink()
    configure('base')
    need(digest(IMAGE)==BASE_DIGEST and IMAGE.read_bytes()==(RELEASE/'REF-rest-hold.bin').read_bytes(),
         "standalone baseline did not reproduce installed BIN")
    write(WORK/"base.json",{"sha256":digest(IMAGE),"bytes":IMAGE.stat().st_size})
    print("Verified baseline",digest(IMAGE),IMAGE.stat().st_size)

ADDED=("rest_start.h","return_planner.hpp","return_planner.cpp","return_shadow.hpp","return_shadow.cpp")

def build_stage():
    import overlay
    protect()
    need(read(WORK/'base.json')['sha256']==BASE_DIGEST,"no clean baseline")
    overlay.materialize()
    configure('shadow')
    need(b'REF_RETURN_LAB_1231 | SHADOW ONLY' in IMAGE.read_bytes(),"missing lab marker")
    print("Isolated ARM image",IMAGE.stat().st_size,digest(IMAGE),flush=True)

def execute():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('action',nargs='?',choices=['all','build','test','check'],default='check',
                    help='all = 场外重建和离线验收；build = 仅构建；test = 现有测试构建复测；check = 仅读取结果。')
    action=ap.parse_args().action
    need(__debug__,"Do not use Python -O")
    if action in ('build','all'):
        baseline()
        build_stage()
    if action in ('test','all'):
        import verify_image, test_lab, arm_replay, arm_integration
        verify_image.verify()
        test_lab.main()
        arm_replay.run_events()
        arm_integration.main()
    if action in ('check','test','all'):
        import audit_bundle
        audit_bundle.verify(action!='check')
        import freeze
        if action!='check':
            import report
            report.render()
            freeze.snapshot()
        freeze.verify()
if __name__=='__main__':
    execute()
