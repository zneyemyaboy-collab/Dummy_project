"""Rebuild a private copy. No vendor file, deployed firmware, or device is edited."""
from pathlib import Path
import shutil
import subprocess
import sys
import os
import hashlib
import json
import difflib
from motor_model import HERE,ROOT,REF,WORK,sha,write,source_check

SRC=WORK/'firmware-src'
OUT=WORK/'build'
BACKUP=HERE.parent/'rearm'
BASE=BACKUP/'REF-rest-hold.bin'
BIN=OUT/'Core-STM32F4-fw.bin'
CURRENT='82ae6112bb042584eaf81c32e05bd25705a90613c729671adfda1f0be7ae3a96'
def invoke(args,log):
    with (WORK/log).open('wb') as f:
        subst=os.environ.copy()
        toolchain=Path(os.environ['LOCALAPPDATA'])/'Programs/arm-gnu-toolchain/12.3/bin'
        subst['PATH']=str(toolchain)+os.pathsep+subst['PATH']
        p=subprocess.run(args,env=subst,stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,timeout=600)
    if p.returncode:
        print((WORK/log).read_text('utf8',errors='replace')[-1100:])
        p.check_returncode()
def base():
    assert __debug__ and sha(BASE)==CURRENT
    source_check()
    SRC.mkdir(exist_ok=True,parents=True)
    for d in ['UserApp','Robot','Core','Drivers','Middlewares','Bsp','startup','3rdParty','USB_DEVICE']:
        shutil.copytree(REF/d,SRC/d,dirs_exist_ok=True)
    for file in ['CMakeLists.txt','STM32F405RGTx_FLASH.ld']:
        shutil.copy2(REF/file,SRC/file)
    flags=['-G','Ninja','-S',str(SRC),'-B',str(OUT),'-DCMAKE_BUILD_TYPE=RelWithDebInfo',
           '-DDUMMY_STANDBY_POWER=ON','-DDUMMY_DIRECTED_IDLE_CAN=ON','-DDUMMY_RGB_RING=ON']
    invoke(['cmake',*flags],'base.cfg')
    invoke(['cmake','--build',str(OUT),'-j','3'],'base.log')
    print('binary',BIN.stat().st_size,sha(BIN),flush=True)
    assert sha(BIN)==CURRENT and BIN.read_bytes()==BASE.read_bytes()
    write(WORK/'base.json',dict(image=sha(BIN),source=sha(SRC/'Robot/instances/dummy_robot.cpp')))
if __name__=='__main__':
    base()
