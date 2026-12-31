"""Build the no-output laboratory variant outside both production and the original lab tree."""
from logic_lab import HERE,OUT,ROOT,LAB,WORK,ARM,digest,save,read,need
import os
from pathlib import Path
import subprocess
import shutil
import difflib
import sys
import re

SOURCE=ROOT/'K230_Dummy_USB/build/ref_return_lab_1231/source'
BENCH=WORK/'veto'
SRC=BENCH/'source'
BUILD=BENCH/'arm'
ELF=BUILD/'Core-STM32F4-fw.elf'
IMAGE=ELF.with_suffix('.bin')
ORIGINAL=ROOT/'K230_Dummy_USB/firmware/dummy-ref-core-fw'
REL='Robot/instances/return_planner.cpp'

def make_source():
    base=read(LAB/'firmware_audit.json')
    need(BENCH.resolve()==BENCH.absolute() and SRC.resolve()==SRC.absolute() and BUILD.resolve()==BUILD.absolute(),'copy path alias')
    need(not BENCH.resolve().is_relative_to(ORIGINAL.resolve()),'invalid lab directory')
    for key,stamp in base['code'].items():
        source=SOURCE/key
        if not source.is_file():source=SOURCE/'Robot/instances'/key
        need(digest(source)==stamp,'prior build source drift: '+key)
    shutil.copytree(SOURCE,SRC,dirs_exist_ok=True)
    p=SRC/REL
    raw=p.read_text('utf8')
    s=raw.replace('#include "return_planner.hpp"','#include "return_planner.hpp"\n#include "motion_witness.hpp"')
    guard='hasAll(s) && at(s.measured,rest,.1f)'
    hold='!hasAll(s) || !at(s.measured,rest,.1f) ||'
    need(s.count(guard)==1 and s.count(hold)==1,'unrecognized verification code')
    s=s.replace(guard,guard+' && progressObserved(initial_,s.measured)')
    s=s.replace(hold,hold+' !progressObserved(initial_,s.measured) ||')
    p.write_text(s,encoding='utf8')
    shutil.copy2(HERE/'motion_witness.hpp',p.parent/'motion_witness.hpp')
    (HERE/'extra_veto.diff').write_text(''.join(difflib.unified_diff(raw.splitlines(True),s.splitlines(True),
        fromfile='isolated/return_planner.cpp',tofile='candidate/return_planner.cpp')),encoding='utf8')
    for key,stamp in base['code'].items():
        if key==REL or key=='return_planner.cpp':continue
        src=SRC/key
        if not src.is_file():src=SRC/'Robot/instances'/key
        need(digest(src)==stamp,'isolation altered '+key)
    need(digest(SOURCE/REL)==digest(LAB/'return_planner.cpp'),'original lab changed')

def compile_image():
    make_source()
    env=os.environ.copy()
    env['PATH']=str(ARM)+os.pathsep+env['PATH']
    cmds=[['cmake','-G','Ninja','-S',str(SRC),'-B',str(BUILD),'-DCMAKE_BUILD_TYPE=RelWithDebInfo',
           '-DDUMMY_STANDBY_POWER=ON','-DDUMMY_DIRECTED_IDLE_CAN=ON','-DDUMMY_RGB_RING=ON'],
          ['cmake','--build',str(BUILD),'-j','3']]
    for i,cmd in enumerate(cmds):
        log=BENCH/f'build_{i}.log'
        with log.open('wb') as f:
            r=subprocess.run(cmd,cwd=ROOT,env=env,stdout=f,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,timeout=720)
        if r.returncode:
            print(log.read_text('utf8',errors='replace')[-1240:])
            r.check_returncode()
    nm=subprocess.check_output([ARM/'arm-none-eabi-nm.exe','-S','--defined-only',ELF]).decode('ascii','replace')
    need('HAL_CAN_AddTxMessage' not in nm and 'TrySendIdleAngle' not in nm,'forbidden TX path')
    need('ref_return_lab_marker' in nm and 'NO MOTOR CAN TX'.encode() in IMAGE.read_bytes(),'missing test profile')
    need('DREF_RETURN_LAB=1' in (BUILD/'build.ninja').read_text('utf8'),'non-lab configuration')
    need((SRC/'Core/Src/can.c').read_text('utf8').count('CAN_MODE_SILENT')==2,'CAN mode')
    ident=read(LAB/'firmware_audit.json')
    need(digest(IMAGE)!=ident['bin_sha256'],'no additional veto linked')
    need(digest(ORIGINAL/'Robot/instances/dummy_robot.cpp')==read(HERE.parent/'rearm/validation.json')['files']
          ['K230_Dummy_USB/firmware/dummy-ref-core-fw/Robot/instances/dummy_robot.cpp'],'production drift')
    out=dict(profile='BENCH ONLY - NO MOTOR CAN TRANSPORT',deployed=False,
       sha256=digest(IMAGE),elf_sha256=digest(ELF),bytes=IMAGE.stat().st_size,old_lab=ident['bin_sha256'],
       change=digest(HERE/'extra_veto.diff'),witness=digest(HERE/'motion_witness.hpp'),hal_tx_linked=False,both_can_silent=True,
       warnings=[x.split('warning:')[-1].strip() for x in log.read_text('utf8',errors='ignore').splitlines() if 'warning:' in x])
    save(OUT/'veto_build.json',out)
    print('isolated additional veto',out)

def select():
    # Bind only the paths used by the local CPU emulator; never touch a debugger transport.
    sys.path.insert(0,str(LAB))
    import arm_replay,arm_integration
    r=read(OUT/'veto_build.json')
    need(digest(ELF)==r['elf_sha256'] and digest(IMAGE)==r['sha256'] and not r['deployed'],'reviewed lab image mismatch')
    arm_replay.ELF=ELF
    arm_replay.IMAGE=IMAGE
    arm_integration.ELF=ELF
    arm_integration.IMAGE=IMAGE
    arm_integration.WORK=BENCH
    return r

if __name__=='__main__':compile_image()
