"""Read-only REF check for the 2026-12-31 image. Never wakes, enables or moves."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import time
from datetime import datetime

HERE=Path(__file__).resolve().parent
REPO=HERE.parents[3]
sys.path[:0]=[str(REPO/'ros2_ws/src/dummy_driver'),str(REPO/'ros2_ws/idle_300')]
from dummy_driver.ref_native import usb_device, RefError
from dummy_driver.ref_switch import check_target
from dummy_driver.checks import delta_deg, six
import idle_guard

IMAGE_SHA='82ae6112bb042584eaf81c32e05bd25705a90613c729671adfda1f0be7ae3a96'
SN='2302680220005A504E413836'
UID='00200048 34335112 31393438'

def need(ok, why):
    if not ok:
        raise RuntimeError(why)

def guard():
    activity, reason=idle_guard.detect_robot_activity()[:2]
    paths=idle_guard.DEFAULT_PATHS
    need(not activity and not paths.paused_flag.exists() and not paths.stop_signal.exists(),
         '设备忙或守护已暂停，停止读取。'+reason)

def read_block(folder, name):
    # Fixed regions from the deployed ELF. No arbitrary address or CLI input.
    base, size={'vector':(0x08000000,256), 'tick':(0x08012fe4,128),
                'robot':(0x20003660,712), 'feedback':(0x2000023c,160)}[name]
    st=Path(os.environ['ProgramFiles(x86)'])/'STMicroelectronics/STM32 ST-LINK Utility/ST-LINK Utility/ST-LINK_CLI.exe'
    with tempfile.TemporaryDirectory(dir=folder) as tmp:
        p=Path(tmp)/'read.bin'
        cmd=[str(st),'-c','SN='+SN,'SWD','Freq=1800','HOTPLUG','-Q',
             '-r32','0x1FFF7A10','0xC','-Dump',hex(base),hex(size),p.relative_to(REPO).as_posix()]
        res=subprocess.run(cmd,cwd=REPO,stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT,timeout=15,creationflags=subprocess.CREATE_NO_WINDOW)
        log=' '.join(res.stdout.decode('ascii','replace').split())
        need(res.returncode==0 and all(v in log for v in
             (SN,'0x413','1024 Kbytes','HotPlug','0x1FFF7A10 : '+UID)), '未确认 REF 身份或 SWD 读取失败')
        raw=p.read_bytes()
        need(len(raw)==size,'SWD 短读')
        return raw

def state(folder):
    b=read_block(folder,'robot')
    d=read_block(folder,'feedback')
    def angles(off):
        return list(six(struct.unpack_from('<6f',b,off)))
    return dict(time=datetime.now().astimezone().isoformat(),enabled=b[372],mode=b[221],
                standby=b[256],stream=b[656],fault=b[657],watchdog=struct.unpack_from('<I',b,672)[0],
                finished=b[220],actual=angles(84),target=angles(108),speed=angles(344),
                lower=angles(432),upper=angles(456),
                diag=[struct.unpack_from('<5I2Bxx',d,j*24) for j in range(6)],
                glob=struct.unpack_from('<3IBxxx',d,144))

def check_stationary(dev):
    sample=dev.snapshot()
    sample.validate()
    dev.fresh(sample)
    need(not (sample.flags & 1),'主控已使能，只支持失能静态检查')
    return sample.q

def inspect():
    fw=(HERE/'REF-rest-hold.bin').read_bytes()
    need(hashlib.sha256(fw).hexdigest()==IMAGE_SHA,'本地固件校验不符')
    guard()
    paths=idle_guard.DEFAULT_PATHS
    work=REPO/'K230_Dummy_USB/build/rearm_1231/checks'
    work.mkdir(exist_ok=True, parents=True)
    with idle_guard.file_lock(paths.switch_lock,blocking=False), usb_device() as ref:
        guard()
        q=check_stationary(ref)
        standby=ref.power()
        need(standby in (0,1),'电源切换中')
        need(read_block(work,'vector')==fw[:256] and
             read_block(work,'tick')==fw[0x12fe4:0x12fe4+128],'在线固件指纹不符或 SWD 短时读错')
        rows=[]
        for _ in range(3):
            guard()
            row=state(work)
            sample=check_stationary(ref)
            need(row['enabled']==row['fault']==row['stream']==0 and row['standby']==standby==ref.power(),
                 '主控状态异常或读取不一致')
            need(delta_deg(row['actual'],sample)<=.05 and delta_deg(sample,q)<=.05,'USB/SWD 姿态不符或移动')
            if rows:
                for key in ('speed','target','lower','upper','mode'):
                    need(row[key]==rows[0][key],'多次 SWD 读取不一致')
            rows.append(row)
            time.sleep(.15)
        try:
            check_target(rows,True,sample)
            reason='静态检查通过。仍需独立的使能预检和现场授权。'
        except RefError as exc:
            reason=str(exc)
        print(json.dumps(dict(standby=standby,enabled=False,actual=sample,target=row['target'],
                              speeds=row['speed'],gate=reason),ensure_ascii=False))
        # This is a status record only, never a motion token.
        dest=work/('disabled-'+datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'.json')
        with dest.open('x',encoding='utf8') as f:
            json.dump(dict(status_only=True,samples=rows,reason=reason),f,ensure_ascii=False,indent=2)
        print(dest.relative_to(REPO))

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--read-ref',action='store_true',help='显式读取已失能的 REF。无唤醒、复位或电机功能。')
    if parser.parse_args().read_ref:
        inspect()
    else:
        print('只读检查未启动。没有访问硬件。')
