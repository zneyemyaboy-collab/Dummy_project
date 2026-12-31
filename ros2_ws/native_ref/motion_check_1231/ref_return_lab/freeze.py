"""Traceability for an isolated bench build. Never copies an image to a live release folder."""
import json
from pathlib import Path
import shutil
from build_lab import HERE,WORK,ELF,IMAGE,PREV,RELEASE,digest,read,write,need,BASE_DIGEST

LABEL='REF-ReturnLab-NO-MOTOR-TX.elf'
DEST=HERE/'bench'
def snapshot():
    firmware=read(HERE/'firmware_audit.json')
    need(firmware['original_bin']==BASE_DIGEST and not firmware['hal_transmit_linked'],'unqualified image')
    need(firmware['elf_sha256']==digest(ELF) and firmware['bin_sha256']==digest(IMAGE),'artifact drift')
    need(b'REF_RETURN_LAB_1231 | SHADOW ONLY' in IMAGE.read_bytes(),'missing isolation marker')
    need(DEST.resolve()==DEST.absolute() and (DEST/LABEL).resolve()==(DEST/LABEL).absolute(),'output path alias')
    DEST.mkdir(exist_ok=True)
    shutil.copy2(ELF,DEST/LABEL)
    need(digest(DEST/LABEL)==digest(ELF),'export verification')
    (DEST/'README.md').write_text(
        '# REF 离线测试 ELF\n\n只用于调试符号和离线 CPU 仿真，不用于实机。电机 CAN 发送已封闭。'
        '不要用它替换现场固件。参见[完整说明](../README.md)。\n',encoding='utf8')
    files=[f for f in HERE.iterdir() if f.is_file() and f.suffix in
        ('.cpp','.h','.hpp','.py','.inc','.diff','.template','.html','.json') and f.name!='manifest.json']
    files.append(DEST/LABEL)
    data=dict(label=LABEL,kind='offline simulation only',motor_transport=False,
              firmware_sha256=firmware['bin_sha256'],evidence={f.relative_to(HERE).as_posix():digest(f) for f in sorted(files)})
    write(HERE/'manifest.json',data)

def verify():
    manifest=read(HERE/'manifest.json')
    need(manifest['kind']=='offline simulation only' and not manifest['motor_transport'],'wrong profile')
    for name,stamp in manifest['evidence'].items():
        p=HERE/name
        need(p.resolve().is_relative_to(HERE) and digest(p)==stamp,'invalid local evidence '+name)
    need(digest(DEST/LABEL)==read(HERE/'firmware_audit.json')['elf_sha256'],'wrong copy')
    print('Verified local evidence:',len(manifest['evidence']),'files; physical motor transport disabled.')

if __name__=='__main__':verify()
