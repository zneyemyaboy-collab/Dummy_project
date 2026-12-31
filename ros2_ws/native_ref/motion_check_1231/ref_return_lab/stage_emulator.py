"""Stage one pinned, local, host-only emulator wheel. No installer, network or permanent PATH edits."""
from pathlib import Path
import argparse
import zipfile
import shutil
from build_lab import protect,digest,need
from arm_replay import TOOL, PACKAGE, PIN
def prepare(path):
    protect()
    need(path.is_file() and digest(path)==PIN,'wrong emulator wheel')
    need(TOOL.resolve()==TOOL.absolute(),'emulator destination is an alias')
    TOOL.mkdir(exist_ok=True)
    dest=TOOL/PACKAGE
    need(dest.resolve()==dest.absolute(),'unsafe wheel path')
    if path.resolve()!=dest.resolve():shutil.copy2(path,dest)
    need(digest(dest)==PIN,'wheel verification failed')
    with zipfile.ZipFile(dest) as archive:
        for item in archive.infolist():
            if item.is_dir() or not item.filename.startswith(('unicorn/','unicorn-2.1.4.dist-info/')):continue
            p=TOOL/item.filename
            need(p.resolve().is_relative_to(TOOL) and p.resolve()==p.absolute(),'unexpected path')
            p.parent.mkdir(exist_ok=True,parents=True)
            p.write_bytes(archive.read(item))
    print('Local emulator files verified and staged in',TOOL)
if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('wheel',type=Path)
    prepare(ap.parse_args().wheel)
