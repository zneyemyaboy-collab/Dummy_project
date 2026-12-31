"""A/B measurement with the unmodified, pre-change Python modules; read-only capture."""
from pathlib import Path
import sys,hashlib,importlib.util,importlib.machinery
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'K230_Dummy_USB'),str(ROOT/'ros2_ws/src/dummy_driver'),str(ROOT/'ros2_ws/native_ref')]
def original(name,expected):
    p=ROOT/'K230_Dummy_USB/build/wifi_check_1230'/(name.split('.')[-1]+'.py.orig')
    if hashlib.sha256(p.read_bytes()).hexdigest()!=expected: raise RuntimeError('original changed')
    loader=importlib.machinery.SourceFileLoader(name,str(p))
    mod=importlib.util.module_from_spec(importlib.util.spec_from_loader(name,loader))
    sys.modules[name]=mod
    loader.exec_module(mod)
    return mod
if __name__=='__main__':
    from tools import imitation
    import workbench
    imitation.cameras=original('tools.imitation.cameras','ec41dd7a799f3ead7177fa7122144054eb56b410183e5b480d26c6a8e184d481')
    workbench.wrist_stream=original('workbench.wrist_stream','6739f07da1bbc57c22e78bb4ebf4b8e8a098e24de2105351c2a4b2ecded663bf')
    import live_feed
    raise SystemExit(live_feed.main())
