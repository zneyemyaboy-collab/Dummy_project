"""Offline replay of the preparation step. The serial ports, clocks and chip check are fakes."""
import sys, json, types, time, hashlib
from pathlib import Path
from unittest.mock import patch
base=Path(__file__).resolve().parents[3]
root=base/'K230_Dummy_USB'
sys.path[:0]=[str(root),str(root/'tests')]
from test_dual_usb import DualUsbTestCase
from tools.imitation import cameras
hist=root/'build/dualcdc_1230'
def load_saved(name):
    p=hist/name
    mod=types.ModuleType('old_'+name.replace('.','_'))
    mod.__file__=str(p)
    sys.modules[mod.__name__]=mod
    exec(compile(p.read_bytes(),str(p),'exec'),mod.__dict__)
    return mod
def run(mod,role,closed):
    setup=DualUsbTestCase()
    setup.setUp()
    try:
        board=setup.top_board if role=='top' else setup.wrist_board
        if closed is not None:board.globals['_LP_TOP_CLOSED']=closed
        board.sys_modules['standby_power']=types.SimpleNamespace(_profiles=None)
        opts=dict(sync_clock=True,legacy_jpeg=True,preview_only=True)
        if mod.__file__.endswith('.orig'):
            client=mod.CamTopClient(board.port,'COMFAKE',**opts)
            port=setup._serial_factory(board.port)
        else:
            client=mod.CamTopClient(board.port,usb_role=role,**opts)
            port=client._open_repl()
        try:
            with patch.object(mod,'detect_hardware_ports',return_value=types.SimpleNamespace(cam_top_ctrl='COMFAKE',cam_top_otg=board.port)):
                client._prepare_preview(port)
            verdict='pass'
        except RuntimeError as e:
            verdict='blocked'
        finally:port.close()
        return dict(role=role,last_release=closed,verdict=verdict,soft_refreshes=board.soft_reset_count,checks=len(setup.verified_calls),max_line_bytes=board.max_repl_line_len)
    finally:setup.tearDown()

if __name__=='__main__':
    rows={}
    for tag,mod in [('prior_single',load_saved('cameras.py.orig')),('first_dual',load_saved('cameras.py.first')),('current',cameras)]:
        rows[tag]=dict(sha256=hashlib.sha256(Path(mod.__file__).read_bytes()).hexdigest(),cases=[])
        for role in (['top'] if tag=='prior_single' else ['top','wrist']):
            for state in (True,False,None):
                e=run(mod,role,state)
                rows[tag]['cases'].append(e)
                print(tag,role,state,e['verdict'],e['soft_refreshes'],e['checks'],e['max_line_bytes'])
    out=Path(__file__).with_name('replay.json')
    out.write_text(json.dumps(rows,indent=2),encoding='utf8')
    assert [rows[t]['cases'][0]['soft_refreshes'] for t in rows]==[1,0,1]
    for e in rows['current']['cases']:
        assert (e['verdict']=='blocked')==(e['last_release'] is False)
        assert e['soft_refreshes']==int(e['last_release'] is True and e['role']=='top')
        assert e['checks']==1+e['soft_refreshes']
