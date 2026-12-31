"""Mock 设备，验证只允许独立切换两块 K230 时钟。"""
from types import SimpleNamespace as NS
from unittest.mock import Mock
import sys
import pytest
from tools.imitation.camera_power import _CODE


def fake(monkeypatch):
    pm=NS(cpu=Mock(),kpu=Mock())
    pm.cpu.get_profile.return_value=0
    pm.cpu.get_governor.return_value=0
    pm.cpu.get_freq.return_value=1600000000
    pm.kpu=pm.cpu
    snapshot=NS(flags=0,state=0,fault=0,reply_age_ms=255,timestamp_us=15)
    auth=dict(motion_armed=False,maintenance_armed=False)
    ctl=NS(state='READY',protocol=NS(profile='stream_power',descriptor_verified=True),
           authorization_status=lambda log:auth)
    power=NS(_profiles=None)
    def transition(low,closed):
        assert closed
        power._profiles=NS(confirmed=lambda:True) if low else None
        return True
    power.set_low_power=Mock(side_effect=transition)
    def imp(name,*args):
        return {'sys':NS(modules={}), 'os':NS(listdir=lambda path:[]),
                'dummy_stream':NS(read_state=lambda obj:snapshot),
                'dummy_controller':NS(get_controller=lambda:ctl,robot=lambda:None),
                'standby_power':power,'mpp':NS(pm=pm)}[name]
    scope={'_LP_TOP_CLOSED':True,'__builtins__':dict(vars(__import__('builtins')),__import__=imp)}
    exec(_CODE,scope)
    return scope['_camera_clock_only'],scope,auth,snapshot,power


@pytest.mark.parametrize('wrist',[False,True])
def test_sleep_wake_and_status_only(monkeypatch,wrist):
    query,scope,auth,snapshot,power=fake(monkeypatch)
    assert query(wrist,'status').startswith('(')
    power.set_low_power.assert_not_called()
    assert query(wrist,'sleep').startswith('(')
    assert query(wrist,'sleep').startswith('(')
    power.set_low_power.assert_called_once_with(True,True)
    assert query(wrist,'wake').startswith('(')
    assert power.set_low_power.call_count==2
    assert query(wrist,'invalid')=='DENIED'


def test_interlocks_reject_activity(monkeypatch):
    q,scope,auth,s,p=fake(monkeypatch)
    scope['_LP_TOP_CLOSED']=False
    assert q(False,'sleep').startswith('NOT_READY')
    s.flags=1
    assert q(True,'sleep').startswith('NOT_READY')
    s.flags=0
    auth['motion_armed']=True
    assert q(True,'sleep').startswith('NOT_READY')
    auth['motion_armed']=False
    scope['_CW_STATE']={}
    assert q(True,'sleep').startswith('NOT_READY')
    p.set_low_power.assert_not_called()
