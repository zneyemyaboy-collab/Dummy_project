"""Offline tests for restoring a previously sleeping rig after a top-board reset.

The camera code runs against a virtual filesystem and clocks. No real serial or
controller is opened. In particular a missing release marker may never request sleep.
"""
from contextlib import contextmanager
from types import SimpleNamespace as NS
from unittest import mock
import ast
import sys
import pytest
import idle_policy
import test_idle_policy as fake_rig
from tools.imitation import direct_boards as db


def _pm(cpu=1_600_000_000,kpu=800_000_000):
    def domain(freq):
        return NS(get_freq=lambda:freq,get_profile=lambda:0,get_governor=lambda:0)
    return NS(cpu=domain(cpu), kpu=domain(kpu))


def eval_top(expr, scope=None, files=(), pm=None, modules=None, saved=None):
    # Use the same on-board function that would be installed in RAM.
    power=NS(_profiles=saved,set_low_power=mock.Mock(side_effect=AssertionError("clock write attempted")))
    fake_modules={"standby_power":power,"mpp":NS(pm=pm or _pm())}
    fake_modules.update(modules or {})
    env=dict(scope or {})
    with mock.patch.dict(sys.modules,fake_modules),mock.patch("os.listdir",return_value=list(files)):
        exec(db._CODE,env)
        answer=eval(expr,env)
    power.set_low_power.assert_not_called()
    if '_LP_TOP_CLOSED' not in (scope or {}):assert '_LP_TOP_CLOSED' not in env
    else:assert env['_LP_TOP_CLOSED'] is scope['_LP_TOP_CLOSED']
    return answer


COLD="_direct_board_clock(False,'status',False,True)"

@pytest.mark.parametrize('failure',[
    {'scope':{'_LP_TOP_CLOSED':None}}, {'scope':{'_LP_TOP_CLOSED':False}},
    {'scope':{'_LP_TOP_CLOSED':1}}, {'scope':{'_CW_STATE':{}}},
    {'scope':{'_HUD':True}}, {'scope':{'_vs_lcd_on':True}},
    {'files':['dual_usb_wrist.marker']}, {'files':['offline_motion_test.enable']},
    {'files':['offline_motion_test.running']},
    {'pm':_pm(cpu=200_000_000)}, {'pm':_pm(kpu=100_000_000)},
    {'modules':{'dummy_controller':NS()}},
    {'modules':{'vision_service':NS(get_service=lambda:NS(status=lambda _:dict(state='RUNNING',thread_running=True)))}},
    {'saved':NS(confirmed=lambda:True)},
])
def test_no_read_only_exception_on_uncertain_state(failure):
    assert not eval_top(COLD,**failure).startswith('(')


@pytest.mark.parametrize('expr',[
    "_direct_board_clock(False,'status')",
    "_direct_board_clock(False,'wake',False,True)",
    "_direct_board_clock(False,'sleep',False,True)",
    "_direct_board_clock(True,'status',False,True)",
    "_direct_board_clock(False,'status',True,True)",
])
def test_no_writes_or_wrong_role_for_missing_flag(expr):
    assert not eval_top(expr).startswith('(')


def test_missing_marker_is_read_only_never_fabricated():
    expected=ast.literal_eval(eval_top(COLD))
    assert expected[1:]==(False, 'cold_top_readonly')
    assert ast.literal_eval(eval_top(COLD,scope={'_LP_TOP_CLOSED':True}))[1:]==(False,None)


@contextmanager
def fake_port(_port,_owner):
    yield object()


def top_status(monkeypatch,dualmode=True,spoof=None):
    boards=db.Boards()
    boards._verified=True
    boards._ports={'top':object()}
    boards._names={'top':'COM99'}
    boards._dual_usb=dualmode
    monkeypatch.setattr(db.ws,'_borrowed',fake_port)
    monkeypatch.setattr(db.ws,'_call',lambda repl,code,expr:eval_top(expr) if spoof is None else repr(spoof))
    return boards.read('top','status')


@pytest.mark.parametrize('cpu,kpu,low,dual',[
    (1_600_000_000,800_000_000,True,True),
    (200_000_000,800_000_000,False,True),
    (1_600_000_000,100_000_000,False,True),
    (1_600_000_000,800_000_000,False,False),
])
def test_reject_spoofed_return(monkeypatch,cpu,kpu,low,dual):
    with pytest.raises(RuntimeError):
        top_status(monkeypatch,dual,(((0,0,cpu),(0,0,kpu)),low,'cold_top_readonly'))


def test_after_reset_can_manually_wake_but_not_sleep(monkeypatch):
    top=top_status(monkeypatch)
    assert top['cold_top_readonly'] is True and top['low'] is False
    assert top['camera_closed'] is None
    class Rig:
        def __init__(self):
            self.wrist_low=True
            self.writes=[]
        def read(self,who,op='status'):
            if who=='top':
                assert op=='status'
                return top
            if op!='status':
                self.writes.append((who,op))
                self.wrist_low=op=='sleep'
            return {'low':self.wrist_low}
    rig=Rig()
    ref=fake_rig.FakeRef(power=1)
    result=idle_policy.switch(ref,rig,False)
    assert result['main']==0 and result['wrist']['low'] is False
    assert rig.writes==[('wrist','wake')]
    assert [e for e in ref.events if e.startswith('ref.set_standby')]==['ref.set_standby(False)']
    rig.writes.clear();ref.events.clear()
    with pytest.raises(idle_policy.IdlePolicyError):
        idle_policy.switch(ref,rig,True)
    assert not rig.writes and all('set_standby' not in e for e in ref.events)
    ref.flags=1
    with pytest.raises(idle_policy.SafetyCheckError):
        idle_policy.switch(ref,rig,False)

@pytest.mark.parametrize("missing",["board","op","camera_only","auth","cpu_hz","kpu_hz","clocks","camera_closed","cold_top_readonly"])
def test_incomplete_cold_evidence_must_not_authorise_wake(monkeypatch,missing):
    top=top_status(monkeypatch)
    del top[missing]
    ref=fake_rig.FakeRef(power=1)
    rig=fake_rig.FakeBoards(wrist_low=True)
    rig.on_read=lambda who,op:top if who=="top" else dict(low=True)
    with pytest.raises(idle_policy.StateValidationError):
        idle_policy.switch(ref,rig,False)
    assert not any('set_standby' in s for s in ref.events)
    assert not any('wake' in s for s in rig.events)
