"""只用本地记录与模拟对象。禁止在测试中打开 USB。"""
import ast
from contextlib import contextmanager
from datetime import datetime
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest import mock

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import pose_read as p
import display_pose as ui
from dummy_driver.checks import Frame, REST
from dummy_driver.ref_switch import check_target, RefError

REC = json.loads(next(HERE.glob('measurement_*.json')).read_bytes())


@pytest.fixture(autouse=True)
def no_device(monkeypatch):
    monkeypatch.setattr(p, 'usb_device', mock.Mock(side_effect=AssertionError('hardware forbidden')))


def allowed_by_installed_rule(q):
    # Isolate the angle comparison only, in memory, never pass a device.
    if not all(math.isfinite(x) for x in q):
        return False
    snapshots = [dict(mode=2, enabled=0, standby=0, stream=0, fault=0, watchdog=0,
                       speed=[.5]*3+[1.5]*3, target=REST, actual=q,
                       diag=[[0,0,j,5000,0,1,0] for _ in range(6)]) for j in (5,6)]
    try:
        check_target(snapshots,True,q)
    except RefError:
        return False
    return True


def test_boundaries_match_production():
    p.confirm_sources()
    for i,(lo,hi) in enumerate(p.WINDOWS):
        for value in (lo-.0001, lo, lo+.0001, (lo+hi)/2, hi-.0001,hi,hi+.0001):
            q = list(REST)
            q[i] = value
            assert allowed_by_installed_rule(q) == all(a['inside'] for a in p.positions(q))
    for sample in REC['rows']:
        assert [a['axis'] for a in p.positions(sample['q']) if not a['inside']] == ['J1','J4','J5','J6']
        assert not allowed_by_installed_rule(sample['q'])


def test_no_sensor_coordinates_or_motion_functions():
    for f in (HERE/'pose_read.py',HERE/'display_pose.py'):
        src=ast.parse(f.read_text(encoding='utf8'))
        for call in ast.walk(src):
            if not isinstance(call,ast.Call):
                continue
            func=call.func
            if isinstance(func,ast.Name) and func.id=='usb_device':
                assert not call.args and not call.keywords
            if isinstance(func,ast.Attribute) and isinstance(func.value,ast.Name) and func.value.id=='ref':
                assert func.attr in ('power','snapshot','counters','fresh')


class Dummy:
    def __init__(self, **kw):
        self.fields = dict(tick=1,seq=0,flags=0,state=0,fault=0,age_ms=8,q=REST)
        self.rtt_ms=kw.pop('rtt_ms',1.)
        self.power_state=kw.pop('power',1)
        self.counts=kw.pop('counters',(0,0))
        self.fields.update(kw)

    def power(self):
        return self.power_state

    def counters(self):
        return self.counts

    def fresh(self,s):
        if s.age_ms+self.rtt_ms >=25:
            raise RefError('stale')

    def snapshot(self):
        self.fields['tick']=(self.fields['tick']+100000)&0xffffffff
        return Frame(**self.fields)


class Stop:
    def __init__(self):
        self.active=True

    def is_set(self):
        return not self.active

    def wait(self,_):
        return self.is_set()


def invoke(fake, show, stop=None):
    @contextmanager
    def reader():
        try:
            yield fake
        finally:
            fake.closed=True
    try:
        p.collect(stop or Stop(),3,show,reader,lambda:None)
    finally:
        assert fake.closed


@pytest.mark.parametrize('fields',[
    dict(flags=1),dict(flags=2),dict(fault=1),dict(state=2),dict(age_ms=25),
    dict(age_ms=15,rtt_ms=10),dict(rtt_ms=math.nan),dict(q=[math.inf]*6),
    dict(q=(1,2,3)),dict(power=0),dict(power=2),dict(counters=(1,0)),dict(counters=(0,1)),
])
def test_invalid_feedback_closes_without_publication(fields):
    rows=[]
    with pytest.raises((ValueError,RefError,RuntimeError)):
        invoke(Dummy(**fields),rows.append)
    assert not rows


def test_wake_midway_aborts_and_close_releases_device():
    d,rows=Dummy(),[]
    def change(row):
        rows.append(row)
        d.power_state=0
    with pytest.raises(RuntimeError):
        invoke(d,change)
    assert len(rows)==1
    stop=Stop()
    def receive(row):
        stop.active=False
    invoke(Dummy(),receive,stop)


def test_guard_blocks_conflict_or_pause(monkeypatch):
    monkeypatch.setattr(p.idle_guard,'detect_robot_activity',lambda:(True,'busy'))
    with pytest.raises(RuntimeError):
        with p.reader():
            pass
    p.usb_device.assert_not_called()


def test_logged_stats_and_picture():
    stats=p.summarize(REC['rows'])
    assert stats==REC['summary'] and stats['disabled']
    assert len(REC['rows'])==100 and stats['max_age_plus_rtt_ms']<25
    assert stats['axes'][4]['excess']==.0169
    assert stats['axes'][4]['span']==0.
    assert not stats['within_trajectory_limits']
    for q in (REST,REC['rows'][-1]['q'],(-170.,-75.,180.,180.,120.,720.)):
        row=dict(REC['rows'][-1],q=q)
        for i,a in enumerate(p.positions(q)):
            low,high,target,value=ui.gauge(a,i,625,925)
            assert 625<=low<=target<=high<=925
            assert 625<=value<=925
        assert ui.picture(row,live=True,detail='读数').size==(ui.W,ui.H)
    assert ui.picture(None,live=True,detail='已中止').size==(ui.W,ui.H)


def test_controller_time_wrap_and_invalid_ticks():
    d=Dummy(tick=0xffffffff-140000)
    rows=[]
    invoke(d,rows.append)
    assert rows[0]['tick']>rows[1]['tick']
    d=Dummy()
    s=d.snapshot()
    d.fields['tick']=1
    with pytest.raises(ValueError):
        p.observation(d,s)
