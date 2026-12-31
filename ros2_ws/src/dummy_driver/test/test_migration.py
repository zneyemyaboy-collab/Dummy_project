"""Windows 或 Ubuntu 均可跑的离线测试。不会打开串口或 USB。"""
import math
from pathlib import Path
import sys
from types import SimpleNamespace as Obj
from xml.etree import ElementTree
import pytest

PKG=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(PKG))
from dummy_driver.checks import (Frame,REST,HOME,bounds,validate_points,in_range,
                                 tolerances,within)
from dummy_driver.observation import recordings,display_sample
from dummy_driver.port_identity import resolve_wrist


def test_names():
    p=PKG.parent/'dummy_moveit_config/config/dummy_v2_k230.srdf'
    srdf=ElementTree.parse(p).getroot()
    model=ElementTree.parse(PKG.parent/'dummy_description/urdf/dummy_v2b_k230.urdf').getroot()
    assert srdf.get('name') == model.get('name')
    values={s.get('name'):[math.degrees(float(j.get('value'))) for j in s.findall('joint')]
            for s in srdf.findall('group_state')}
    assert values['resting']==pytest.approx(REST)
    assert values['home']==pytest.approx(HOME)
    assert values['observation'][2]==pytest.approx(107.5)


def test_uid():
    def port(name,sn,channel):
        return Obj(device=name,description='CH342',hwid='MI_'+channel,vid=0x1a86,
                   pid=0x55d2,serial_number=sn)
    a=port('COM9','5C38089142','00')
    wrist=port('COM11','5C38089142','02')
    b=port('COM12','5C78108979','02')
    assert resolve_wrist('auto',[b,wrist,a])=='COM11'
    for selection,items in [('auto',[b,a]),('COM9',[wrist,a]),('auto',[wrist,wrist])]:
        with pytest.raises(ValueError):resolve_wrist(selection,items)


def test_limits():
    assert bounds(REST)[1][0]==-75 and bounds(REST)[2][1]==180
    assert not in_range([0,-77.8,182,0,0,0])
    validate_points([0,.5],[REST,[0,-74,179,0,0,0]],REST,.5,20,80)
    with pytest.raises(ValueError):
        validate_points([0,30],[HOME,REST],HOME,.5,20,80)


@pytest.mark.parametrize("t,q",[
    ([0.,0.],[REST,REST]),
    ([0.,.05],[REST,[1.2,-75,180,0,0,0]]),
    ([0.,.1,.2],[REST,[1,-75,180,0,0,0],REST]),
    ([0.,1.],[REST,[math.nan,-75,180,0,0,0]]),
    ([0.],[HOME]), ([0.],[[1,-75,180,0,0,0]])])
def test_invalid_goals(t,q):
    with pytest.raises(ValueError):
        validate_points(t,q,REST,.5,20,80)


def test_sequence_wrap_and_flags():
    last=Frame(2**32-5,65535,3,1,0,8,HOME)
    Frame(1,0,3,1,0,8,HOME).validate(last,running=True,motion=True)
    for data in [(1,3,3,1,0,8),(1,0,3,1,0,25),(1,0,3,1,1,8),
                 (1,0,2,1,0,8),(1,0,11,1,0,8),(1,0,19,1,0,8),
                 (1,0,35,1,0,8),(2**32-5,0,3,1,0,8)]:
        with pytest.raises(ValueError):
            Frame(*data,HOME).validate(last,running=True,motion=True)


def test_record():
    series=list(recordings(PKG/'data/rest_record.json'))
    assert len(series)==193
    assert series[-1][0]==pytest.approx(3.201)
    q,why=display_sample(series[0][1])
    assert why=='LIMIT' and q[1]==pytest.approx(math.radians(-78.067))
    assert display_sample(series[-1][1])[1]==''
    with pytest.raises(ValueError):display_sample(dict(series[0][1],rtt_ms=40))
    with pytest.raises(ValueError):display_sample(series[0][1],series[0][1]['tick_us'])


def test_tolerance():
    override=Obj(name='j6',position=math.radians(.1),velocity=0.,acceleration=0.)
    t=tolerances([override],.5)
    assert within(HOME,HOME,t)
    assert not within(HOME,[0.,0.,90.,0.,0.,.3],t)


def test_no_embedded_unlock_or_enable():
    for f in (PKG/'dummy_driver').glob('*.py'):
        contents=f.read_text(encoding='utf8')
        assert not any(k in contents for k in ('robot_enable(','.arm_motion(','I_UNDERSTAND_MOTION','\\x03\\x03'))
