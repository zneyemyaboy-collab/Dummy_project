"""Read-only proof and failure injection for the PC driver. Never opens a device."""
from dataclasses import replace
import json
import math
from pathlib import Path
import struct
import sys

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parent))
from twin import Model, ROOT
from dummy_driver.checks import REST, NAMES
from dummy_driver.ref_native import (Device, SERIAL, CRC, pack_position, decode,
                                      validate_request, RefError)
from dummy_driver.ref_motion import (run, Plan, Cancelled, GoalTimeout, idle_errors)


def goal():
    points = [[.5*(1-math.cos(math.pi*i/20)),*REST[1:]] for i in range(21)]
    return Plan.from_dict(dict(names=list(NAMES),seconds=[i*.05 for i in range(21)],
                               degrees=points,path_deg=[1.5]*6,goal_deg=[.1]*6,settle_s=2.))


@pytest.fixture
def model():
    m=Model()
    try:
        yield m
    finally:
        m.close()


def ack(*_):
    pass


def change(m,ep,fn):
    m.intercept=lambda n,b:fn(b) if n==ep else b


def test_cpp_controller_roundtrip(model):
    dev=model.device()
    result=run(dev,goal(),ack)
    assert abs(result['final_deg'][0]-1.)<.02
    assert result['commands']>=50 and result['peak_error_deg']<.2
    assert model.calls.count(336)==model.calls.count(341)==1
    assert set(model.calls)=={0,1,336,337,338,339,340,341,342,343,349,350,351}
    assert dev.snapshot().state==0 and dev.counters()==(0,0)
    with pytest.raises(RefError):
        run(dev,goal(),ack)
    assert model.calls.count(336)==1


def test_crosscheck_canmv(model):
    sys.path.insert(0,str(ROOT/'K230_Dummy_USB/canmv'))
    import dummy_fibre as fibre
    import dummy_stream as ds
    import dummy_interface as di
    dev=model.device()
    proto=fibre.FibreProtocol(None)
    proto._set_profile(di.PROFILE_RING)
    proto.descriptor_verified=True
    proto.interface_json_crc=CRC
    proto.sequence_counter=dev._seq
    tx=dev.exchange
    frames=[]
    def verify(packet):
        _,ep,n=struct.unpack_from("<HHH",packet)
        assert proto.build_request(ep&32767,packet[6:-2],n)[1]==packet
        result=tx(packet)
        if ep&32767 in (342,343):
            r=ds.unpack_state(result[2:])
            assert r.joints==decode(result[2:]).q
            frames.append(r)
        return result
    dev.exchange=verify
    run(dev,goal(),ack)
    assert len(frames)>50
    for i in (0,129,65535):
        for q in (REST,(1.,2.,90.,-120.,15.,-700.5)):
            assert pack_position(i,q)==bytes(ds.pack_command(i,q,[0.]*6))


def test_observation_cannot_send(model):
    dev=Device(model.exchange,clock=model.now,sleep=model.sleep)
    dev.verify()
    dev.snapshot()
    with pytest.raises(RefError):
        run(dev,goal(),ack)
    assert not set(model.calls)&set(range(336,343))
    for ep in (6,7,8,298,302,303,304,336,341,342,351,352):
        with pytest.raises(RefError):
            validate_request(ep,b'',0,False)
    for ep in (6,7,8,298,302,303,304,352):
        with pytest.raises(RefError):
            validate_request(ep,b'',0,True)


@pytest.mark.parametrize("ep",[0,1])
def test_unknown_firmware_or_device(model,ep):
    change(model,ep,lambda b:b[:-1]+bytes([b[-1]^1]))
    with pytest.raises(RefError):
        model.device()
    assert set(model.calls)<={0,1}


@pytest.mark.parametrize("mode",["disabled","busy","stale","angle","motion","power","latency"])
def test_block_before_writes(model,mode):
    dev=model.device()
    def bad(resp):
        buf=bytearray(resp)
        if mode=="disabled":buf[8]&=254
        if mode=="busy":buf[8]|=2
        if mode=="motion":buf[9]=0
        if mode=="stale":buf[28]=25
        if mode=="angle":buf[13:16]=(-778481).to_bytes(3,"little",signed=True)
        if mode=="latency":model.sleep(.03)
        if mode=="power":buf[2]=1
        return bytes(buf)
    change(model,351 if mode=="power" else 343,bad)
    with pytest.raises(RefError):
        run(dev,goal(),ack)
    assert set(model.calls)<={0,1,343,349,350,351}


def test_real_record_not_authorized():
    from dummy_driver.checks import Frame
    path=ROOT/'ros2_ws/migration_20261230/native_precheck.json'
    for row in json.loads(path.read_text(encoding='utf8'))["received"]:
        fields={k:row[k] for k in Frame.__dataclass_fields__}
        reasons=idle_errors(Frame(**fields),row['rtt'])
        assert '当前失能' in reasons and '位置越限' in reasons


@pytest.mark.parametrize("name",["past","duplicate","nonfinite","range","velocity","start","end","speed"])
def test_invalid_trajectory(model,name):
    data=goal().as_dict()
    if name=="past":data["seconds"][0]=-.1
    if name=="duplicate":data["seconds"][1]=0
    if name=="nonfinite":data['degrees'][1][0]=math.nan
    if name=="range":data['degrees'][0][1]=-76
    if name=="velocity":data["degrees"][7][0]=2.
    if name=="start":data["degrees"][0][0]=.1
    if name=="end":data["degrees"][-1][0]=.93
    if name=="speed":data["seconds"]=[v*.1 for v in data["seconds"]]
    with pytest.raises(ValueError):
        Plan.from_dict(data)
    assert not model.calls


@pytest.mark.parametrize("failure",["ack","reply","wrong_seq","clamp","stale","fault","disabled","timeout","drop"])
def test_live_packet_fault(model,failure):
    dev=model.device()
    def bad(resp):
        data=bytearray(resp)
        if failure=="ack":data[0]^=1
        if failure=="reply":data.pop()
        if failure=="wrong_seq":data[6]^=1
        if failure=="clamp":data[8]|=8
        if failure=="stale":data[28]=25
        if failure=="fault":data[31]=3
        if failure=="disabled":data[8]&=254
        if failure=="timeout":model.sleep(.08)
        if failure=="drop":raise OSError("transport lost")
        return bytes(data)
    change(model,342,bad)
    with pytest.raises((RefError,ValueError,OSError)):
        run(dev,goal(),ack)
    assert model.calls.count(342)==1 and model.calls.count(341)==1
    assert not dev.engaged


def test_begin_ack_lost_no_resubmit(model):
    dev=model.device()
    change(model,336,lambda r:b'')
    with pytest.raises(RefError):run(dev,goal(),ack)
    assert model.calls[-2:]==[336,341]
    assert not dev.engaged


def test_cancel_before_start(model):
    def cancel(*_):raise Cancelled()
    with pytest.raises(Cancelled):run(model.device(),goal(),cancel)
    assert 336 not in model.calls and 342 not in model.calls


@pytest.mark.parametrize("op",["cancel","disconnect","delay"])
def test_session_lost_or_cancelled(model,op):
    dev=model.device()
    def hook(idx,*_):
        if idx==15:
            if op=='cancel':raise Cancelled()
            if op=='disconnect':raise EOFError()
            model.sleep(.15)
    with pytest.raises((RefError,Cancelled,EOFError)):
        run(dev,goal(),hook)
    assert model.calls.count(342)==15 and model.calls.count(341)==1
    assert dev.snapshot().state==0 and not dev.engaged


def test_no_false_success_when_encoder_held(model):
    model.freeze=True
    with pytest.raises(GoalTimeout):
        run(model.device(),goal(),ack)
    assert model.calls.count(341)==1


def test_firmware_watchdog_has_no_host_keepalive(model):
    dev=model.device()
    s=dev.begin(lambda:None)
    dev.step(s,REST)
    model.sleep(.32)
    end=dev.snapshot()
    assert end.state==3 and end.fault==1 and dev.counters()[0]==1
    assert model.calls.count(342)==1


def test_can_feedback_failure_in_actual_cpp(model):
    dev=model.device()
    def hook(i,*_):
        if i==6:
            model.age_us=40000
    with pytest.raises((ValueError,RefError)):
        run(dev,goal(),hook)
    assert dev.snapshot().fault==2



def test_actual_moveit_file_in_cpp(model):
    doc=json.loads((Path(__file__).parent/"native_motion.json").read_text())
    approved=Plan.from_dict(doc)
    log=[]
    result=run(model.device(),approved,lambda *msg:log.append(msg))
    assert result['commands']==len(log)-1
    assert result['final_deg']==pytest.approx(approved.positions[-1],abs=.02)
    assert all(max(abs(v) for v in q)<=180 for _,_,_,q in log)
    assert log[-1][1]>=approved.times[-1]


def test_no_motion_permission_from_ros_only(monkeypatch):
    import host
    def deny(*a,**kw):
        raise AssertionError("inadvertent hardware access")
    monkeypatch.setattr(host,'usb_device',deny)
    with pytest.raises(RefError):
        host.supervise("live",None)
    monkeypatch.setattr(sys,"argv",["host.py","--inspect","--demo","success"])
    with pytest.raises(SystemExit):host.main()


def test_mismatch_after_approval_is_rejected(monkeypatch,model):
    import host
    class FakePeer:
        def __init__(self,*args):
            other=goal().as_dict()
            other['settle_s']=1.8
            self.responses=iter([dict(kind="ready",mode="live",action="/dummy_arm_controller/follow_joint_trajectory"),dict(kind="goal",plan=other)])
        def recv(self,_):return next(self.responses)
        def send(self,**kw):assert kw["status"]=="fault"
        def close(self):return 0
    monkeypatch.setattr(host,'Peer',FakePeer)
    r=host._connected("live",None,None,goal(),model.device())
    assert r["status"]=="fault" and not set(model.calls)&set(range(336,343))


def test_preview_saves_only_without_hardware(monkeypatch,tmp_path):
    import host
    class FakePeer:
        def __init__(self,*args):
            self.responses=iter([dict(kind="ready",mode="preview",action="/dummy_ref_preview/follow_joint_trajectory"),dict(kind="goal",plan=goal().as_dict())])
        def recv(self,_):return next(self.responses)
        def send(self,**kw):assert kw["status"]=="preview"
        def close(self):return 0
    monkeypatch.setattr(host,'Peer',FakePeer)
    monkeypatch.setattr(host,'endpoint',lambda *_:pytest.fail("USB opened"))
    dest=tmp_path/"test.json"
    host.supervise("preview",None,preview_file=dest)
    assert Plan.from_dict(json.loads(dest.read_text()))==goal()
    with pytest.raises(RefError):host.supervise("preview",None,preview_file=dest)


def test_fixture_is_not_live(monkeypatch):
    import host
    monkeypatch.setattr(host,'usb_device',lambda *_:pytest.fail("hardware touched"))
    with host.endpoint('simulate') as device:
        assert device.verified and device.sent==0


def test_bad_end_ack_is_not_success(model):
    dev=model.device()
    change(model,341,lambda reply:reply[:1])
    with pytest.raises(RefError):run(dev,goal(),ack)
    assert not dev.stop_confirmed and model.calls.count(341)==1


def test_block_invalid_settings_and_unexpected_payloads():
    for ep,data,n in [(337,struct.pack("<I",500),0),(338,struct.pack("<f",80.),0),
                      (339,struct.pack("<f",math.nan),0),(342,b"\0"*31+b"\1",30),
                      (343,b"\0",30),(351,b"\1",1),(340,b"",0),
                      (0,struct.pack("<I",23575),1)]:
        with pytest.raises(RefError):
            validate_request(ep,data,n,True)


def test_endpoint_handshake_restricted_to_unique_board(monkeypatch,model):
    import usb.core, usb.util
    from dummy_driver.ref_native import usb_device
    class FakeEndpoint:
        bmAttributes=2
        wMaxPacketSize=64
        def __init__(self,n):self.bEndpointAddress=n
        def write(self,payload,**kw):
            assert self.bEndpointAddress==3
            dev.pending=model.exchange(payload)
            return len(payload)
        def read(self,length,**kw):
            assert self.bEndpointAddress==0x83
            return dev.pending
    class Interface(list):
        bInterfaceClass=0
        bInterfaceSubClass=1
    class FakeDevice:
        serial_number='315934803433'
        def get_active_configuration(self):
            return {(2,0):Interface([FakeEndpoint(3),FakeEndpoint(131)])}
    dev=FakeDevice()
    monkeypatch.setattr(usb.core,"find",lambda **kw:[dev])
    for f in ("claim_interface","release_interface","dispose_resources"):
        monkeypatch.setattr(usb.util,f,lambda *a:None)
    with usb_device() as unit:
        assert unit.snapshot().q==pytest.approx(REST)
        assert not unit.writable
        with pytest.raises(RefError):unit.begin(lambda:None)
    dev.serial_number='000000000000'
    with pytest.raises(RefError):
        with usb_device(writable=True):pytest.fail("wrong board")
    assert set(model.calls)<={0,1,343}
