"""Use only synthetic descriptor and recorded states. Never open USB here."""
import json, struct, sys, pathlib, unittest, hashlib, math, time
import io,contextlib
from dataclasses import replace
import ref_observe as obs
project=pathlib.Path(__file__).resolve().parent.parent
root=project/'K230_Dummy_USB'
sys.path[:0]=[str(root/'canmv'),str(root/'tests')]
import descriptor_fixture
import dummy_stream as ds
import dummy_fibre as fibre
from dummy_interface import verify_descriptor_tree,PROFILE_RING
desc=descriptor_fixture.build_descriptor(rgb_ring=True)
frame=bytes.fromhex('98badcfe3412037e000000508ef4c4761bb817fe15160584d96a070d0100')
def encode(t,flags,q,age,state,fault):
    return struct.pack('<IHH',t,0,flags)+b''.join(int(round(x*10000)).to_bytes(3,'little',signed=True) for x in q)+bytes((age,0,state,fault))
class Fake:
    def __init__(self,descriptor=desc):
        self.desc=descriptor
        self.history=[]
        self.state=frame
        self.bad=False
    def __call__(self,p):
        seq,e,n=struct.unpack_from('<HHH',p)
        self.history.append(e&0x7fff)
        if e==0x8000:
            assert len(p)==12 and p[-2:]==b'\x01\x00'
            i=struct.unpack_from('<I',p,6)[0]
            payload=self.desc[i:i+n]
        elif e==(0x8000|343):
            assert len(p)==8 and p[6:]==b'\x7e\x4c' and n==30
            payload=self.state
        else:raise AssertionError('non-observation request')
        return struct.pack('<H', (seq|0x8000)^int(self.bad))+payload
def logs():
    for p in sorted((root/'build/arm_readback').glob('20261227_08*.json')):
        for a in json.loads(p.read_text(encoding='utf-8'))['records']:
            tm,_,flags,state,fault,age,_,joints,err=a['value']
            yield encode(tm,flags,joints,age,state,fault)
class TestDirect(unittest.TestCase):
    def test_real_transport_adapter_against_fake_usb(self):
        from unittest.mock import patch
        import usb.core, usb.util
        canned=Fake()
        class Endpoint:
            bmAttributes=2
            wMaxPacketSize=64
            def __init__(self,addr): self.bEndpointAddress=addr
            def write(self,p,timeout):
                self_outer.assertEqual(self.bEndpointAddress,3)
                canned.pending=canned(p)
                return len(p)
            def read(self,n,timeout):
                self_outer.assertEqual((self.bEndpointAddress,n),(0x83,64))
                return canned.pending
        class Interface(list):
            bInterfaceClass=0
            bInterfaceSubClass=1
        it=Interface([Endpoint(3),Endpoint(0x83)])
        class FakeDevice:
            def get_active_configuration(self):return {(2,0):it}
        device=FakeDevice()
        self_outer=self
        with patch.object(usb.core,'find',return_value=[device]), \
             patch.object(usb.util,'claim_interface') as claim, \
             patch.object(usb.util,'release_interface') as release, \
             patch.object(usb.util,'dispose_resources') as done:
            with obs.open_ref() as r:
                r.verify()
                self.assertEqual(r.snapshot().age,7)
                with self.assertRaises(ValueError):r.exchange(b'\0'*8)
            self.assertEqual(set(canned.history),{0,343})
            claim.assert_called_once_with(device,2)
            release.assert_called_once_with(device,2)
            done.assert_called_once_with(device)
            it.bInterfaceSubClass=0
            with self.assertRaises(ValueError):
                with obs.open_ref():self.fail('invalid interface accepted')
    def test_unexpected_usb_count(self):
        from unittest.mock import patch
        import usb.core
        for group in [[],[object(),object()]]:
            with patch.object(usb.core,'find',return_value=group):
                with self.assertRaises(RuntimeError):
                    with obs.open_ref():self.fail('unexpected device count')
    def test_ros_diagnostic_publisher_with_fake_modules(self):
        from unittest.mock import patch
        import types
        packets=[encode(10000,0,[10,-65,150,10,0,0],1,0,0),
                 encode(60000,0,[10,-65,150,10,0,0],1,0,0),
                 encode(110000,0,[10,-65,150,10,0,0],255,0,0)]
        fake=Fake()
        def call(data):
            if len(data)==8:fake.state=packets.pop(0)
            return fake(data)
        sent=[]
        topic=[]
        class Msg:
            def __init__(self):self.header=types.SimpleNamespace()
        class Node:
            def create_publisher(self,cls,name,depth):
                topic.append(name)
                return types.SimpleNamespace(publish=sent.append)
            def get_clock(self):
                return types.SimpleNamespace(now=lambda:types.SimpleNamespace(to_msg=lambda:1))
            def destroy_node(self):pass
        rcl=types.SimpleNamespace(init=lambda args:None,create_node=lambda name:Node(),ok=lambda:True,shutdown=lambda:None)
        with patch.dict(sys.modules,{'rclpy':rcl,'sensor_msgs':types.ModuleType('sensor_msgs'),'sensor_msgs.msg':types.SimpleNamespace(JointState=Msg)}), \
             patch.object(time,'sleep'),contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(obs.monitor(obs.Observer(call),3,True),1)
        self.assertEqual(topic,['/dummy_direct/raw_joint_states'])
        self.assertEqual(len(sent),1)
        self.assertEqual(sent[0].name,['j1','j2','j3','j4','j5','j6'])
        self.assertAlmostEqual(sent[0].position[1], math.radians(-65))
    def test_directory(self):
        self.assertEqual(len(desc),23574)
        self.assertEqual(hashlib.sha256(desc).hexdigest(),obs.DESC_SHA)
        self.assertEqual(fibre.crc16(1,desc),0x4c7e)
        verify_descriptor_tree(json.loads(desc),PROFILE_RING)
        f=Fake();o=obs.Observer(f)
        with self.assertRaises(ValueError):o.snapshot()
        self.assertEqual(len(f.history),0)
        o.verify();self.assertTrue(o.verified)
        o.snapshot();self.assertEqual(set(f.history),{0,343})
    def test_wrong_profile(self):
        for d in (descriptor_fixture.build_descriptor(standby_power=True),desc[:-1],desc+b'x',desc[:61]+b'X'+desc[62:],descriptor_fixture.build_descriptor(streaming=True)):
            f=Fake(d);o=obs.Observer(f)
            with self.assertRaises(ValueError):o.verify()
            self.assertFalse(o.verified)
            self.assertNotIn(343,f.history)
    def test_state_matches_firmware_golden_packet(self):
        f=Fake();o=obs.Observer(f);o.verify();r=o.snapshot()
        ref=ds.unpack_state(frame)
        self.assertEqual((r.tick,r.deg,r.age,r.flags,r.state,r.fault),(ref.timestamp_us,ref.firmware_joints,ref.reply_age_ms,ref.flags,ref.state,ref.fault))
    def test_timeout_ack_short_data(self):
        for kind in ('ack','short','exception'):
            f=Fake();o=obs.Observer(f);o.verify()
            if kind=='ack':f.bad=True
            elif kind=='exception':
                def fail(*args):raise ValueError('timeout')
                o.exchange=fail
            else:f.state=f.state[:-1]
            with self.assertRaises(ValueError):o.snapshot()
            self.assertFalse(o.verified)
    def test_stale_filter_64_recorded_samples(self):
        f=Fake();o=obs.Observer(f);o.verify()
        blocked=0;prev=None
        for raw in logs():
            f.state=raw
            s=o.snapshot()
            self.assertEqual(s.deg,ds.unpack_state(raw).firmware_joints)
            self.assertEqual(s.age,255)
            self.assertTrue(obs.reason(s,prev))
            blocked+=1;prev=s.tick
        self.assertEqual(blocked,64)
        self.assertEqual(set(f.history),{0,343})
    def test_wrap_time_and_limits(self):
        s=obs.Reading(45000,0,(0.,-55.,155.,0.,0.,0.),2,0,0)
        self.assertFalse(obs.reason(s,0xffffffff-5000,1.3))
        for prior in [None,45000,46000]:
            self.assertTrue(obs.reason(s,prior))
        for wrong in [replace(s,age=25),replace(s,flags=1),replace(s,flags=32),replace(s,state=1),replace(s,fault=3),replace(s,deg=(0,-77.88,180.21,0,0,0))]:
            self.assertTrue(obs.reason(wrong,500))
        self.assertTrue(obs.reason(s,300,23))
    def test_packet_format(self):
        f=Fake();o=obs.Observer(f);o.verify()
        raw=[];o.exchange=lambda p: (raw.append(p),f(p))[1]
        o.snapshot()
        ref=fibre.FibreProtocol(None);ref._set_profile(PROFILE_RING)
        ref.descriptor_verified=True;ref.interface_json_crc=0x4c7e
        ref.sequence_counter=o.seq-1
        self.assertEqual(raw[0],ref.build_request(343,b'',30)[1])
    def test_offline_default(self):
        from unittest.mock import patch
        with patch.object(sys,'argv',['ref_observe.py']),patch.object(obs,'open_ref',side_effect=AssertionError('USB access')),contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(obs.main(),0)
if __name__=='__main__':unittest.main(verbosity=2)
