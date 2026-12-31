"""Offline: no USB, UART, LED or motor access."""
from pathlib import Path
import sys
import pytest
ROOT = Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT/"canmv"),str(ROOT/"tests")]
from descriptor_fixture import build_descriptor
from test_canmv_protocol import MockTransport, read_u16
from dummy_fibre import DummyRGB, FibreProtocol, ProtocolError, crc16, descriptor_fingerprint
from dummy_interface import (PROFILE_RING, PROFILE_POWER, EP_RGB_BRIGHTNESS, descriptor_profile,
                             expected_endpoint_entries)
from test_canmv_controller import make_controller, FakeClock, drive_ready
from workbench.simulator import SimulatedK230Serial
from cli.command import CommandParser


class RingTransport(MockTransport):
    def __init__(self):
        super().__init__()
        self.descriptor=build_descriptor(rgb_ring=True)
        self.level=30
        self.enabled=True
        self.mode=0
        self.sleep=False

    def write(self,data):
        rc=super().write(data)
        endpoint=read_u16(data[2:4])&0x7FFF
        if endpoint==EP_RGB_BRIGHTNESS:
            assert read_u16(data[4:6])==4
            assert len(data) in (8,9)
            if len(data)==9 and not self.sleep:
                self.level=data[6]
            self.pending+=bytes([self.level,self.mode,self.enabled,self.sleep])
        elif endpoint==308:
            self.pending_mode=int.from_bytes(data[6:10],"little")
        elif endpoint==307:
            if self.pending_mode==6:
                self.enabled=False
            elif not self.sleep:
                self.mode=self.pending_mode
                if self.mode==7:self.enabled=True
        elif endpoint==306:
            self.next_enabled=bool(data[6])
        elif endpoint==305:
            self.enabled=self.next_enabled and not self.sleep
        return rc


def test_schema_registration_old_ids_and_recovery():
    tr=RingTransport()
    profile=descriptor_profile(PROFILE_RING)
    assert len(tr.descriptor)==profile['json_length']
    assert crc16(1,tr.descriptor)==profile['json_crc']
    assert descriptor_fingerprint(tr.descriptor,PROFILE_RING)==profile['fingerprint_sha256']
    assert expected_endpoint_entries(PROFILE_RING)[:-1]==expected_endpoint_entries(PROFILE_POWER)
    assert tr.descriptor.startswith(build_descriptor(standby_power=True)[:-3])
    p=FibreProtocol(tr)
    assert p.read_and_verify_descriptor()==tr.descriptor
    assert p.profile==PROFILE_RING and p.endpoint_count==353
    p.fast_verify_descriptor(profile['fingerprint_sha256'],2,PROFILE_RING)
    assert p.profile==PROFILE_RING
    tr.descriptor=build_descriptor(standby_power=True)
    with pytest.raises(ProtocolError):
        FibreProtocol(tr).fast_verify_descriptor(profile['fingerprint_sha256'],2,PROFILE_RING)
    old=FibreProtocol(tr)
    old.read_and_verify_descriptor()
    with pytest.raises(ValueError): DummyRGB(old).rgb_brightness(22)
    with pytest.raises(ValueError): DummyRGB(old).rgb_mode(7)


def test_brightness_readback_and_sleep():
    tr=RingTransport()
    p=FibreProtocol(tr)
    p.read_and_verify_descriptor()
    ring=DummyRGB(p)
    assert ring.rgb_brightness()==dict(brightness=30,mode=0,enabled=True,power=0)
    for bad in (-1,101,True,30.2,'100'):
        with pytest.raises(ValueError):ring.rgb_brightness(bad)
    for level in (0,1,50,100):
        assert ring.rgb_brightness(level)['brightness']==level
    ring.rgb_mode(7)
    assert ring.rgb_brightness()==dict(brightness=100,mode=7,enabled=True,power=0)
    ring.rgb_mode(6)
    assert not ring.rgb_brightness(25)['enabled']
    ring.rgb_enable(True)
    assert ring.rgb_brightness()==dict(brightness=25,mode=7,enabled=True,power=0)
    tr.sleep=True
    tr.enabled=False
    with pytest.raises(ValueError):ring.rgb_brightness(99)
    assert ring.rgb_brightness()['brightness']==25


def test_controller_and_command_paths():
    present={'value':False}
    c=make_controller(present,FakeClock(),[],[])
    drive_ready(c,present)
    p=FibreProtocol(RingTransport())
    p.read_and_verify_descriptor()
    c.protocol=p
    c.rgb=DummyRGB(p)
    c.rgb_mode(7)
    assert c.rgb_enabled and c.rgb_mode_value==7
    assert c.rgb_brightness(43)['brightness']==43
    c.rgb_mode(6)
    assert not c.rgb_enabled
    assert c.rgb_brightness()['brightness']==43
    assert c.authorization_status(False)['motion_armed'] is False
    sim=SimulatedK230Serial()
    parser=CommandParser()
    def run(cmd):
        return sim._evaluate(parser.parse(cmd).payload.split('; ')[-1])
    run('rgb white')
    run('rgb brightness 48')
    assert run('rgb brightness')==dict(brightness=48,mode=7,enabled=True,power=0)
    run('rgb off')
    assert not run('rgb brightness')['enabled']
