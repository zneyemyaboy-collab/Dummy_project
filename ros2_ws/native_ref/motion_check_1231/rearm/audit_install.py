"""Offline checks for this specific REF release, no device access or motor APIs."""
import hashlib
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
OLD = '00ea6ee36c483e34933d9969b743e2c3dc905451f084c2ec90da03f6cc647077'
NEW = '82ae6112bb042584eaf81c32e05bd25705a90613c729671adfda1f0be7ae3a96'
POST = '21b6c77683a1670441ee6ea786c0a78c0984b00da10d0efffe9ca5454a5c48f0'
SIZE = 1024 * 1024

def read(name):
    return json.loads((HERE/name).read_bytes())

def digest(data):
    return hashlib.sha256(data).hexdigest()

def verify():
    if not __debug__:
        raise RuntimeError("Run without -O")
    old = (HERE/'REF-before-1MiB.bin').read_bytes()
    new = (HERE/'REF-rest-hold.bin').read_bytes()
    post = (HERE/'REF-after-1MiB.bin').read_bytes()
    backup, flash = read('backup.json'), read('flash.json')
    assert len(old)==SIZE and digest(old)==OLD==backup['full_sha256']==backup['second_sha256']
    assert backup['verified'] and backup['reads']==2 and flash['original_full_sha256']==OLD
    assert backup['uid']==flash['uid'] and backup['sn']==flash['stlink']
    assert len(new)==334896==flash['firmware_bytes'] and digest(new)==NEW==flash['sha256']
    assert digest(post)==POST==flash['flash_sha256'] and post==new.ljust(SIZE,b'\xff')
    assert flash['full_verified'] and len(post)==SIZE
    status = (HERE/'program.log').read_text('ascii')
    assert status.index('Verification...OK') < status.index('Dumping memory') < status.index('MCU Reset.')
    assert status.count('Programming Complete.')==1
    usb = read('post-usb-005332.json')
    swd = read('post-swd-005357.json')
    assert usb['serial']==backup['ref'] and usb['verified'] and usb['counters']==[0,0]
    assert len(usb['samples'])==75 and len(swd['samples'])==4 and swd['verified']
    for row in usb['samples']:
        assert row['state']==row['fault']==row['flags']==0
        assert row['age_ms']+row['rtt_ms']<25
    for row in swd['samples']:
        assert row['enabled']==row['fault']==row['stream']==row['watchdog']==0
        assert row['speed']==[.5,.5,.5,1.5,1.5,1.5]
        assert row['target']==[0,-75,180,0,0,0] and row['mode']==2
        assert all(a[5] and not a[6] and a[3]<25000 for a in row['diag'])
    end = read('final-standby.json')
    assert end['power']==1 and end['snapshot']['flags']==end['snapshot']['fault']==end['snapshot']['state']==0
    assert end['counters']==[0,0]
    replay = read('stream_replay.json')
    assert replay['simulated'] and replay['targets_unchanged'] and replay['accepted_commands']==256
    assert replay['identical_active_ticks']==1040 and replay['ticks']==1041
    assert replay['new_hold_rps'][:3]==[.5,.5,.5]
    assert replay['old_hold_rps'][3:]==replay['new_hold_rps'][3:]
    q = end['snapshot']['q']
    out_of_window = ['J'+str(i+1) for i,(v,t,eps) in enumerate(zip(
        q, swd['samples'][-1]['target'], (.1,3.2,3.1,.15,.15,.5))) if abs(v-t)>eps]
    assert out_of_window==['J1','J4','J5','J6']
    print('PASS full backup, firmware, readback, 75 USB and 4 SWD samples, offline replay')
    print('Recorded at checkout: disabled, standby; pose gate still blocked:', ', '.join(out_of_window))

if __name__=='__main__':
    verify()
