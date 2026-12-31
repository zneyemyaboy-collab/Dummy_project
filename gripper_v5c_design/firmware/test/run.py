"""Host validation only, no serial or CAN hardware."""
from pathlib import Path
import sys,subprocess,shutil,json,hashlib,re
R=Path(__file__).resolve().parents[2];T=R/'firmware/test';W=R/'work/test';M=R/'work/ref-source';I=M/'Robot/instances'
W.mkdir(exist_ok=True);sys.path.insert(0,str(R/'ref'))
import host,prepare
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
for n in ('bcan_ref.hpp','bcan_ref.cpp','bcan_profile.hpp','bcan_wire.hpp','bcan_controller.hpp'):
 assert sha(I/n)==sha(R/('ref' if n.startswith(('bcan_ref','bcan_profile'))else 'firmware')/n)
for n in ['can.h','common_inc.h','communication.hpp','dummy_robot.h','instances/idle_can_poll.h']:
 v=W/n;v.parent.mkdir(exist_ok=True);v.write_text('// PC stub\n',encoding='utf8')
shutil.copyfile(M/'Robot/instances/bcan_ref.cpp',W/'bcan_ref.cpp')
shutil.copyfile(M/'UserApp/protocols/can_protocol.cpp',W/'can_protocol.cpp')
s=(M/'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c').read_text('utf8')
pre=s.index('  /* Single-board B-CAN');post=s.index('  uint32_t transmitmailbox;',pre)
(W/'tx_gate.inc').write_text(s[pre:post],encoding='utf8')
def cpp(name):
 a=W/(name+'.exe')
 subprocess.run(['g++','-std=c++17','-O2','-Wall','-Wextra','-Werror','-I'+str(W),'-I'+str(M/'Robot/instances'),'-I'+str(R/'firmware'),'-I'+str(M/'Robot'),str(T/(name+'.cpp')),'-o',str(a)],check=True)
 out=subprocess.check_output([str(a)],cwd=W,text=True).strip();print(out,flush=True);return out
def fail(action):
 try:action()
 except (PermissionError,ValueError,KeyError,TimeoutError):return
 raise AssertionError('expected a rejection')
a=cpp('control_test');b=cpp('dispatcher')
x=(W/'ref_samples.bin').read_bytes();s=host.decode(x[:30],0);t=host.details(x[30:])
assert s.state=='idle'and not s.ready and s.drive_ma==120 and s.encoder==8192 and s.gap_mm is None
assert t['mode']==5 and t['hw']==6 and t['fw']==65545 and not t['failed_or_missing']
fail(lambda:host.decode(x[:8],0));fail(lambda:host.decode(bytes(30),0));fail(lambda:host.packet('move',1,0));fail(lambda:host.packet('grasp',1,6600))
for i in range(240):
 y=bytearray(x[:30]);y[i//8]^=1<<(i%8);fail(lambda:host.decode(y,0))
import struct
desc=host.profile();trailer=host.crc16(desc)
def exchange(q):
 seq,ep,want=struct.unpack_from('<HHH',q)
 ans=struct.pack('<H',seq|32768)
 if ep==32768:
  i=struct.unpack_from('<I',q,6)[0];return ans+desc[i:i+want]
 assert ep==32768+host.EP and q[-2:]==struct.pack('<H',trailer)
 return ans+(x[30:]if q[6:-2]==host.packet('details')else x[:30])
stamp=0
lk=host.BCANLink(exchange,clock=lambda:stamp);fail(lk.read);lk.verify()
s=lk.read();assert lk.info()['node']==1008;fail(lambda:lk.submit('arm',s,3300))
fail(lambda:prepare.validate({'origin':'measured'}))
def delay(q):
 global stamp
 stamp+=51_000_000
 return exchange(q)
lk.transport=delay
fail(lk.read);assert not lk.verified
h=json.loads((R/'reports/ref-inputs.json').read_text('utf8'))
assert all(sha(prepare.ORIGINAL/p)==v for p,v in h.items())
assert sha(R/'output/firmware/BCAN-REF-observe.bin')==json.loads((R/'reports/ref-observe.json').read_text('utf8'))['sha256']
result=dict(source='synthetic host simulator only',controller=a,dispatcher=b,emulator=host.asdict(s),version_sample=t,hashed_base_files=len(h),PC_crc_flip_checks=240,host_descriptor_bytes=len(desc),host_descriptor_crc=hex(host.crc16(desc)),on_hardware=False)
(R/'reports/tests.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
print('PASS packet checks, identity, device lock, untouched robot inputs')
