"""Cross-check the two digital branches, ADC, REF command routing, and offline PC client."""
from pathlib import Path
import sys,subprocess,json,struct,hashlib
R=Path(__file__).resolve().parents[2];W=R/'work';sys.path.insert(0,str(R/'ref'))
import host
bin=W/'bench.exe'
subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror','-O2','-I'+str(R/'firmware/shared'),str(R/'firmware/test/bench.cpp'),'-o',str(bin)],check=True)
a=subprocess.check_output([str(bin)],text=True).strip();print(a)
q=subprocess.check_output([sys.executable,str(R/'firmware/test/test_ref_integration.py')],text=True,encoding='utf8').strip();print(q)
def raises(f):
 try:f()
 except (PermissionError,ValueError,RuntimeError,TimeoutError):return
 raise AssertionError('input should be rejected')
desc=host.profile()
assert b's62_exchange' in desc and b'gv5_exchange' not in desc
ticks=0;sent=[];start=1
def fake(frame):
 global ticks
 seq,ep,w=struct.unpack_from('<HHH',frame)
 ack=struct.pack('<H',seq|0x8000)
 if ep==0x8000:
  off=struct.unpack_from('<I',frame,6)[0]
  return ack+desc[off:off+w]
 assert ep==0x8000|host.EP and w==30
 assert struct.unpack_from('<H',frame,len(frame)-2)[0]==host.crc16(desc)
 p=frame[6:-2]
 if p:
  assert p[0]==0x62 and p[-1]==host.crc8(p[:-1])
  sent.append(p)
 a=bytearray(30);a[0]=0x71;a[1]=0;a[4]=ticks&255;a[5]=70 if ticks==0 else 127
 a[7]=0 if not ticks else 3;struct.pack_into('<H',a,8,ticks+1)
 struct.pack_into('<HHhHHHHHH',a,12,8192 if ticks else 65535,3300 if ticks else 65535,-80,155,14890 if ticks else 0,1948,32,15011,2)
 ticks+=1
 return ack+bytes(a)
client=host.S62Link(fake,clock=lambda:start)
raises(client.poll)
client.verify()
s=client.poll()
assert s.gap_mm is None and s.ready and s.type_id==2 and s.state=='off'
v=client.submit('prepare',s,3300,400)
assert v.gap_mm==33 and v.mean_ma==-80 and v.branch_mv==14890
raises(lambda:client.submit('prepare',s,3300,400))
client.submit('move',v,3600,400)
u=client.read();start+=50000000
raises(lambda:client.submit('keep',u))
client.off()
raises(lambda:host.packet('move',1,6601,250))
raises(lambda:host.packet('move',2,3300,660))
raises(lambda:host.packet('arm',0,3000,520))
assert [q[1]for q in sent]==[0x76,0x21,0x43,0x10]
sa=bytearray(30)
for version in [0,0x51,0x72,255]:
 sa[0]=version
 raises(lambda:host.decode(sa,0))
# Ensure the compiled REF contains the actual target endpoint. No assumption of a hardware descriptor read.
firm=(W/'ref-build/Core-STM32F4-fw.bin').read_bytes()
assert b's62_exchange' in firm and b'gv5_exchange' not in firm
assert hashlib.sha256(firm).hexdigest()==json.loads((R/'reports/ref-build.json').read_text('utf8'))['sha256']
result={'cpp':a,'real_ref_source_mock':q,'PC_mock':True,'USB_target_read':False,'fixture_frame_count':len(sent),'expected_endpoint':host.EP,'expected_crc':hex(host.crc16(desc)),'installed_or_flashed':False}
(R/'reports/firmware-tests.json').write_text(json.dumps(result,indent=2),encoding='utf8')
print('PASS PC offline lease, CRC, descriptor and range guards')
