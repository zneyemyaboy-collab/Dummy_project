"""Repeatable offline acceptance, does not import pyusb, use a COM port or issue external I/O."""
import sys,subprocess,os,struct,json,re,hashlib
from pathlib import Path
root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/'ref'));sys.path.insert(0,str(root/'firmware'))
import host,build
work=root/'work'
def exe(n,flags=()):
 f=work/(n+'.exe')
 subprocess.run(['g++','-std=c++17','-O2','-Wall','-Wextra','-Werror','-static','-I'+str(root/'firmware/shared'),*flags,str(root/('firmware/test/'+n+'.cpp')),'-o',str(f)],check=True)
 return str(f)
def test():
 if not __debug__:raise ValueError('requires asserts')
 result=subprocess.check_output([exe('run')],text=True).strip();print(result,flush=True)
 h=host
 fr=[h.packet('query'),h.packet('prepare',12345,3300,1200),h.packet('arm',12355,3300,1200),h.packet('move',12360,4200,1100),h.packet('keep',12367),h.packet('off'),h.packet('clear',12369)]
 def sim(z):return subprocess.check_output([exe_path],input='\n'.join(x.hex() for x in z)+'\n',text=True).splitlines()
 exe_path=exe('interop')
 resp=sim(fr+[x[:-1]+bytes([x[-1]^0x10]) for x in fr])
 assert all(s=='invalid' for s in resp[7:]) and len(resp)==14
 for q,s in zip(fr,resp):
  v=h.decode(bytes.fromhex(s),0)
  assert (v.reply,v.last_op,v.age_ms,v.ticket,v.mt_ticks,v.gap_mm,v.mean_ma,v.peak_abs_ma,v.servo_mv,v.current_adc,v.raw6_mv)==('queued',q[1],5,12345,8192,33,-220,651,5998,1911,6001)
  assert v.ready
 descriptor=h.profile()
 class Fake:
  def __init__(self):self.json=descriptor;self.sent=[];self.breakseq=False;self.now=1
  def exchange(self,d):
   seq,ep,w=struct.unpack_from('<HHH',d)
   trailer=struct.unpack_from('<H',d,len(d)-2)[0]
   if ep==0x8000:
    off=struct.unpack_from('<I',d,6)[0];assert trailer==1
    data=self.json[off:off+w]
   else:
    assert ep==h.EP|0x8000 and w==30 and trailer==h.crc16(self.json)
    self.sent.append(d[6:-2]);data=bytes.fromhex(resp[0])
   return struct.pack('<H',0x8000|seq if not self.breakseq else 10)+data
 def rejected(f):
  try:f()
  except (ValueError,PermissionError,TimeoutError):return
  raise AssertionError('operation must fail')
 t=Fake();link=h.GV5Link(t.exchange,lambda:t.now);rejected(link.read)
 link.verify();assert not t.sent;v=link.poll();assert t.sent==[fr[0]]
 link.submit('prepare',v,3300,1200);assert t.sent[-1]==fr[1]
 rejected(lambda:link.submit('prepare',link.current,3300,1200))
 v=link.read();t.now+=50_000_000;rejected(lambda:link.submit('prepare',v,3300,1000))
 t.breakseq=True;rejected(link.off);assert not link.verified
 for wrong in [descriptor[:-1],descriptor+b' ',b'0'+descriptor[1:]]:
  t=Fake();t.json=wrong;q=h.GV5Link(t.exchange);rejected(q.verify);assert not t.sent
 for bad in [b'',b'\0'*30,bytes.fromhex(resp[0])[:-1]]:rejected(lambda:h.decode(bad,0))
 for bad in [6601,-1,1.23]:rejected(lambda:h.packet('move',55,bad,1200))
 assert 'usb.core' not in sys.modules
 import dataclasses
 base=h.decode(bytes.fromhex(resp[0]),0)
 def no_permit():
  with h.isolated_fixture('servo'):raise AssertionError()
 rejected(no_permit)
 rejected(lambda:h.fixture_frame('power_load',base))
 load=dataclasses.replace(base,flags=3)
 service=[h.fixture_frame(op,load)for op in ('prepare_load','power_load','hold_load')]
 replies=sim(service)
 assert all(h.decode(bytes.fromhex(x),0).last_op==packet[1] for x,packet in zip(replies,service))
 assert 'usb.core' not in sys.modules
 assert not any("arm-none-eabi" in str(p) for p in [exe_path])
 # Cross-compile the calibrated path to a disposable OBJECT only, not a deployable file.
 test_dir=work/'test-obj';test_dir.mkdir(exist_ok=True)
 knots=[[i*1100,a,p] for i,(a,p) in enumerate(zip([5667,6673,7465,8192,8919,9711,10717],[985,1195,1350,1500,1650,1805,2015]))]
 temp='constexpr gv5::Calibration cfg{true,2048,3300,621,1200,{'+','.join('{%d,%d,%d}'%tuple(k) for k in knots)+'}};'
 (test_dir/'board_profile.hpp').write_text('#pragma once\nnamespace gv5profile{constexpr bool drive=true;constexpr bool load_only=false;'+temp+'}\n',encoding='ascii')
 cmsis=build.LIB/'Drivers/CMSIS'
 cmd=[build.tool('g++'),'-std=c++17','-O2','-mcpu=cortex-m3','-mthumb','-fno-rtti','-fno-exceptions','-DSTM32F103xB','-Wall','-Wextra','-Werror','-c']
 for d in [test_dir,root/'firmware/shared',cmsis/'Include',cmsis/'Device/ST/STM32F1xx/Include']:cmd.append('-I'+str(d))
 subprocess.run(cmd+[str(root/'firmware/target/main.cpp'),'-o',str(test_dir/'active-logic.o')],check=True)
 rejected(lambda:build.config(None,True))
 (root/'reports/firmware-tests.json').write_text(json.dumps(dict(host=result,arm_activated_path='compiled to object only; synthetic; no image',cross_language_valid=len(fr)+len(service),crc_corrupted_rejected=7,descriptor_length=len(descriptor),descriptor_crc=hex(h.crc16(descriptor)),descriptor_source='offline fixture + new endpoint',usb_accessed=False,bench_verified=False),indent=2),encoding='utf8')
 print('wire + PC negative and positive cases passed. Synthetic actuator path compiles (object only).')
if __name__=='__main__':test()
