"""B-CAN Fibre client. Offline by default. No auto-connect, auto-arm, automatic motion or keepalive."""
from pathlib import Path
from dataclasses import dataclass,asdict
import struct,json,hashlib,time
from contextlib import contextmanager
EP=353
VID,PID=0x1209,0x0d32
NODE=0x3f0
TAG=0xb7
OPS=dict(probe=1,arm=2,move=3,grasp=4,keep=5,off=6,clear=7,details=8)
STATES=('cold','scan','idle','enabling','ready','moving','touch','contact','stopping','locked')
FAULTS=('none','protocol','missing','identity','profile','bus','stale','position','overcurrent','stall','timeout','supply','unexpected','no_motion','contact_deadline','limit','configuration')
REPLIES=('read','accepted','denied','stale','invalid')
FLAGS=('identity','vFOC','run_current','stall_protection','bitrate','response','group','heartbeat','position_protection','encoder','voltage_current','enable','stall','speed','run_state')
def profile():
 b=(Path(__file__).resolve().parent/'expected_descriptor.json').read_bytes()
 if hashlib.sha256(b).hexdigest()!='496d9222c82bf3a3b715359a181dc52f2a3c90f5aea76d377fa260fa4e9ca230':raise ValueError('REF 预期端点表校验不符')
 if b'"bcan_exchange","id":353,' not in b:raise ValueError('必须使用单板版端点表')
 return b
def crc16(b):
 v=1
 for a in b:
  v^=a<<8
  for _ in range(8):v=((v<<1)^(0x3d65 if v&0x8000 else 0))&65535
 return v
def crc8(b):
 v=0
 for a in b:
  v^=a
  for _ in range(8):v=((v<<1)^(7 if v&128 else 0))&255
 return v
def packet(op='probe',token=0,gap=0):
 if op not in OPS or type(token)!=int or type(gap)!=int:raise ValueError('操作或单位错误')
 if op in ('off','probe','details'):
  if token or gap:raise ValueError('只允许无参请求')
 elif not 1<=token<=65535:raise ValueError('票号无效')
 if op in ('move','grasp') and not 100<=gap<=6500:raise ValueError('目标须在已验收工作区内，单位 0.01 mm')
 if op=='arm' and not 0<=gap<=6600:raise ValueError('起始开度无效')
 if op in ('keep','clear')and gap:raise ValueError('不得携带目标')
 b=struct.pack('<BBHHB',TAG,OPS[op],token,gap,0)
 return b+bytes([crc8(b)])
def check(d):
 if len(d)!=30 or d[0]!=TAG or crc8(d[:29])!=d[29]:raise ValueError('帧版本、长度或校验错误')
def missing(bits):return tuple(n for j,n in enumerate(FLAGS) if not bits&(1<<j))
@dataclass(frozen=True)
class Sample:
 host_ns:int;reply:str;state:str;fault:str;flags:int;token:int;age_ms:int
 encoder:int|None;gap_mm:float|None;drive_ma:int|None;voltage_mv:int|None;rpm:int|None
 limit_ma:int|None;target_mm:float|None;model:int;driver_enabled:bool;stall:bool
 write_allowed:bool;recent:bool;motor_state:int;missing_frames:int;sequence:int
 @property
 def ready(self):
  return self.recent and self.age_ms<=70 and self.write_allowed and self.flags==32767 and self.fault=='none' and self.gap_mm is not None and not self.stall
def decode(d,t):
 check(d)
 if d[1]>=len(REPLIES)or d[2]>=len(STATES)or d[3]>=len(FAULTS)or d[25]>15:raise ValueError('非法状态枚举')
 flags,tk,age,raw,op,ma,mv,rpm,limit,goal=struct.unpack_from('<HHHHHHHhHH',d,4)
 if not tk or flags&0x8000 or (raw!=65535 and raw>=16384) or any(n!=65535 and n>6600 for n in (op,goal)):raise ValueError('状态数据越界')
 if flags&512 and raw==65535 or flags&1024 and (ma==65535 or mv==65535):raise ValueError('反馈无效')
 return Sample(t,REPLIES[d[1]],STATES[d[2]],FAULTS[d[3]],flags,tk,age,
  raw if flags&512 else None,op/100 if op!=65535 and flags&512 else None,
  ma if flags&1024 else None,mv if flags&1024 else None,rpm if flags&8192 else None,
  limit if limit!=65535 else None,goal/100 if goal!=65535 else None,d[24],
  bool(d[25]&1),bool(d[25]&2),bool(d[25]&4),bool(d[25]&8),d[26],d[27],d[28])
def details(d):
 check(d)
 if d[1]!=0x88 or int.from_bytes(d[26:28],'little')!=NODE:raise ValueError('驱动详情与版本不符')
 group,hb,limit,response=struct.unpack_from('<4H',d,8)
 devtime,devcount,ok=struct.unpack_from('<3H',d,20)
 return dict(node=NODE,hw=d[2]&15,cal=d[2]>>4,model_dlc=d[3],fw=int.from_bytes(d[4:7],'little'),boot=d[7],group=group,
  heartbeat_ms=hb,motor_ma=limit,response=response,mode=d[16],protect=d[17],rate=d[18],error_protect=d[19],
  deviation_time=devtime,deviation_count=devcount,failed_or_missing=missing(ok),motion_build=bool(d[28]))
class BCANLink:
 def __init__(self,exchange,clock=time.monotonic_ns):
  self.transport=exchange;self.seq=0;self.verified=False;self.clock=clock;self.previous=None;self.current=None
 def _rpc(self,ep,want,payload):
  self.seq=(self.seq+1)&0x3fff
  s=(self.seq&127)|128|((self.seq>>7)<<8)
  a=struct.pack('<HHH',s,ep|0x8000,want)+payload+struct.pack('<H',self.trailer if ep else 1)
  d=self.transport(a)
  if len(d)<2 or d[:2]!=struct.pack('<H',s|0x8000) or len(d)>want+2:raise ValueError('响应序号或长度异常')
  return d[2:]
 def verify(self):
  self.verified=False;self.previous=self.current=None
  e=profile();self.trailer=crc16(e)
  for off in range(0,len(e),30):
   part=e[off:off+30]
   if self._rpc(0,len(part),struct.pack('<I',off))!=part:raise ValueError('设备端点目录不同，停止握手')
  if self._rpc(0,1,struct.pack('<I',len(e))):raise ValueError('设备端点超出预期')
  self.verified=True
 def _exchange(self,b):
  if not self.verified:raise PermissionError('先核对完整版本')
  start=self.clock()
  try:
   raw=self._rpc(EP,30,b)
   if self.clock()-start>=50_000_000:raise TimeoutError('USB 应答超时')
   if b==packet('details'):return details(raw)
   self.current=decode(raw,start)
   return self.current
  except Exception:
   self.verified=False;self.current=None;raise
 def probe(self):return self._exchange(packet())
 def read(self):return self._exchange(b'')
 def info(self):return self._exchange(packet('details'))
 def off(self):return self._exchange(packet('off'))
 def submit(self,op,s,centimm=0):
  if op not in ('arm','move','grasp','keep','clear'):raise ValueError('未知动作')
  if not s or s is not self.current or s.token==self.previous or not 0<=self.clock()-s.host_ns<32_000_000:raise ValueError('票号过期或重复')
  if op!='clear' and not s.ready:raise PermissionError('未通过主控反馈与实机配置核对')
  if op=='arm' and (s.driver_enabled or s.state!='idle' or abs(s.gap_mm*100-centimm)>55):raise ValueError('初始位置或使能状态不符')
  if op in ('move','grasp') and s.state not in ('ready','contact'):raise ValueError('还未就绪')
  if op=='grasp' and s.gap_mm*100<=centimm:raise ValueError('夹持只适用收拢')
  if s.state=='contact' and op in ('move','grasp')and (op!='move' or s.gap_mm*100+100>centimm):raise ValueError('接触后只允许退开')
  self.previous=s.token
  return self._exchange(packet(op,s.token,centimm))
@contextmanager
def observer():
 """Exclusive, explicitly invoked bench transport. Only directory reads, one-shot queries and telemetry."""
 import usb.core,usb.util
 devs=list(usb.core.find(find_all=True,idVendor=VID,idProduct=PID))
 if len(devs)!=1:raise RuntimeError('需要唯一的 REF')
 dev=devs[0];claimed=False
 try:
  it=dev.get_active_configuration()[(2,0)];ep={e.bEndpointAddress:e for e in it}
  if (it.bInterfaceClass,it.bInterfaceSubClass)!=(0,1)or set(ep)!={3,0x83}or any(e.wMaxPacketSize!=64 or usb.util.endpoint_type(e.bmAttributes)!=usb.util.ENDPOINT_TYPE_BULK for e in it):raise RuntimeError('未知 USB 配置')
  usb.util.claim_interface(dev,2);claimed=True
  tr=struct.pack('<H',crc16(profile()))
  def read_only(data):
   a=struct.unpack_from('<H',data,2)[0]
   if not ((a==0x8000 and len(data)==12 and data[-2:]==bytes([1,0])) or
           (a==(0x8000|EP) and data[-2:]==tr and data[6:-2]in(b'',packet(),packet('details')))):raise PermissionError('只允许离线核验对应的查询类型')
   if ep[3].write(data,timeout=80)!=len(data):raise IOError('USB 短写')
   return bytes(ep[0x83].read(64,timeout=80))
  link=BCANLink(read_only);link.verify();yield link
 finally:
  try:
   if claimed:usb.util.release_interface(dev,2)
  finally:usb.util.dispose_resources(dev)
if __name__=='__main__':
 import argparse
 p=argparse.ArgumentParser();p.add_argument('--bench-probe-once',action='store_true',help='仅供已隔离台架，一次性读取驱动身份与反馈，不能控制电机')
 x=p.parse_args()
 if not x.bench_probe_once:
  print('仅校验本机预期目录',len(profile()),'字节，端点',EP,'CRC',hex(crc16(profile())))
 else:
  with observer() as port:
   s=port.probe();deadline=time.monotonic()+.65
   while s.state=='scan' and time.monotonic()<deadline:
    time.sleep(.010);s=port.read()
   print(json.dumps([asdict(s),port.info()],ensure_ascii=False,indent=2))
