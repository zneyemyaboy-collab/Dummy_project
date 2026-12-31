"""GV5 USB Fibre adapter. Never arms the gripper on its own. Default CLI has no hardware access.
Use GV5Link(exchange) with the unique USB owner for integration. CLI with --observe sends only
directory reads and the telemetry query. No background heartbeats, no reconnect or automatic retry.
"""
from pathlib import Path
from contextlib import contextmanager
import argparse,struct,hashlib,csv,json,time
from dataclasses import dataclass,asdict
import sys
VID,PID=0x1209,0x0d32
OP={'off':0x10,'prepare':0x21,'arm':0x32,'move':0x43,'clear':0x54,'keep':0x65,'query':0x76}
STATES=('off','prepared','starting','on','locked')
FAULTS=('none','sensor','adc','raw_supply','driver','power','overcurrent','expired','travel','stalled','scheduler','bus','jumper','stuck','discrepancy')
REPLIES=('read','queued','rejected','stale','busy')
EP=353
EXPECTED="96135c03054d2848d818a8ffe7681e58e54d5272e8dacacda66523082994139d"
def crc16(data):
 r=1
 for x in data:
  r^=x<<8
  for _ in range(8):r=((r<<1)^(0x3d65 if r&0x8000 else 0))&0xffff
 return r
def crc8(b):
 r=0
 for v in b:
  r^=v
  for _ in range(8):r=((r<<1)^(7 if r&0x80 else 0))&255
 return r
def profile():
 d=(Path(__file__).parent/'expected_descriptor.json').read_bytes()
 if hashlib.sha256(d).hexdigest()!=EXPECTED:raise ValueError('本地 REF 目录校验失败')
 return d
def fixture_frame(op,sample):
 # Deliberately excluded from observe_only(). Requires a separately compiled load-only board.
 if not sample.fresh or sample.flags&(4|64) or sample.fault!='none':raise PermissionError('只用于断开舵机的假负载台架')
 opts={'prepare_load':0x87,'power_load':0x98,'hold_load':0xa9}
 if op not in opts:raise ValueError('unknown fixture operation')
 data=struct.pack('<BBHHB',0xd5,opts[op],sample.ticket,0x4c44,0xb1)
 return data+bytes([crc8(data)])
def packet(op='query',ticket=0,centimm=0,limit_ma=0):
 if op not in OP or not all(type(k)==int for k in [ticket,centimm,limit_ma]):raise ValueError('无效命令或单位')
 if not 0<=ticket<=65535:raise ValueError('序号越界')
 if op in ('query','off'):
  if ticket or centimm or limit_ma:raise ValueError('无参操作')
 elif not ticket:raise ValueError('缺少新状态票号')
 elif op in ('clear','keep'):
  if centimm or limit_ma:raise ValueError('清故障和续期不得携带目标')
 elif not (0<=centimm<=6600 and 100<=limit_ma<=1800 and limit_ma%10==0):raise ValueError('开度单位为 0.01 mm，电流单位为 10 mA 的整数倍')
 x=struct.pack('<BBHHB',0xd5,OP[op],ticket,centimm,limit_ma//10)
 return x+bytes([crc8(x)])
@dataclass(frozen=True)
class Reading:
 host_ns:int;reply:str;age_ms:int;seq:int;ticket:int;flags:int;state:str;fault:str;last_op:int
 mt_ticks:int|None;gap_mm:float|None;mean_ma:int|None;peak_abs_ma:int|None;servo_mv:int|None
 current_adc:int|None;imon_ma:int|None;raw6_mv:int|None;pwm_us:int
 @property
 def fresh(self):return self.age_ms<52 and self.ticket!=0
 @property
 def ready(self):return self.fresh and self.flags&71==71 and self.fault=='none'
def decode(d,ns):
 if len(d)!=30 or d[0]!=0x51 or d[1]>=5 or d[6]>=len(FAULTS) or d[7]>=len(STATES) or d[11]!=0:
  raise ValueError('未知 GV5 状态版本或报文长度')
 age=struct.unpack_from('<H',d,2)[0];ticket=struct.unpack_from('<H',d,8)[0]
 angle,gap,ma,peak,v,adc,imon,raw,pulse=struct.unpack_from('<HHhHHHHHH',d,12)
 enc=bool(d[5]&1);adc_ok=bool(d[5]&2);cal=bool(d[5]&4)
 if enc and angle>=16384 or adc_ok and adc>4095 or pulse and not 500<=pulse<=2500:
  raise ValueError('采样数据越界')
 if gap!=65535 and gap>6600:raise ValueError('开度数据越界')
 vals=(ma,peak,v,adc,imon,raw) if adc_ok else (None,)*6
 return Reading(ns,REPLIES[d[1]],age,d[4],ticket,d[5],STATES[d[7]],FAULTS[d[6]],d[10],
   angle if enc else None,gap/100 if enc and cal and gap!=65535 else None,*vals,pulse)
class GV5Link:
 def __init__(self,exchange,clock=time.monotonic_ns):
  self.transport=exchange;self.seq=0;self.verified=False;self.clock=clock;self.previous=None;self.current=None
 def rpc(self,ep,want,payload):
  self.seq=(self.seq+1)&0x3fff
  # Avoid 0 as first byte so USB stream demultiplexers cannot confuse it with ASCII.
  s=(self.seq&127)|128|((self.seq>>7)<<8)
  data=struct.pack('<HHH',s,ep|0x8000,want)+payload+struct.pack('<H',self.trailer if ep else 1)
  d=self.transport(data)
  if d[:2]!=struct.pack('<H',s|0x8000):raise ValueError('REF 序列号不匹配')
  return d[2:]
 def verify(self):
  self.verified=False;self.current=self.previous=None
  expected=profile();self.trailer=crc16(expected)
  for off in range(0,len(expected),30):
   part=expected[off:off+30]
   if part!=self.rpc(0,len(part),struct.pack('<I',off)):raise ValueError('REF 接口目录与 GV5 专用构建不符')
  if self.rpc(0,1,struct.pack('<I',len(expected))):raise ValueError('存在未经核对的 REF 扩展')
  self.verified=True
 def _exchange(self,p):
  if not self.verified:raise PermissionError('必须先核对 REF 全部端点')
  try:
   start=self.clock(); raw=self.rpc(EP,30,p)
   s=decode(raw,start)
   if self.clock()-start>=50_000_000:raise TimeoutError('USB 往返超时')
   self.current=s
   return s
  except Exception:
   self.verified=False;self.current=None;raise
 def poll(self):
  # This query may start one second of status streaming, but NEVER renews actuator authority.
  return self._exchange(packet('query'))
 def read(self):return self._exchange(b'')
 def off(self):return self._exchange(packet('off'))
 def fixture(self,op,sample):
  if sample is not self.current or sample is None or sample.ticket==self.previous or sample.age_ms+(self.clock()-sample.host_ns)/1e6>=35:raise ValueError('须提供当前实时状态')
  payload=fixture_frame(op,sample);self.previous=sample.ticket
  return self._exchange(payload)
 def submit(self,op,sample,centimm=0,limit_ma=0):
  # Caller owns the state machine and must request each new step. Never retransmit a cached packet.
  if op not in ('prepare','arm','move','keep','clear'):raise ValueError('操作不受支持')
  if sample is None or sample is not self.current:raise ValueError('不是最新读回')
  age=sample.age_ms+(self.clock()-sample.host_ns)/1e6
  if not 0<=age<35 or not sample.fresh or self.previous==sample.ticket:raise ValueError('过时或重复的命令')
  if op!='clear' and (not sample.ready or sample.gap_mm is None):raise ValueError('无有效标定、驱动许可或测量')
  acceptable={'prepare':('off',),'arm':('prepared',),'move':('on',),'keep':('starting','on'),'clear':('locked',)}
  if sample.state not in acceptable[op]:raise ValueError('状态未就绪')
  if op in ('prepare','arm') and abs(sample.gap_mm*100-centimm)>80:raise ValueError('使能只能保持当前位置')
  payload=packet(op,sample.ticket,centimm,limit_ma)
  self.previous=sample.ticket
  return self._exchange(payload)
@contextmanager
def _usb_owner(mode):
 if mode not in ("read","load","servo"): raise ValueError('未知模式')
 import usb.core,usb.util
 devs=list(usb.core.find(find_all=True,idVendor=VID,idProduct=PID))
 if len(devs)!=1:raise RuntimeError('需要唯一的 REF 设备')
 dev=devs[0];claimed=False
 try:
  it=dev.get_active_configuration()[(2,0)]
  ep={e.bEndpointAddress:e for e in it}
  if (it.bInterfaceClass,it.bInterfaceSubClass)!=(0,1) or set(ep)!={0x03,0x83} or any(e.wMaxPacketSize!=64 or usb.util.endpoint_type(e.bmAttributes)!=usb.util.ENDPOINT_TYPE_BULK for e in ep.values()):
   raise RuntimeError('未知接口配置')
  usb.util.claim_interface(dev,2);claimed=True
  tr=struct.pack('<H',crc16(profile()))
  def xfer(data):
   a=struct.unpack_from('<H',data,2)[0]
   is_dir=(a==0x8000 and len(data)==12 and data[-2:]==b'\x01\x00')
   is_read=(a==0x8000|EP and len(data) in (8,16) and data[-2:]==tr and data[6:-2] in (b'',packet()))
   allowed=is_dir or is_read
   if a==0x8000|EP and len(data)==16 and data[-2:]==tr and mode!='read':
    m=data[6:-2]
    perms=({0x10,0x54,0x87,0x98,0xa9} if mode=='load' else {0x10,0x21,0x32,0x43,0x54,0x65})
    allowed=allowed or (m[0]==0xd5 and m[1] in perms and m[-1]==crc8(m[:-1]))
   if not allowed:raise PermissionError('当前接口不允许此命令')
   if ep[3].write(data,timeout=80)!=len(data):raise IOError('USB 短写')
   return bytes(ep[0x83].read(64,timeout=80))
  yield GV5Link(xfer)
 finally:
  try:
   if claimed:usb.util.release_interface(dev,2)
  finally:usb.util.dispose_resources(dev)
def observe_only():
 return _usb_owner('read')
@contextmanager
def isolated_fixture(mode,*,isolation_confirmed=False):
 # Explicit, attended bench use only. No commands are sent on entry or repeated on a timer.
 if isolation_confirmed is not True or mode not in ('load','servo'):
  raise PermissionError('仅供已隔离关节动力、完成接线及急停核验的空载台架使用')
 with _usb_owner(mode) as link:
  link.verify()
  try:yield link
  finally:
   if link.verified:link.off()
def capture(link,seconds,filename):
 link.verify()
 until=time.monotonic()+seconds;last=None;next_query=0;count=0;missed=0
 with open(filename,'x',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(Reading.__annotations__));w.writeheader()
  while time.monotonic()<until:
   if time.monotonic()>=next_query:
    s=link.poll();next_query=time.monotonic()+.4
   else:s=link.read()
   if s.fresh and s.seq!=last:
    if last is not None:missed+=((s.seq-last)&255)-1
    last=s.seq;w.writerow(asdict(s));count+=1
   time.sleep(.005)
 if count<2:raise RuntimeError('没有连续有效样本，不能把空文件当作采样通过')
 return count,missed
if __name__=='__main__':
 a=argparse.ArgumentParser(description='GV5 采样记录。默认只检查本地接口描述，不通信。')
 a.add_argument('--observe',action='store_true',help='现场授权后才执行。只读 REF，发送查询以请求夹爪遥测，不使能、不驱动。')
 a.add_argument('--seconds',type=float,default=5)
 a.add_argument('--out',type=Path)
 args=a.parse_args()
 if not args.observe:
  d=profile();print('离线目录校验',len(d),'字节，端点',EP,'CRC',hex(crc16(d)))
 elif args.out is None or not .5<=args.seconds<=120:a.error('请指定未使用的 --out 文件和 0.5 至 120 秒的时长')
 else:
  with observe_only() as link:print('记录数和推算丢帧数',capture(link,args.seconds,args.out))
