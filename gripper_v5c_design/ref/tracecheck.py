"""Validate hand-copied 28D CAN readback rows. Never opens a USB, CAN or serial interface.
Normal mode always reads the actual-response column; --selftest is explicitly synthetic.
"""
from pathlib import Path
import csv,sys,json,argparse,hashlib
R=Path(__file__).resolve().parents[1]
NODE=0x3f0;GROUP=0x3f1
EXPECTED=[0x40,0x82,0x83,0x88,0x8a,0x8c,0x8d,0x98,0x9d,0x31,0x38,0x3a,0x3e,0x32,0xf1]
def digest(q):return (NODE+sum(q))&255
def rx(code,raw):
 if len(raw)<3 or len(raw)>8:raise ValueError('DLC 越界')
 if raw[0]!=code:raise ValueError('功能码不符合请求')
 if digest(raw[:-1])!=raw[-1]:raise ValueError('校验不符。确认 ID 和校验方式，禁止自动降级')
 f=raw[1:-1];v=int.from_bytes(f,'big')
 if code==0x40:
  if len(raw)not in(6,7):raise ValueError('版本帧长度未识别')
  if f[0]&15!=6:raise ValueError('硬件型号不属于 28D CAN')
  if f[0]>>4!=1 or f[-1]!=0x20:raise ValueError('校准位或引导程序类型异常')
  return {'model_dlc':len(raw),'fw':int.from_bytes(f[1:-1],'big'),'hw':f[0]&15,'boot':f[-1]}
 lens={0x31:8,0x38:6,0x3a:3,0x3e:3,0x32:4,0xf1:3,0x82:3,0x83:4,0x88:3,0x8a:3,0x8c:4,0x8d:4,0x98:6,0x9d:7}
 if len(raw)!=lens[code]:raise ValueError(f'长度不符。收到 {len(raw)}，期待 {lens[code]}')
 if code==0x31:
  signed=int.from_bytes(f,'big',signed=True)
  if abs(signed)>2000000:raise ValueError('计数超出适配器范围')
  return {'ticks':signed,'raw':signed&16383}
 if code==0x38:
  volts=v>>16;ma=v&65535
  if not 12000<=volts<=24000 or ma==65535:raise ValueError('电压越界或电流无效。先检查母线和量纲')
  return {'telemetry_mv':volts,'drive_current_ma':ma}
 if code==0x32:
  rpm=int.from_bytes(f,'big',signed=True)
  if abs(rpm)>1:raise ValueError('初检需保持静止')
  return rpm
 if code==0x83:
  if not 100<=v<=1500:raise ValueError('相电流设定不在本评审范围')
  return v
 if code==0x98:
  if not 120<=v<=250:raise ValueError('未读到已验证的心跳保护时间')
  return v
 if code==0x9d:
  if f[0]!=1 or not int.from_bytes(f[1:3],'big') or not int.from_bytes(f[3:],'big'):raise ValueError('偏差保护无效')
  return {'enabled':True,'time_raw':int.from_bytes(f[1:3],'big'),'offset_raw':int.from_bytes(f[3:],'big')}
 target={0x82:5,0x8a:3,0x88:1,0x8c:0x100,0x8d:GROUP,0x3a:0,0x3e:0,0xf1:1}[code]
 if v!=target:raise ValueError(f'预检期望值 {target}，实收 {v}')
 return v
def scan(f,synth=False):
 a=[];seen=set()
 with f.open(encoding='utf-8-sig',newline='')as v: rows=list(csv.reader(v))
 if len(rows)!=16 or any(len(q)!=7 for q in rows):raise ValueError('请保持原表 15 行数据与列序')
 for j,(n,p,id,d,tx,sim,measured)in enumerate(rows[1:]):
  q={'row':j+1,'name':p,'code':f'{EXPECTED[j]:02X}'}
  try:
   request=bytes.fromhex(tx);r=bytes.fromhex(sim if synth else measured)
   if int(id,0)!=NODE or len(request)!=int(d)or digest(request[:-1])!=request[-1]:raise ValueError('请求或 ID 已被修改')
   expect=bytes([0,EXPECTED[j]]) if 1<=j<=8 else bytes([EXPECTED[j]])
   if request[:-1]!=expect:raise ValueError('请求行次序或功能码不匹配')
   if not r:raise ValueError('未填写现场应答')
   q['value']=rx(EXPECTED[j],r);q['ok']=True;seen.add(EXPECTED[j])
  except (ValueError,IndexError)as e:q.update(ok=False,reason=str(e))
  a.append(q)
 # A synthetic example must never be used as proof of commissioning.
 duplicate=all(r[5].replace(' ','').lower()==r[6].replace(' ','').lower()for r in rows[1:])
 return {'source':'SYNTHETIC'if synth else 'USER_CAPTURE','transport_only':True,'drive_permitted':False,
         'matching_rows':len(seen),'all_present_and_consistent':len(seen)==15 and not duplicate and not synth,
         'same_as_example':duplicate,'checks':a}
if __name__=='__main__':
 p=argparse.ArgumentParser(description='离线核对表格，无硬件通信')
 p.add_argument('file',nargs='?',type=Path,default=R/'output/接口/CAN-只读联调表.csv')
 p.add_argument('--selftest',action='store_true')
 arg=p.parse_args()
 x=scan(arg.file,arg.selftest);print(json.dumps(x,ensure_ascii=False,indent=1))
 if arg.selftest and x['matching_rows']!=15:sys.exit(1)
