"""Operator-facing inventory, calibration and one-board commissioning files."""
import json,csv,math
from pathlib import Path
R=Path(__file__).resolve().parents[1];O=R/'output'
def write(p,a):
 with p.open('w',encoding='utf-8-sig',newline='')as f:csv.writer(f).writerows(a)
def bom():
 p=R.parent/'gripper_v5s_design/output/机械用料与紧固件.csv'
 data=list(csv.reader(p.open(encoding='utf-8-sig')))
 a=[data[0]]
 for row in data[1:]:
  kind,code,name,num,material,note,path=row
  if kind.startswith('A')or code in ('S62','S01','S02','HS'):continue
  if kind=='共用':kind='腕部'
  if code=='L':
   name='zRed v1.3 版 P2 双接口转接线';material='匹配端子的双正双负线、CAN 双绞对';note='3、4 接 CAN_L/H 至 J3.1/2。1、2 正和 5、6 地待实测后接 J1。若 3、4 为地则停用。禁止按 22 AWG 直接压 26 至 32 AWG 端子。';path='接口/B-CAN-线束表.csv'
  if code=='BD':
   name='MKS SERVO28D CAN 2830 MT';material='原生成品驱动，1 块';note='如购买电机驱动套件，BC 与 BM 不重复购。参考 V1.0.9，需 0x38 实测回读，确认心跳及保护。';path='B/CAN28D-tail.step'
  if code=='BC':note='无外笼。D 轴 Ø5 前伸 14.2，孔距 23×23，端盖和尾磁铁要与 28D 匹配。只按实购件定孔。'
  if code=='B02':
   name='CAN 端盖';note='正极和地、CAN、相线分口，板背预留 8 mm，现有模型使用低型出线 6.6 mm。接触台搭在电机金属端面，严禁压 PCB。'
  if code=='B10':name='精细夹指';note='36.5 长，端面 5.8 宽。另一侧绕 Z 转 180°。保留较宽指腹。'
  if code=='B11':name='精细指垫';note='厚 1.35，长 28.75，末端横向收窄。指尖平整，指腹有纹。先核胶厚和剥离。'
  if code=='K02':name='B 单板版相机底座';note='仅用 K02-B-Yoke，与 B01 两颗螺钉固定。'
  if code=='K01':name='俯仰托架';note='内孔距 48×33，暂定相对工具轴 44°。'
  if code=='K':note='OV5647。单独供电，与机械臂 CAN 控制链路独立。'
  if code=='K01' or code=='K02':path=next((O/'camera').glob(code+'-*.step')).relative_to(O).as_posix()
  if code[:1]=='B' and code[1:].isdigit():path=next((O/'B/parts').glob(code+'-*.step')).relative_to(O).as_posix()
  path=path.replace(chr(92),'/')
  a.append([kind,code,name,num,material,note,path])
 a.append(['线束','F','源端支路保护',1,'与线束及直流电源匹配','按额定条件选择，保留原系统独立切电。板载保护不能代替源端保护。',''])
 assert all((O/x[-1]).exists()for x in a[1:] if x[-1])
 write(O/'B-CAN-装配清单.csv',a)
 print('BOM',len(a)-1)
def calibration():
 p=O/'calibration'
 blank={'origin':'UNMEASURED','unit':'','address_audited':False,'boot_disarmed':False,'no_auto_home':False,'contact_tested':False,'voltage_tested':False,'limit_tested':False,
 'heartbeat_tested':False,'direction_tested':False,'physical_cutoff':False,'current_38_verified':False,'no_wrap':False,'motor_ma':None,'contact_ma':None,'cut_ma':None,'heartbeat_ms':None,'rpm':None,'min_mv':None,'max_mv':None,'model_dlc':None,'fw':None,'knots':[[x*100,None]for x in range(0,67,11)],
 'joint_system_verified':False,'j6_reverse':None,'j6_ratio':None,'j6_lo':None,'j6_hi':None}
 (p/'28D-blank.json').write_text(json.dumps(blank,ensure_ascii=False,indent=2),encoding='utf8')
 rows=[['指型','动作方向','净开度 mm','0x31 累计值','模 16384 原码','0x38 电压 mV','0x38 电流 mA','参考电流 mA','速度 rpm','温度 ℃','备注']]
 for t in ('细指','短指'):
  for d in ('开','合'):
   for i in range(0,67,11): rows.append([t,d,i if d=='开' else 66-i]+['']*8)
 write(p/'七点标定-实测空表.csv',rows)
 a=[['净距 mm','相对半开电机角度 °','相对半开计数绝对值（理论）','标准指腹 TCP mm','精细区 TCP mm','端面到腕心 mm']]
 for j in range(133):
  g=j/2;rad=-(g-33)/12
  a.append([g,round(math.degrees(rad),5),round(abs(rad)*16384/(2*math.pi),4),192.25,207.20,209.75])
 write(p/'名义行程-非标定数据.csv',a)
 (p/'tool-points.json').write_text(json.dumps(dict(units='mm',relative_to='Mini8 output, X opening, Z outward',wrist_to_output=95.6,grip_center=[0,0,96.65],fine_pick=[0,0,111.6],tip_end=[0,0,114.15],tip_clearance_relative_to_J6=147.25,measurement='NOMINAL_ONLY',old_finger_tip_z=108.15),indent=2),encoding='utf8')
def can_template():
 a=[['序号','用途','标准ID','DLC','只读请求 / 十六进制','模拟回包 / 非实测','现场回包（留空）']]
 tags=['硬件与固件版本','控制模式','工作电流设定','过流保护','CAN 速率','应答方式','保留组号','心跳保护','偏差保护','编码器','电压和电流','使能状态','堵转状态','转速','运行状态']
 for i,s in enumerate((R/'work/test/transcript.txt').read_text().splitlines()):
  _,node,tx,rx=s.split()
  for f in [tx,rx]:
   q=bytes.fromhex(f)
   assert (int(node,16)+sum(q[:-1]))&255==q[-1]
  assert node=='3F0' and (len(tx)==4 or len(tx)==6 and tx.startswith('00'))
  a.append([i+1,tags[i],'0x'+node,len(tx)//2,' '.join(f'{t:02X}'for t in bytes.fromhex(tx)),' '.join(f'{t:02X}'for t in bytes.fromhex(rx)),''])
 assert len(a)==16
 write(O/'接口'/'CAN-只读联调表.csv',a)
if __name__=='__main__':bom();calibration();can_template()
