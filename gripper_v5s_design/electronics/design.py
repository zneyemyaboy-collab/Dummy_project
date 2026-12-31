"""S62 compact CAN interface. Physical layout, population and pin map. mm."""
import json,math,csv,re,sys
from pathlib import Path
from dataclasses import dataclass,asdict
BASE=Path(__file__).resolve().parents[1]
OUT=BASE/'output/pcb'
G='GND'; V='3V3'; R='VBUCK'; S='SWITCH'; I='VIN'; N=''
def nat(k):
 return [int(i) if i.isdigit() else i for i in re.split(r'(\d+)',k)]
def turn(x,y,rot):
 return [(x,y),(-y,x),(-x,-y),(y,-x)][(rot%360)//90]
@dataclass
class Pad:
 num:str
 x:float
 y:float
 w:float
 h:float
 drill:float=0.
 kind:str='rect'
 net:str=''
 role:str=''
 def place(self,dx,dy,rot):
  x,y=turn(self.x,self.y,rot);w,h=(self.h,self.w) if rot%180 else (self.w,self.h)
  return Pad(self.num,round(x+dx,5),round(y+dy,5),w,h,self.drill,self.kind,self.net,self.role)
def pair(d,w,h):
 return [Pad(str(i+1),v,0,w,h) for i,v in enumerate([-d/2,d/2])]
def single(n,pitch,d,w,drill,ht=None):
 return [Pad(str(i+1),(i-(n-1)/2)*pitch,d,w,ht or w,drill,'oval' if i else 'rect') for i in range(n)]
def soic(n,pitch,dx,w,h):
 return [Pad(str(i+1),(-1 if i<n//2 else 1)*dx/2,(min(i,n-1-i)-(n//2-1)/2)*pitch,w,h) for i in range(n)]
def quad(n,pitch,dx,w,h):
 r=[]
 for i in range(n):
  t=i//(n//4)
  x,y=turn(-dx/2,(i%(n//4)-(n//4-1)/2)*pitch,-90*t)
  r.append(Pad(str(i+1),x,y,*((h,w) if t%2 else (w,h))))
 return r
# package -> physical envelope (x,y,width,height,normal height), local lands
pk={
 '0603':((0,0,1.65,.85,.92),pair(1.6,.92,.98)),
 '0805':((0,0,2.05,1.3,1.4),pair(2,1.04,1.4)),
 '1206':((0,0,3.25,1.65,1.8),pair(3.1,1.32,1.82)),
 '1210':((0,0,3.3,2.6,2.6),pair(3.1,1.32,2.8)),
 '2512':((0,0,6.4,3.3,1.1),pair(5.4,2.2,3.6)),
 '2410':((0,0,6.2,2.65,2.7),pair(5.3,2.2,3.2)),
 'SMA':((0,0,5.4,2.8,2.6),pair(4.2,2.15,2.15)),
 'SMB':((0,0,5.6,3.8,2.6),pair(4.5,2.3,2.6)),
 'SOD123':((0,0,3.85,1.8,1.65),pair(3.05,1.35,1.45)),
 'CANPROT':((0,0,2.95,2.6,1.3),[Pad('1',-.95,.98,.68,1.05),Pad('2',.95,.98,.68,1.05),Pad('3',0,-.98,.68,1.05)]),
 'SO8':((0,0,6.2,5.0,1.75),soic(8,1.27,5.4,1.55,.6)),
 'DDA8':((0,0,6.2,5.0,1.72),soic(8,1.27,5.4,1.55,.6)+[Pad('9',0,0,2.50,3.2)]),
 'RGE24':((0,0,4,4,1.05),quad(24,.5,3.825,.58,.24)+[Pad('25',0,0,2.7,2.7)]),
 'LQFP48':((0,0,9.2,9.2,1.65),quad(48,.5,8.5,1.5,.28)),
 'XTAL3225':((0,0,3.25,2.55,1.0),[Pad(str(i+1),x,y,1.4,1.15) for i,(x,y) in enumerate([(-1.1,.85),(1.1,.85),(1.1,-.85),(-1.1,-.85)])]),
 'ZH6':((0,0,11.6,4.6,6.1),single(6,1.5,0,1.17,.75,1.85)),
 'PH6':((0,0,14.1,5.2,6.5),single(6,2,0,1.48,.93,1.72)),
 'JR3':((0,0,7.8,2.6,9),single(3,2.54,0,1.9,1.05)),
 'SIP12':((0,2.08,30.8,6.1,13.0),single(12,2.54,0,1.95,1.2)),
 'RAD65':((0,0,6.65,6.65,10.8),single(2,2.5,0,1.68,.85)),
 'LINK':((0,0,5.1,2.54,6.35),single(2,2.54,0,1.9,1.03)),
 'HDR6':((0,0,12.2,2.2,6.7),single(6,2,0,1.45,.86)),
 'WIRE6':((0,0,5.4,3.5,.35),[Pad(str(i+1),(i%3-1)*2,(i//3-.5)*2,1.4,1.4,.78,'oval' if i else 'rect') for i in range(6)]),
 'TP':((0,0,1.05,1.05,.05),[Pad('1',0,0,1.05,1.05,0,'oval')]),
 'M2':((0,0,5.4,5.4,0),[Pad('1',0,0,2.36,2.36,2.36,'npth')]),
 'M16':((0,0,3.35,3.35,0),[Pad('1',0,0,1.9,1.9,1.9,'npth')]),
}
@dataclass
class Comp:
 ref:str
 val:str
 pkg:str
 x:float
 y:float
 rot:int
 body:list
 group:str
 pads:list
 notes:str
 def pin(self,num):
  return next(p for p in self.pads if p.num==str(num))
class Board:
 def __init__(self,tag):
  self.tag=tag;self.parts={}
  self.w,self.h=62.,28.
  self.route=[];self.vias=[]
  self.outline=outline(tag)
 def add(self,ref,val,pkg,x,y,nets,rot=0,group='CORE',note='',labels=''):
  assert ref not in self.parts,ref
  (dx,dy,w,h,z),pads=pk[pkg];dx,dy=turn(dx,dy,rot)
  if rot%180:w,h=h,w
  pads=[p.place(x,y,rot) for p in pads]
  if type(nets)==dict:nets=[nets.get(int(p.num),'') for p in pads]
  assert len(pads)==len(nets),ref
  if isinstance(labels,str):labels=labels.split()
  if labels:assert len(labels)==len(pads),(ref,labels)
  for i,p in enumerate(pads):
   p.net=nets[i];p.role=labels[i] if labels else str(i+1)
  self.parts[ref]=Comp(ref,val,pkg,x,y,rot,[x+dx,y+dy,w,h,z],group,pads,note)
 def passive(self,ref,val,x,y,n1,n2,rot=0,pkg='0603',group='CORE',note=''):
  self.add(ref,val,pkg,x,y,[n1,n2],rot,group,note)
 def pin(self,id):
  u,n=id.split('.');return self.parts[u].pin(n)
 def pads(self):
  return [(u.ref+'.'+p.num,p) for u in self.parts.values() for p in u.pads]
 def nets(self):
  out={}
  for label,p in self.pads():
   if p.net:out.setdefault(p.net,[]).append(label)
  return out
 def save(self):
  dest=OUT/'S62';dest.mkdir(exist_ok=True,parents=True)
  (dest/'design.json').write_text(json.dumps(dict(tag=self.tag,w=self.w,h=self.h,outline=self.outline,parts=[asdict(p) for p in self.parts.values()],traces=self.route,vias=self.vias),ensure_ascii=False,indent=1),encoding='utf8')
  with (dest/'BOM.csv').open('w',encoding='utf-8-sig',newline='') as f:
   wr=csv.writer(f);wr.writerow(['位号','值或型号','封装','用途组','中心X mm','中心Y mm','顺时针角度','说明'])
   for key in sorted(self.parts,key=nat):
    u=self.parts[key];wr.writerow([u.ref,u.val,u.pkg,u.group,u.x,u.y,u.rot,u.notes])
  with (dest/'pins.csv').open('w',encoding='utf-8-sig',newline='') as f:
   wr=csv.writer(f);wr.writerow(['焊盘','引脚','网络','X mm','Y mm','铜宽','铜高','孔径','类型'])
   for key,p in self.pads():wr.writerow([key,p.role,p.net or 'NC',p.x,p.y,p.w,p.h,p.drill,p.kind])
# Additional top-mounted footprints. Board coordinates (+x right,+y down) as in placement drawing.
pk['WIREIN']=((0,0,4.4,6.55,.50),[Pad(str(j+1),(j%2-.5)*2.21,(1-j//2)*2.25,1.71,1.67,1.0,'rect' if j==0 else 'oval') for j in range(6)])
pk['W4']=((0,0,4.12,4.14,.50),[Pad(str(j+1),(j%2-.5)*2.22,(j//2-.5)*2.24,1.74,1.74,1.0,'oval' if j else 'rect') for j in range(4)])
pk['SIP3']=((0,1.75,12.2,8.,10.60),single(3,2.54,0,1.94,1.14))
pk['SWD5']=((0,0,8.1,1.63,.03),[Pad(str(i+1),(i-2)*1.72,0,1.18,1.48) for i in range(5)])
pk['SOT23_5']=((0,0,3.02,3.23,1.42),[Pad(str(i+1),x,y,.63,1.1)for i,(x,y)in enumerate([(-.95,1.27),(0,1.27),(.95,1.27),(.95,-1.27),(-.95,-1.27)])])
pk['JMP']=((0,0,2.3,1.65,.1),pair(1.32,.93,1.35))
pk['ALU5']=((0,0,5.32,5.32,6.00),single(2,2.0,0,1.47,.81))
def outline(tag='A'):
 # Round reliefs over the four fixed J5 rear stand-offs. Free wiring at either end.
 def arc(x,y,r,a,b):
  return [(round(x+r*math.cos(math.radians(d)),5),round(y+r*math.sin(math.radians(d)),5)) for d in range(a,b+(1 if b>a else -1),15 if b>a else -15)]
 h=1.35;w=62.;H=28.
 t=arc(h,h,h,180,270)
 for x in (27.,53.):
  t.append((x-3.68,0));t+=arc(x,1.,3.68,180,0);t.append((x+3.68,0))
 t+=arc(w-h,h,h,270,360)
 t+=arc(w-h,H-h,h,0,90)
 for x in (53.,27.):
  t.append((x+3.68,H));t+=arc(x,27.,3.68,0,-180);t.append((x-3.68,H))
 t+=arc(h,H-h,h,90,180)
 return t
def controller():
 b=Board('A');add=b.add
 def parts(group,items):
  for r,v,x,y,a,c,rot,*opts in items:
   b.passive(r,v,x,y,a,c,rot,opts[0] if opts else '0603',group,opts[1] if len(opts)>1 else '')
 m={1:V,2:'LED_N',5:'OSCIN',6:'OSCOUT',7:'NRST',8:G,9:'AVDD',10:'I_SENSE',11:'RAW_ADC',12:'VS_ADC',13:'IA_ADC',
    18:'TYPE',20:'BOOT1',23:G,24:V,25:'PG',26:'CMD_EN',27:'FLT_N',28:'EN_READ',29:'DIR',
    30:'BUS_TX',31:'BUS_RX',34:'SWDIO',35:G,36:V,37:'SWCLK',44:'BOOT0',45:'CAN_RX',46:'CAN_TX',47:G,48:V}
 add('U1','STM32F103CBT6','LQFP48',41.,10.8,m,0,'CORE','PB8/PB9 重映射 CAN，PA9/PA10 使用 USART1，PA8 高电平允许发送。','VBAT PC13 PC14 PC15 PD0 PD1 NRST VSSA VDDA PA0 PA1 PA2 PA3 PA4 PA5 PA6 PA7 PB0 PB1 PB2 PB10 PB11 VSS2 VDD2 PB12 PB13 PB14 PB15 PA8 PA9 PA10 PA11 PA12 PA13 VSS3 VDD3 PA14 PA15 PB3 PB4 PB5 PB6 PB7 BOOT0 PB8 PB9 VSS1 VDD1')
 add('Y1','12MHz CL12pF','XTAL3225',32.8,9.85,['OSCIN',G,'OSCOUT',G],180,'CORE','3225 四焊盘，1/3 信号。','XI CASE XO CASE')
 parts('CORE',[
 ('C1','100n',34.25,7.35,V,G,180),('C2','100n',44.5,16.90,V,G,0),
 ('C3','100n',47.50,8.4,V,G,90),('C4','100n',37.1,4.6,V,G,0),
 ('C5','4.7u 10V',34.1,5.25,V,G,180,'0805'),
 ('C6','100n',34.45,13.1,'AVDD',G,180),('C7','1u',31.45,13.1,'AVDD',G,180),
 ('FB1','BLM18AG601SN1',31.8,14.60,'AVDD',V,180),
 ('C8','18p C0G',30.15,8.15,'OSCIN',G,90),('C9','18p C0G',30.15,11.1,'OSCOUT',G,90),
 ('R1','10k',34.7,14.55,'NRST',V,0),('C10','100n',34.7,16.,'NRST',G,0),
 ('R2','10k',39.95,4.5,'BOOT0',G,180),('R3','10k',41.6,17.,'BOOT1',G,180),
 ('R4','1k',32.15,3.34,V,'LED_A',0),('L1','GREEN LED',33.8,1.70,'LED_N','LED_A',0,'0603','阴极焊盘 1，PC13 灌电流。'),
 ('R37','10k',40.89,19.84,'TYPE',G,90,'0603','A、B 都装。'),
 ('R38','1k B only',42.28,19.84,'TYPE',V,90,'0603','仅 B 装，识别脚高。')])
 add('J4','SWD POGO','SWD5',42.,1.82,[G,'SWCLK','SWDIO','NRST',V],0,'CORE','探针接口，3V3 仅供 VTref。','GND CLK IO RESET VREF')
 add('J1','BUS IN','WIREIN',3.,4.30,['BUS24','BUS24','CANL','CANH',G,G],0,'BUS','焊线至原六针插头。按方焊盘起，先同排左到右，再往上。','24V 24V CANL CANH GND GND')
 add('U2','SN65HVD232D','SO8',12.14,4.27,['CAN_TX',G,V,'CAN_RX',N,'CANL','CANH',N],180,'BUS','不装第二个终端。','D GND VCC R NC L H NC')
 add('D3','PESD1CAN','CANPROT',6.90,4.04,['CANL','CANH',G],90,'BUS','SOT23，1/2 线路。','L H G')
 parts('BUS',[
 ('R5','120R DNP',6.9,7.40,'CANL','CANH',0,'0805','预留，确认总线两端后决定。'),
 ('C11','100n',16.92,4.60,V,G,90),('C12','1u',17.1,1.55,V,G,0),
 ('R6','10k',12.2,8.02,'CAN_TX',V,0)])
 add('U3','TSR 1-2490 / 1-24150','SIP3',12.18,12.56,[I,G,R],0,'POWER','按档位二选一。A 用 9 V，B 用 15 V。不可插错。','VIN GND VOUT')
 parts('POWER',[
 ('F1','1.25A/1.6A T 63VDC',2.71,12.00,'BUS24','FUSED',90,'2410','A 1.25A，B 1.6A，另核直流分断额定与线束。'),
 ('D1','SS56',2.95,19.4,I,'FUSED',270,'SMB','阴极 1 朝输入滤波。'),
 ('D2','SMBJ24A',4.05,25.43,I,G,0,'SMB','仅瞬态抑制，不能保证钳在 36 V 以内。'),
 ('C14','10u 50V',6.90,20.98,I,G,90,'1210','确认直流偏压降容。'),
 ('C16','10u 35V',15.91,21.36,R,G,90,'1210')])
 add('C15','22u 50V','ALU5',11.35,24.65,[I,G],180,'POWER','核对高度、纹波。','+ -')
 add('U4','TPS7B8733QDDARQ1','DDA8',22.2,9.15,[V,N,N,N,G,N,N,R,G],180,'POWER','散热盘填孔，确认 B 模式低压差稳压器温升。','OUT NC DLY NC GND PG NC IN EP')
 parts('POWER',[
 ('C17','2.2u 50V',20.32,13.4,R,G,90,'0805'),('C18','10u 10V',26.9,9.65,V,G,270,'0805'),
 ('C19','100n',28.59,10.39,V,G,90)])
 add('U5','TPS26630RGER','RGE24',22.55,19.30,[R,R,N,N,R,'UV','OV',G,'SOFT','ILIM',N,'SW_EN','I_SENSE','FLT_N','PGTH','PG',S,S,N,N,N,N,N,N,G],0,'EFUSE','默认关断。过压、欠压与检测门限随物料表区分。','IN IN B_GATE DRV IN_SYS UVLO OVP GND DV/DT ILIM MODE SHDN IMON FLT PGTH PGOOD OUT OUT NC NC NC NC NC NC EP')
 parts('EFUSE',[
 ('C20','1u 50V',19.23,16.85,R,G,270,'0805'),
 ('R13','56.2k / 95.3k',18.50,21.16,R,'UV',90),('R14','10k',18.50,24.15,'UV',G,90),
 ('R15','78.7k / 137k',19.95,23.84,'OV',R,90),('R16','10k',19.93,26.43,'OV',G,0),
 ('C21','22n 25V',21.38,23.84,'SOFT',G,90),('R17','22.6k 0.1%',22.82,23.84,'ILIM',G,90),
 ('R18','10k',26.58,22.51,'SW_EN',G,0),
 ('R20','22k 0.1%',26.49,21.03,'I_SENSE',G,0),
 ('R21','54.9k / 102k',27.26,19.25,'PGTH',S,180),('R22','10k',30.02,19.25,'PGTH',G,0),
 ('R23','10k',29.93,21.50,'FLT_N',V,90),('R24','10k',60.58,17.57,'PG',V,270),
 ('R25','470R',47.78,17.4,'CMD_EN','JP_IN',0),('R26','1k',47.78,18.85,'EN_READ','SW_EN',0),
 ('R27','82k',26.08,13.85,R,'RAW_ADC',90),('R28','10k',27.5,13.85,'RAW_ADC',G,270),
 ('C22','10n',28.93,13.85,'RAW_ADC',G,270),
 ('R29','82k',27.29,16.36,S,'VS_ADC',0),('R30','10k',30.15,16.42,'VS_ADC',G,0),
 ('C23','10n',27.56,7.25,'VS_ADC',G,0),
 ('C24','1u 35V',27.66,17.82,S,G,0,'0805'),
 ('D4','SS14',45.62,23.45,'OUT',G,180,'SMA'),
 ('R31','6.8k',44.88,20.60,'OUT',G,0,'0805')])
 add('JP1','NO POWER','JMP',47.9,20.44,['JP_IN','SW_EN'],180,'EFUSE','默认开路。控制器不能自行绕过。','CMD EN')
 add('C25','22u 35V','1210',40.6,24.94,['OUT',G],90,'EFUSE','直流有效容量及再生回灌需实测。','+ -')
 add('U6','INA240A1DR','SO8',34.96,20.41,['OUT',G,V,N,'IA_OUT',V,G,S],180,'CURRENT','REF2=3V3，REF1=GND。独立校零。','IN- GND REF2 NC OUT VS REF1 IN+')
 parts('CURRENT',[
 ('R35','50mR 1% 1W',34.96,25.36,S,'OUT',0,'2512','金属片开尔文引出，20 V/V。'),('C26','100n',39.52,20.04,V,G,90),
 ('R36','1k',37.69,16.87,'IA_OUT','IA_ADC',0),('C27','100n',39.67,17.27,'IA_ADC',G,90)])
 add('J2','MOTOR HARNESS','W4',59.15,25.0,['OUT',G,'DATA_A','DATA_B'],0,'PORT','输出焊线，A 末端为 TTL 三芯，B 末端为独立 RS485 线束。使用不同插头。','V+ GND DATA_A DATA_B')
 add('U7','THVD1450D','SO8',55.8,17.15,['BUS_RX','DIR','DIR','BUS_TX',G,'DATA_A','DATA_B',V],180,'PORT','只装 B。','R REN DE D GND A B VCC')
 add('U8','SN74LVC1G126DBVR','SOT23_5',55.4,8.41,['DIR','BUS_TX',G,'TX_DXL',V],0,'PORT','只装 A。接收时高阻。','OE A GND Y VCC')
 parts('PORT',[('R32','47R A only',59.75,8.,'TX_DXL','DATA_A',270),
 ('R33','220R A only',59.75,11.42,'DATA_A','BUS_RX',90),
 ('R34','47k',47.71,12.0,'DIR',G,90),
 ('R39','10k',49.40,11.74,'BUS_RX',V,90),
 ('R40','120R B DNP',51.17,17.92,'DATA_A','DATA_B',90,'0805'),
 ('C28','100n B only',51.1,14.57,V,G,90),
 ('C29','100n A only',52.38,8.73,V,G,90),
 ('R41','10k A only',59.48,4.38,'DATA_A',V,90),
 ('R42','10k',49.51,7.83,'BUS_TX',V,90)])
 # Distinct pigtails. TVS assembly variant must match the line type.
 add('D5','PESD1CAN B only','CANPROT',50.91,21.24,['DATA_A','DATA_B',G],180,'PORT','仅双线版本。','A B GND')
 for i,(x,y,n) in enumerate([(19.65,1.58,G),(15.92,25.74,I),(47.71,2.16,V),(21.12,3.73,R),(22.35,26.23,S),(56.84,21.95,'DATA_A'),(27.7,5.95,'I_SENSE'),(24.64,12.99,'RAW_ADC'),(20.22,5.05,G),(58.43,21.08,'PG'),(60.74,21.2,'FLT_N'),(32.7,16.31,'IA_OUT'),(46.47,26.4,'OUT')]):
  add('TP'+str(i+1),n,'TP',x,y,[n],group='TEST',note='测试盘无锡膏。')
 return b
if __name__=='__main__':
 b=controller()
 print(b.tag,len(b.parts),len(b.pads()),len(b.nets()))
