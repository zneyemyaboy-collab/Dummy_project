"""GV5 electronic source. Millimetres, placement viewed from component side; x right, y down.
TOP layer only assembly. A is control/power, B is the passive SPI pick-up board.
"""
import json,math,csv,re,sys
from pathlib import Path
from dataclasses import dataclass,asdict
BASE=Path(__file__).resolve().parents[1]
OUT=BASE/'output/pcb'
G='GND'; V='3V3'; R='RAW6'; S='VSERVO'; I='VIN'; N=''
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
  self.w,self.h=(76.,34.) if tag=='A' else (16.,40.5)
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
  dest=OUT/self.tag;dest.mkdir(exist_ok=True,parents=True)
  (dest/'design.json').write_text(json.dumps(dict(tag=self.tag,w=self.w,h=self.h,outline=self.outline,parts=[asdict(p) for p in self.parts.values()],traces=self.route,vias=self.vias),ensure_ascii=False,indent=1),encoding='utf8')
  with (dest/'BOM.csv').open('w',encoding='utf-8-sig',newline='') as f:
   wr=csv.writer(f);wr.writerow(['位号','值或型号','封装','用途组','中心X mm','中心Y mm','顺时针角度','说明'])
   for key in sorted(self.parts,key=nat):
    u=self.parts[key];wr.writerow([u.ref,u.val,u.pkg,u.group,u.x,u.y,u.rot,u.notes])
  with (dest/'pins.csv').open('w',encoding='utf-8-sig',newline='') as f:
   wr=csv.writer(f);wr.writerow(['焊盘','引脚','网络','X mm','Y mm','铜宽','铜高','孔径','类型'])
   for key,p in self.pads():wr.writerow([key,p.role,p.net or 'NC',p.x,p.y,p.w,p.h,p.drill,p.kind])
def outline(tag):
 # CAD ordinates. Rounded edges sampled in 15 degree steps.
 def arc(x,y,r,a):
  return [(round(x+r*math.cos(math.radians(deg)),5),round(y+r*math.sin(math.radians(deg)),5)) for deg in range(a,a+91,15)]
 if tag=='A':
  return arc(2,2,2,180)+arc(74,2,2,270)+arc(74,32,2,0)+arc(2,32,2,90)
 # component side faces the magnet. Board x increases towards -X in hand frame.
 return arc(1.2,1.2,1.2,180)+arc(14.8,1.2,1.2,270)+arc(14.8,14.8,1.2,0)+[(11.6,16)]+arc(10.6,39.5,1,0)+arc(5.4,39.5,1,90)+[(4.4,16)]+arc(1.2,14.8,1.2,90)
def pickup():
 b=Board('B')
 for i,(x,y) in enumerate([(2,2),(14,2),(14,14),(2,14)]):
  b.add('H'+str(i+1),'M1.6','M16',x,y,[N],group='MOUNT')
 b.add('U1','MT6816CT-STD','SO8',8,8,['CS_N',V,N,V,'MOSI','MISO','SCK',G],0,'SENSE','四线 SPI，HVPP 固接 3.3 V。不得用 STT 三线替换','CSN HVPP PWM VDD MOSI MISO SCK GND')
 b.passive('C1','100n',3.0,9.25,V,G,90,group='SENSE')
 b.passive('C2','1u',8,13,V,G,0,group='SENSE')
 b.passive('R1','33R',13.2,8.8,'MISO','SDO',90,group='SENSE')
 b.passive('R2','10k',3,6.15,'CS_N',V,90,group='SENSE')
 b.add('J1','SOLDER 2x3','WIRE6',8,37.75,[V,'CS_N','SCK',G,'MOSI','SDO'],0,'SENSE','线号同主板 J3，朝磁铁面看左上为 1，右下为 6。','3V3 CSN SCK GND MOSI MISO')
 return b

def controller():
 b=Board('A');add=b.add
 for i,(x,y) in enumerate([(7,8),(69,8),(69,26),(7,26)]):
  add('H'+str(i+1),'M2','M2',x,y,[N],group='MOUNT')
 def parts(cls,rows):
  for row in rows:
   r,v,x,y,n1,n2,rot,*rest=row
   b.passive(r,v,x,y,n1,n2,rot,rest[0] if rest else '0603',cls,rest[1] if len(rest)>1 else '')
 m={1:V,2:'LED_N',5:'OSCIN',6:'OSCOUT',7:'NRST',8:G,9:'AVDD',10:'I_SENSE',11:'RAW_ADC',12:'VS_ADC',13:'IA_ADC',
    20:'BOOT1',23:G,24:V,25:'PG',26:'CMD_EN',27:'FLT_N',28:'EN_READ',29:'PWM50',
    34:'SWDIO',35:G,36:V,37:'SWCLK',38:'MCU_CS',39:'MCU_CLK',40:'SDO',41:'MCU_MO',
    42:'UART_TX',43:'UART_RX',44:'BOOT0',45:'CAN_RX',46:'CAN_TX',47:G,48:V}
 add('U1','STM32F103CBT6','LQFP48',36,14.8,m,0,'CORE','PB8/9 做 CAN，SPI1 重映射，保留 SWD。','VBAT PC13 PC14 PC15 PD0 PD1 NRST VSSA VDDA PA0 PA1 PA2 PA3 PA4 PA5 PA6 PA7 PB0 PB1 PB2 PB10 PB11 VSS2 VDD2 PB12 PB13 PB14 PB15 PA8 PA9 PA10 PA11 PA12 PA13 VSS3 VDD3 PA14 PA15 PB3 PB4 PB5 PB6 PB7 BOOT0 PB8 PB9 VSS1 VDD1')
 add('Y1','12MHz CL12pF','XTAL3225',27.8,13.85,['OSCIN',G,'OSCOUT',G],180,'CORE','3225 四焊盘无源晶体，1/3 信号，2/4 外壳地。','XI CASE XO CASE')
 parts('CORE',[
 ('C1','100n',29.25,11.35,V,G,180),('C2','100n',39.5,20.9,V,G,0),
 ('C3','100n',42.5,12.4,V,G,90),('C4','100n',32.1,8.6,V,G,0),
 ('C5','4.7u 10V',29.1,9.25,V,G,180,'0805'),
 ('C6','100n',29.45,17.1,'AVDD',G,180),('C7','1u',26.45,17.1,'AVDD',G,180),
 ('FB1','BLM18AG601SN1',26.8,18.60,'AVDD',V,180),
 ('C8','18p C0G',25.15,12.15,'OSCIN',G,90),
 ('C9','18p C0G',25.15,15.1,'OSCOUT',G,90),
 ('R1','10k',24.85,19.15,'NRST',V,90),('C10','100n',29.7,18.55,'NRST',G,0),
 ('R2','10k',34.8,8.5,'BOOT0',G,180),('R3','10k',36.6,21.1,'BOOT1',G,180),
 ('R4','1k',27,6.8,V,'LED_A',0),('L1','GREEN LED',27,5.15,'LED_N','LED_A',0,'0603','1=K 接 PC13，2=A。'),
 ])
 add('J4','SWD+UART','HDR6',19.5,3.4,[G,'SWCLK','SWDIO','NRST','UART_TX','UART_RX'],0,'CORE','调试口不引出电源；用 TP3 采样 VTref。引脚 4 为 NRST。','GND SWCLK SWDIO NRST TX RX')
 add('J1','HC-ZH1.5-6A','ZH6',6.6,15.1,['BUS24','BUS24','CANL','CANH',G,G],0,'BUS','与 Motor-35 的 P2 焊盘序号对照。原件同向立式，确认实物卡扣和线束。','24V 24V CANL CANH GND GND')
 add('U2','SN65HVD232D','SO8',17.8,13.8,['CAN_TX',G,V,'CAN_RX',N,'CANL','CANH',N],180,'BUS','禁止替换成带 Rs 功能的变种而不复核。','D GND VCC R NC L H NC')
 add('D3','PESD1CAN','CANPROT',2.46,9.35,['CANL','CANH',G],0,'BUS','SOT23，1/2 线路，3 回流。','L H G')
 parts('BUS',[
 ('R5','120R DNP',12.15,9.22,'CANL','CANH',90,'0805','终端预留，不装。核总线拓扑后才可改装。'),
 ('C11','100n',22.8,13.1,V,G,90),('C12','1u',24.1,9.25,V,G,0),
 ('R6','10k',21.0,17.75,'CAN_TX',V,180),
 ])
 add('J3','B6B-PH-K','PH6',38.,3.35,[V,'CS_N','SCK',G,'MOSI','SDO'],0,'SENSE','2 mm 立式。板 B 点对点同号；线束短于 90 mm。','3V3 CSN SCK GND MOSI MISO')
 parts('SENSE',[
 ('R7','33R',36.9,7.88,'MCU_MO','MOSI',270),
 ('R8','33R',38.3,7.88,'MCU_CLK','SCK',270),
 ('R9','33R',39.7,7.88,'MCU_CS','CS_N',270),
 ('R10','10k',41.1,8.15,'SDO',V,270),
 ('C13','1u',29.55,3.4,V,G,90)
 ])
 add('U3','K78LX6-3AR3','SIP12',27.,27.0,[N,I,I,I,G,G,G,G,R,R,R,'TRIM'],0,'POWER','开板 6.5 V 型，用 R11+R12 下调至 6.0 V；1 脚悬空，勿接母线。','CTRL VIN VIN VIN GND GND GND GND VO VO VO TRIM')
 parts('POWER',[
 ('F1','2A T 63VDC',2.15,24.8,'BUS24','FUSED',90,'2410','需按输入浪涌及分断能力核验；不能替代线束源端保险。'),
 ('D1','SS56',6.85,31.,I,'FUSED',180,'SMB','肖特基，阴极焊盘 1 朝 VIN。'),
 ('D2','SMBJ24A',8.25,21.15,I,G,0,'SMB','输入瞬态抑制，非精密钳位。确认模块引脚峰值低于 36 V。'),
 ('C14','10u 50V',14.55,23.55,I,G,0,'1210','X7R，核对直流偏压降容。'),
 ('C16','22u 25V',36.5,23.8,R,G,180,'1210','X7R；受故障穿透风险，复核瞬态耐压。'),
 ('R11','732k 0.1%',42.05,24.45,R,'ADJ_M',0),
 ('R12','10.2k 0.1%',43.95,26.6,'ADJ_M','TRIM',90)
 ])
 add('C15','22u 50V','RAD65',20.65,22.,[I,G],180,'POWER','低 ESR；正脚朝右。','+ -')
 add('U4','TPS7B8733QDDARQ1','DDA8',49,13.6,[V,N,N,N,G,N,N,R,G],0,'POWER','散热焊盘接地。DELAY、PG 不使用，悬空。','OUT NC DLY NC GND PG NC IN EP')
 parts('POWER',[
 ('C17','2.2u 50V',54.0,11.85,R,G,90,'0805'),('C18','10u 10V',44.4,11.4,V,G,90,'0805'),
 ('C19','100n',44.4,14.55,V,G,90)
 ])
 add('U5','TPS26630RGER','RGE24',55.5,23.8,[R,R,N,N,R,'UV','OV',G,'SOFT','ILIM',N,'SW_EN','IMON','FLT_N','PGTH','PG',S,S,N,N,N,N,N,N,G],0,'EFUSE','MODE、B_GATE、DRV 悬空。SHDN 低禁用；不采用内部默认阈值。','IN IN B_GATE DRV IN_SYS UVLO OVP GND DV/DT ILIM MODE SHDN IMON FLT PGTH PGOOD OUT OUT NC NC NC NC NC NC EP')
 parts('EFUSE',[
 ('C20','1u 50V',51.2,22.0,R,G,180,'0805'),
 ('R13','33.2k 0.1%',50.,24.75,R,'UV',0),('R14','10k 0.1%',50.,26.2,'UV',G,180),
 ('R15','43.2k 0.1%',52.4,28.4,'OV',R,90),('R16','10k 0.1%',50.75,28.4,'OV',G,90),
 ('C21','22n 25V',54.,28.45,'SOFT',G,90),
 ('R17','9.00k 0.1%',55.75,28.45,'ILIM',G,90),
 ('R18','10k',57.4,28.45,'SW_EN',G,90),
 ('R19','7.5k 0.1%',59.6,26.3,'IMON','I_SENSE',90),
 ('R20','16.9k 0.1%',61.1,26.9,'I_SENSE',G,270),
 ('R21','32.4k 0.1%',60.4,24.13,'PGTH',S,0),('R22','10k 0.1%',63.5,24.19,'PGTH',G,0),
 ('R23','10k',60.3,29.25,'FLT_N',V,0),('R24','10k',58.75,19.95,'PG',V,0),
 ('R25','470R',49.1,31.7,'CMD_EN','JP_IN',180),('R26','1k',58.8,31.9,'EN_READ','SW_EN',180),
 ('R27','82k 0.1%',30.15,22.7,R,'RAW_ADC',270),('R28','10k 0.1%',28.6,22.7,'RAW_ADC',G,90),
 ('C22','10n',27.05,22.7,'RAW_ADC',G,90),
 ('R29','82k 0.1%',33.3,22.7,S,'VS_ADC',270),('R30','10k 0.1%',31.8,22.7,'VS_ADC',G,90),
 ('C23','10n',25.45,22.7,'VS_ADC',G,90),
 ('C24','1u 16V',62.7,21.5,S,G,180,'0805'),
 ('D4','SS14',71.5,21.55,'JR6',G,180,'SMA','1=K 朝输出，2=A 接地。'),
 ('R31','4.7k',64.5,28.0,S,G,90,'0805','放电负载；关断后电压不瞬间归零。')
 ])
 add('JP1','ARM | OPEN','LINK',46.2,29.7,['JP_IN','SW_EN'],90,'EFUSE','默认不插短路帽。硬件调试许可，与软件许可均具备才有输出。','CMD SHDN')
 add('C25','100u 16V','RAD65',60.75,15.75,[S,G],90,'EFUSE','低 ESR，确认动态总容性负载。','+ -')
 add('U6','INA240A1DR','SO8',61.5,4.5,['JR6',G,V,N,'IA_OUT',V,G,S],180,'CURRENT','SOIC D 版，REF2=3V3，REF1=GND；小信号另行零点与增益标定。','IN- GND REF2 NC OUT VS REF1 IN+')
 parts('CURRENT',[
 ('R35','25mR 1% 1W',61.5,10.2,S,'JR6',0,'2512','金属片，四线引出，0.5 V/A。优选 50 ppm/K 或更优。'),
 ('C26','100n',56.55,4.2,V,G,90),
 ('R36','1k',31.4,20.15,'IA_OUT','IA_ADC',180),
 ('C27','100n',27.4,20.4,'IA_ADC',G,180),
 ])
 add('J2','SERVO JR','JR3',69.2,16.85,[G,'JR6','PWM_OUT'],0,'SERVO','从板正面依方焊盘起依次 G、+、S，实物线序需核对。','GND +6V SIG')
 parts('SERVO',[
 ('R32','220R',69.9,12.6,'PWM50','PWM_OUT',0),('R33','10k',74.6,13.8,'PWM_OUT',G,90),
 ('R34','47k',42.4,16.6,'PWM50',G,90)
 ])
 for i,(x,y,n) in enumerate([(12.1,5.7,G),(12.95,20.4,I),(26.9,2.65,V),(44.4,19.6,R),(66.4,21.25,S),(72.9,11.1,'PWM_OUT'),(64,31.0,'I_SENSE'),(46.6,24.8,'RAW_ADC'),(23.1,6.3,G),(51.6,5.8,'PG'),(54.,5.8,'FLT_N'),(53.,2.3,'IA_OUT'),(74.95,18.9,'JR6')]):
  add('TP'+str(i+1),n,'TP',x,y,[n],group='TEST',note='Ø1.05，无锡膏。')
 return b
if __name__=='__main__':
 for board in [controller(),pickup()]:
  print(board.tag,len(board.parts),len(board.pads()),len(board.nets()))
