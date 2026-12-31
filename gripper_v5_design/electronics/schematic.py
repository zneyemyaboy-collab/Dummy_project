"""Logical sheets for printed review and native editable EasyEDA symbols.
Coordinates in mm-independent sheet units, positive Y down. All repeated labels are electrical nets."""
from design import *
from dataclasses import dataclass,field
INK='#132f40';BLUE='#075a68';RED='#af2630';GRAY='#526978'
SW=1380;SH=950
@dataclass
class Sheet:
 title:str
 desc:str
 mark:str
 placements:dict=field(default_factory=dict)
 headings:list=field(default_factory=list)
 notes:list=field(default_factory=list)
 def part(self,ref,x,y):
  if ref in self.placements:raise ValueError(ref)
  self.placements[ref]=(x,y)
 def column(self,x,y,title,refs='',pitch=74):
  self.headings.append([x,y,title])
  for i,r in enumerate(refs.split()):self.part(r,x,y+65+i*pitch)
 def note(self,x,y,*lines):
  for i,v in enumerate(lines):self.notes.append((x,y+25*i,v))
def pages(b):
 if b.tag=='B':
  s=Sheet('磁角度拾取板','摇臂中心 · 1.0 mm FR-4 · 器件面朝磁铁 · U1 感应中心固定在板坐标 (8, 8) mm','GV5-B   /   01')
  s.column(240,170,'六线焊接端');s.part('J1',240,335)
  s.column(680,170,'四线 SPI 角度传感器');s.part('U1',680,335)
  s.column(1130,170,'供电与信号调理','C1 C2 R1 R2',81)
  s.column(240,570,'线束与方向');s.column(680,570,'寄存器与故障位');s.column(1130,570,'安装约束')
  s.note(85,632,'J1.1 / 2 / 3     3V3、CS_N、SCK','J1.4 / 5 / 6     GND、MOSI、SDO','同号接主板 J3。先确认 1 脚，','排线勿进入摇臂和滑座的运动区。')
  s.note(520,632,'0x03 高字节，0x04 低字节。','先检查偶校验和 bit 1 弱磁位。','磁零点应避开行程。严禁带电','移动磁铁或手动阻挡运动件。')
  s.note(966,632,'Ø10 × 2.5 mm 径向两极磁铁。','芯片表面至磁铁名义间隙 1.55 mm。','装好后检查偏心和摆差。','SOP-8 仅用 CT-STD 四线版本。')
  out=[s]
 else:
  a=Sheet('母线入口与两路稳压','J1 与 Motor-35 P2 按焊盘号核对 · BUS24 为设计输入 · PGND 与 GND 在本板为同一电位','GV5-A   /   01')
  a.column(225,156,'入口与保护');a.part('J1',225,310)
  a.column(225,455,'保险、反接与瞬态抑制','F1 D1 D2',90)
  a.column(675,156,'6 V 开板模块');a.part('U3',675,335)
  a.column(675,500,'调压与输入、输出储能','R11 R12 C14 C15 C16',63)
  a.column(1130,156,'常供 3.3 V 逻辑电源');a.part('U4',1130,320)
  a.column(1130,485,'LDO 就近去耦','C17 C18 C19',67)
  a.note(961,735,'R11 与 R12 串接于 RAW6 和 TRIM。','模块原额定 6.5 V。上电先测空载与','阶跃响应。J1 线束源端仍需保险和断开。')
  a.note(65,800,'J1.1 / 2 同正，5 / 6 同负。','不得将两路输入电源并联。')
  e=Sheet('舵机电源许可与监测','U5 采用 TPS26630 过压切断型号 · 硬件允许跳线 JP1 出厂断开 · MODE 悬空，过载锁定','GV5-A   /   02')
  e.column(235,150,'门限与缓启动','C20 R13 R14 R15 R16 C21 R17',72)
  e.note(62,733,'UV 约 5.18 V，OV 约 6.38 V。','ILIM 标称约 2 A。切断器件','不能替代独立的急停和防坠。')
  e.column(690,150,'高边电子保险丝');e.part('U5',690,395)
  e.column(690,625,'软件许可经过可拆跳线','R25 JP1 R18 R26',58)
  e.column(1145,150,'保护通道与状态信号','R19 R20 R21 R22 R23 R24',65)
  e.column(1145,600,'输出与放电','C24 C25 R31',67)
  s=Sheet('测流、分压与舵机接口','INA240A1 测量舵机专用支路 · 电流正方向由 VSERVO 流入 JR6 · IMON 作为独立趋势对照','GV5-A   /   03')
  s.column(220,156,'高端电流检测');s.part('R35',220,240);s.part('U6',220,420)
  s.column(220,570,'电源旁路及模拟低通','C26 R36 C27',70)
  s.column(680,156,'电压反馈到 PA1 / PA2','R27 R28 C22 R29 R30 C23',70)
  s.column(680,645,'采样测试点','TP7 TP8 TP12',60)
  s.column(1130,156,'三线舵机接口');s.part('J2',1130,280)
  s.column(1130,423,'信号偏置与输出负向钳位','R32 R33 R34 D4',78)
  s.note(964,790,'R35 两端异侧取样。标称 0.5 V/A。','电流和输出力之间没有固定换算关系。')
  u=Sheet('STM32 控制与时钟','12 MHz 外部晶体 · PB8 / PB9 重映射 CAN · PA15 / PB3 / PB4 / PB5 重映射 SPI1 · PA8 输出 TIM1_CH1','GV5-A   /   04')
  u.column(690,155,'STM32F103CBT6');u.part('U1',690,530)
  u.column(220,155,'分组去耦与模拟电源','C1 C2 C3 C4 C5 FB1 C6 C7',70)
  u.column(220,755,'状态灯','R4 L1',55)
  u.column(1140,155,'外部时钟与复位');u.part('Y1',1140,250)
  for i,k in enumerate('C8 C9 R1 C10 R2 R3'.split()):u.part(k,1140,385+61*i)
  u.column(1140,726,'SWD 与串口');u.part('J4',1140,833)
  v=Sheet('CAN、SPI 与测试接口','标准帧 1 Mbit/s · R5 仅作末端匹配预留，默认不装 · 调试端口不外供电','GV5-A   /   05')
  v.column(230,156,'CAN 收发器');v.part('U2',230,305);v.part('D3',230,500)
  for i,k in enumerate('R5 R6 C11 C12'.split()):v.part(k,230,630+i*68)
  v.column(690,156,'到传感器板 B');v.part('J3',690,320)
  v.column(690,480,'SPI 源端与偏置','R7 R8 R9 R10 C13',70)
  v.column(1140,156,'测试焊盘','TP1 TP2 TP3 TP4 TP5 TP6 TP9 TP10 TP11 TP13',66)
  v.note(972,856,'TP5 在分流前，TP13 在分流后。')
  out=[a,e,s,u,v]
 placed=[k for sheet in out for k in sheet.placements]
 assert sorted(placed)==sorted(k for k in b.parts if not k.startswith('H')),(set(placed)^set(b.parts))
 return out
def geom(u):
 """Return local graphics, pin end geometry and name locations. Every pad maps one-to-one."""
 prim=[];pins=[];ls=len(u.pads);k=u.ref
 def poly(*pts):prim.append(('poly',pts))
 def rect(x,y,X,Y):prim.append(('rect',(x,y,X,Y)))
 if u.pkg=='TP':
  poly((-5,0),(0,-5),(5,0),(0,5),(-5,0))
  pins=[(-25,0,-1,20,False)]
  height=10
 elif ls==2:
  height=14
  pins=[(-35,0,-1,20,False),(35,0,1,20,False)]
  if k.startswith('C'):
   poly((-15,0),(-3,0));poly((3,0),(15,0));poly((-3,-9),(-3,9));poly((3,-9),(3,9))
   if u.pkg=='RAD65':poly((-11,-8),(-5,-8));poly((-8,-11),(-8,-5))
  elif k.startswith(('D','L')):
   poly((-15,0),(-6,0));poly((6,0),(15,0));poly((-6,-8),(-6,8));poly((6,-8),(-6,0),(6,8),(6,-8))
   if k.startswith('L'):
    for a in (4,10):poly((a,-5),(a+5,-10),(a+5,-7))
  elif k=='JP1':
   poly((-15,0),(-10,0),(-9,-2),(-7,0),(-9,2),(-10,0));poly((15,0),(10,0),(9,-2),(7,0),(9,2),(10,0))
  else:
   rect(-15,-5,15,5)
   if k.startswith('F'):poly((-15,0),(15,0))
 else:
  one=k.startswith('J')
  count=ls if one else (ls+1)//2
  pitch=22 if ls>=20 else 20
  if k=='J4':pitch=16
  width=130 if k.startswith('U') else 100
  height=count*pitch+8
  rect(-width/2,-height/2,width/2,height/2)
  for i in range(ls):
   side=-1 if i<count else 1
   idx=i if side==-1 else ls-1-i
   pins.append(((width/2+20)*side,(idx-(count-1)/2)*pitch,side,20,True))
 return prim,pins,height
