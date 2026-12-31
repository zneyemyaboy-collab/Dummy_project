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
 a=Sheet('母线与两路稳压','J1 接受受控低压母线，标称 24 V。装配 A 与 B 使用不同的 U3、保险丝和保护门限。','S62   /   01')
 a.column(222,148,'机械臂来线');a.part('J1',222,295)
 a.column(222,450,'保险与极性保护','F1 D1 D2',84)
 a.column(683,148,'SIP3 电源模块');a.part('U3',683,274)
 a.column(683,396,'去耦与储能','C14 C15 C16',76)
 a.column(1132,148,'控制器常供电源');a.part('U4',1132,305)
 a.column(1132,448,'低压差稳压器旁路','C17 C18 C19',70)
 a.note(54,787,'1、2 接正极，5、6 接地。','3 为 CANL，4 为 CANH。','按方焊盘识别 1 脚。')
 a.note(502,731,'A 装 TSR 1-2490，9 V，输入慢断 1.25 A。','B 装 TSR 1-24150，15 V，输入慢断 1.6 A。','模块额定 1 A。禁止更换为不匹配电源。','测启动电流与有效电容，核对压降和温升。')
 a.note(961,735,'输入瞬态不能只看 TVS 型号。','检查两端电压和断电后残余电压。','核算线束、源端保护及反向回灌。')
 e=Sheet('支路许可和保护','TPS26630 高边电子保险丝。JP1 缺省断开，控制器掉电或未许可时禁止支路供电。','S62   /   02')
 e.column(230,150,'门限与缓启动','C20 R13 R14 R15 R16 C21 R17',70)
 e.note(61,703,'电阻表内的两档按 A / B 排列。','A 档标称欠压 7.94 V，过压 10.64 V。','B 档标称欠压 12.64 V，过压 17.64 V。','限流设计值约 0.80 A。','不替代独立断电、支撑及防坠措施。')
 e.column(690,150,'电子保险与状态');e.part('U5',690,396)
 e.column(690,617,'允许信号经过常开焊桥','R25 JP1 R18 R26',58)
 e.column(1145,150,'状态、负载电流镜像与电源正常阈值','R20 R21 R22 R23 R24',62)
 e.column(1145,532,'输出滤波与放电','C24 C25 R31 D4',65)
 s=Sheet('供电电流与电压采样','R35 由 SWITCH 指向 OUT。INA240A1 进行双向采样，量测对象为夹爪支路，包含驱动器本身。','S62   /   03')
 s.column(220,156,'高边电流采样');s.part('R35',220,240);s.part('U6',220,420)
 s.column(220,570,'旁路与模拟低通','C26 R36 C27',70)
 s.column(675,156,'电压监测至 PA1 和 PA2','R27 R28 C22 R29 R30 C23',70)
 s.column(675,641,'模拟探针','TP7 TP8 TP12',60)
 s.column(1130,156,'末端焊线');s.part('J2',1130,290)
 s.column(1130,436,'装配档位识别','R37 R38',80)
 s.note(960,681,'J2.1 为输出电源，J2.2 接地。','A 装三芯尾线，J2.3 为 TTL 数据。','B 装四芯尾线，J2.3 和 J2.4 为 A、B。','标称增益 1 V/A，需校零及标增益。','不能从支路电流直接推算夹持力。')
 u=Sheet('控制核心与时钟','外部晶体 12 MHz。PB8 / PB9 重映射 CAN，PA9 / PA10 接异步串口，PA8 管理收发方向。','S62   /   04')
 u.column(690,155,'STM32F103CBT6');u.part('U1',690,529)
 u.column(220,155,'控制器与模拟电源','C1 C2 C3 C4 C5 FB1 C6 C7',70)
 u.column(220,755,'状态灯','R4 L1',55)
 u.column(1140,155,'时钟和复位');u.part('Y1',1140,246)
 for i,k in enumerate('C8 C9 R1 C10 R2 R3'.split()):u.part(k,1140,373+61*i)
 u.column(1140,703,'SWD 弹针');u.part('J4',1140,815)
 v=Sheet('总线接口与调试','主臂 CAN 仅接 J1。A 装单线 TTL 通道，B 装本地 RS485 通道。两套输出不可同时装配。','S62   /   05')
 v.column(222,146,'主臂 CAN');v.part('U2',222,294);v.part('D3',222,434)
 for i,k in enumerate('R5 R6 C11 C12 R34 R39 R42'.split()):v.part(k,222,536+i*53)
 v.column(679,146,'B 型驱动板接口');v.part('U7',679,275);v.part('D5',679,391)
 v.part('R40',679,478);v.part('C28',679,534)
 v.column(679,583,'A 型舵机接口');v.part('U8',679,685)
 v.part('R32',565,785);v.part('R33',788,785)
 v.part('R41',565,848);v.part('C29',788,848)
 v.column(1140,146,'测试焊盘','TP1 TP2 TP3 TP4 TP5 TP6 TP9 TP10 TP11 TP13',67)
 v.note(968,857,'TP5 在分流前，TP13 在分流后。')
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
   if u.pkg=='ALU5':poly((-11,-8),(-5,-8));poly((-8,-11),(-8,-5))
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
