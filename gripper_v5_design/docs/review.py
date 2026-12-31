"""A3 mechanical and bring-up review. Geometry images are projections from the delivered STEP."""
import math,json,sys,csv,re
from pathlib import Path
import fitz
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'electronics'))
from print_schematics import Paper,fonts,INK,BLUE,RED,GRAY,pdfmetrics
from reportlab.lib.pagesizes import A3,landscape
from reportlab.lib.colors import HexColor
OUT=ROOT/'output'
assets=OUT/'views'
def read(f):return json.loads((ROOT/'reports'/f).read_text(encoding='utf8'))
mass=read('mass.json')
wire=read('power-sampling.json')
fonts()
w,h=landscape(A3)
dest=OUT/'docs/GV5-review.pdf'
g=Paper(dest,w,h)
g.c.setTitle('GV5 · 66 mm 单舵机平行夹爪 | 装配和台架评审')
t=g.t;ln=g.line
ACC='#087578';RULE='#bccbd2'
def fig(f,x,y,W,H):g.image(assets/(f+'.png'),x,y,W,H)
def title(head,sub,no):
 t(46,49,head,29,INK,'b')
 t(w-45,47,'GV5    /    '+no,17,RED,'mb','r')
 t(48,88,sub,14.6,GRAY);ln(46,110,w-46,110,INK,1.4)
def foot(i,tag='尺寸单位 mm    /    非等比例打印    /    供试配与询价，公差与实物配合未放行'):
 ln(46,h-50,w-46,h-50,INK,1)
 t(46,h-26,tag,12,GRAY)
 t(w-46,h-26,'DUMMY–B   •   J6 DIRECT      /     %02d'%i,13,RED,'mb','r')
 g.end()
def para(x,y,W,txt,size=15,col=INK,line=1.6,font='cn'):
 for segment in txt.split('\n'):
  s=''
  for ch in re.findall(r'[A-Za-z0-9Ø±−.°/]+(?: ?× ?[A-Za-z0-9.]+)*|.',segment):
   if pdfmetrics.stringWidth(s+ch,font,size)>W and s and ch not in '，。！、）】':
    t(x,y,s,size,col,font);s=''
    y+=size*line
   if not s and ch.isspace():continue
   s+=ch
  if s:t(x,y,s,size,col,font)
  y+=size*line
 return y
def section(x,y,title,W,content,sz=15):
 t(x,y,title,18,ACC,'b');return para(x,y+33,W,content,sz)
def row(x,Y,L,v,W=335,sz=15):
 t(x,Y,L,sz,GRAY);t(x+W,Y,v,sz,INK,'b','r')
def table(x,y,widths,head,rows,pitch=45,sz=14.6):
 total=sum(widths)
 for i,data in enumerate([head]+rows):
  yy=y+i*pitch
  ln(x,yy,x+total,yy,INK if i in (0,1) else RULE,1 if i<2 else .6)
  xx=x
  for j,(txt,ww) in enumerate(zip(data,widths)):
   font='b' if i==0 or j==0 else 'cn'
   if isinstance(txt,tuple):txt,font=txt
   z=min(sz,(ww-11)/max(.01,pdfmetrics.stringWidth(txt,font,1)))
   if z<10:print('small column',z,txt)
   t(xx+5,yy+pitch*.5,txt,z,BLUE if not i else INK,font)
   xx+=ww
 ln(x,yy+pitch,x+total,yy+pitch,INK,.9)
def point(x,y,text,X,Y,side=1):
 g.circle(x,y,3,RED)
 ln(x,y,X,Y,RED,.95)
 ln(X,Y,X+side*19,Y,RED,.95)
 t(X+side*25,Y,text,13,BLUE,'b','l' if side==1 else 'r')
def arrow(x,y,a,clr=ACC,scale=1):
 g.path([(x,y),(x+scale*8*math.cos(a-.26),y+scale*8*math.sin(a-.26)),(x+scale*8*math.cos(a+.26),y+scale*8*math.sin(a+.26))],clr,None)
def hd(x,X,y,to,label,shift=0):
 for e in (x,X):ln(e,to,e,y+(5 if y>to else -5),ACC,.75)
 ln(x,y,X,y,ACC,.9);arrow(x,y,0);arrow(X,y,math.pi)
 pos=(x+X)/2+shift
 t(pos,y-12,label,13.5,ACC,'mb','c')
def vd(y,Y,x,to,label,dx=-12):
 for u in (y,Y):ln(to,u,x+(5 if x>to else -5),u,ACC,.8)
 ln(x,y,x,Y,ACC,.9);arrow(x,y,math.pi/2);arrow(x,Y,-math.pi/2)
 c=g.c;c.saveState();c.translate(x+dx,g.h-(y+Y)/2);c.rotate(90)
 c.setFillColor(HexColor(ACC));c.setFont('mb',13.5);c.drawCentredString(0,-4,label);c.restoreState()
def home():
 t(55,57,'GV5',40,RED,'mb');t(157,57,'DUMMY–B  V2      /      1 SERVO     /     2 JAWS',14,GRAY,'mono')
 t(w-55,54,'装配与台架评审     /     R1c',16,INK,'b','r')
 ln(53,90,w-53,90,INK,1.6)
 fig('assembly',48,128,632,609)
 t(716,158,'66 mm 单舵机平行夹爪',33,INK,'b')
 t(718,212,'保留原 J6 直驱，取消腕部 K230 控制中转。',17,ACC,'b')
 para(718,259,407,'一颗 MG996R 级舵机驱动双滚轮摇臂。两根可拆夹指共用一根直线导轨。主板负责 CAN、降压和电流采样，小板负责测量摇臂角度。',15.5)
 for i,(a,b) in enumerate([('名义开度','0–66 mm'),('单指行程','33 mm'),('本体估重，含控制板','274.7 g'),('工具中心点初值','腕心前方 195 mm'),('控制通信','USB Fibre → REF → CAN 7')]):
  y=375+i*42;ln(716,y,1137,y,RULE,.7);row(718,y+21,a,b,414)
 ln(716,585,1137,585,RULE,.7)
 t(716,636,'先做四种无动力试配，再决定加工和焊接。',17,RED,'b')
 para(718,676,411,'交付的夹爪镜像只采样，不使能舵机。未上板、未实测夹力、未验证带载与失电防坠。原机保持不变。',15,GRAY)
 foot(1,'2026-12-28    /    机械、电气与固件联合评审    /    图中为 CAD 模型')
def projection():
 title('装配三视图','从 GV5-hand-33.step 回读后做正投影。第一角法，三个视图共用同一显示比例。开口按两片指垫内表面量取。','GEOMETRY')
 scale=2.41;x=246;y=371;X=607
 def zz(z):return y+(65-z)*scale
 for name,xx,W,H,Y in [('front',x,138,168,y),('left',X,78,168,y),('top',x,138,78,676)]:
  fig(name,xx-W*scale/2,Y-H*scale/2,W*scale,H*scale)
 t(99,146,'主视图',16,INK,'b');t(534,146,'左视图',16,INK,'b');t(99,580,'俯视图',16,INK,'b')
 hd(x-16.5*scale,x+16.5*scale,150,zz(140)-2,'33')
 hd(x-62.9*scale,x+62.9*scale,zz(96),zz(81.1)-3,'125.8',0)
 vd(zz(141.7),zz(-11),60,x-30,'152.7')
 vd(zz(141.7),zz(-12.5),431,x+43,'154.2',12)
 # Width measured from the near side of cover screw to the outside of collar on opposite side.
 hd(X-32.95*scale,X+32.95*scale,610,zz(1),'65.9')
 t(X,641,'含控制板盖螺钉',12,GRAY,'cn','c')
 ln(746,145,746,751,RULE)
 t(788,165,'换装基准',22,INK,'b')
 for i,(a,b) in enumerate([('腕心至 J6 壳体前脸','62.5'),('壳体前脸至模型零面','12.5'),('模型零面至指垫中心','120.0'),('模型零面至指端','141.7'),('腕心至指垫中心','195.0'),('腕心至指端','216.7')]):
  Y=209+43*i;row(788,Y,a,b,333);ln(788,Y+19,1123,Y+19,RULE,.6)
 section(788,490,'两个长度的区别',339,'152.7 从夹紧轴套的后端量至指尖。154.2 从原 J6 前脸量至指尖，含 1.5 的旋转间隙。',14.5)
 section(788,633,'坐标方向',339,'X 沿导轨，Z 从腕部指向指尖。Y 为横向厚度，控制板安装在负 Y 侧。尺寸未含线束和插头弯折空间。',14.5)
 foot(2)
def exploded():
 title('从腕端到指尖的装配层次','分解位移仅表示层次。紧固件已隐藏，整机 STEP 内另有紧固件简化包络。','ASSEMBLY')
 fig('exploded',40,128,485,642)
 table(552,145,[66,176,349],['编号','零件与件数','材料、用途和首件检查'],[
 ('01','直驱法兰 ×1','6061，内孔与 D 轴试装，复核偏摆和夹紧。'),
 ('02','舵机支架 ×1','先试印。检查耳孔、耳下高度与侧板支座。'),
 ('03','摇臂支座 ×1','红色件，支撑导轨桥。不能作为人员护罩。'),
 ('04','导轨桥 ×1','检查贴轨平面、丝孔和传感器板平行度。'),
 ('05','摇臂 ×1','6061 板厚 3，检查 PCD14 舵盘与沉头。'),
 ('06','磁铁杯 ×1','非磁性件，磁铁与中心紧固件需单独固定。'),
 ('07','滑座 ×2','同一件绕 Z 转 180°，两槽分别配滚轮。'),
 ('08','可拆夹指 ×2','单侧四个横向 M2。检查指尖挠度与层间强度。'),
 ('09','主板通风盖 ×1','盖板四柱通过主板固定，确认接插和散热。'),
 ('10','指垫 ×2','1.5 × 16 × 40，建议橡胶片，露出约 0.5。'),
 ('A','主板 ×1','76 × 34。控制、降压、保护、支路电流。'),
 ('B','拾取板 ×1','16 × 40.5。测角，六线接主板 J3。')],42,14)
 para(554,726,569,'STEP 中舵机、舵盘、滚轮、磁铁和标准件为名义外形。先以样件校核供应商尺寸，再决定加工公差与最终材料。',14,GRAY)
 foot(3)
def hub():
 title('01   直驱法兰与轴套','一体式 6061 方案。后视图朝轴端，右图从 +X 方向观察。未给公差的数值均为 CAD 名义尺寸。','J6    /    01')
 fig('hub-end',78,199,495,300)
 fig('hub-side',700,227,390,390*22/42)
 # projection width 66: physical display 7.5 points per mm
 hd(325.5-29.6*7.5,325.5+29.6*7.5,171,225,'59.2')
 vd(349-16.45*7.5,349+16.45*7.5,63,106,'32.9')
 hd(325.5-187.5,325.5+187.5,513,456,'50.0')
 point(325.5,349,'Ø5.04',424,322)
 point(325.5,238,'开缝 1.0',365,211)
 vd(227+3.5*(390/42),227+18.5*(390/42),1107,1049,'15.0',14)
 point(895,349,'平端 M3',761,385,-1)
 point(955,349,'M3 夹紧',1000,311)
 t(185,552,'壳体后侧 4 × Ø3.4 通孔，孔距 50 × 25.7',14.5,GRAY)
 t(744,516,'轴套外径 20.8，法兰腹板厚度 3.0',15,GRAY)
 ln(49,590,w-49,590,RULE)
 section(55,624,'夹持与定位',330,'Ø5 D 轴名义伸出 13，轴套后端与壳体前脸留 1.5。孔为通孔。未实测前不盲定配合等级。',14.5)
 section(425,624,'紧固面',330,'两横孔轴线均在 z = −5.7。y = 6.5 处使用 M3 × 10 横向夹紧，y = 0 处使用 M3 × 8 平端螺钉对 D 面。',14.5)
 section(796,624,'先检查再加工',330,'试装要确认不擦壳、无轴向窜动和安装后跳动。评估 J6 轴承悬臂载荷，不能靠加大锁紧力弥补偏心。',14.5)
 foot(4)

def drive():
 title('05 / 06   摇臂、滚轮与磁铁杯','摇臂以舵盘为中心。橙色板绕 Z 转动，磁铁与其同步。U1 的磁感应中心需要对准转轴。','TRANSMISSION')
 fig('crank',98,150,230,421.67)
 vd(360.84-20*230/30,360.84+20*230/30,63,195,'40')
 point(213,207.5,'2 × M3',300,188)
 point(266.7,361,'4 × 90° 沉孔',339,330)
 point(213,361,'Ø6.6',313,399)
 t(235,598,'05   /   铝合金摇臂，厚 3',14.5,INK,'b','c')
 fig('cup',486,183,176,176);fig('cup-top',702,183,176,176)
 hd(508.8,639.2,168,204,'Ø12.6')
 t(684,384,'06   /   非磁性杯体，建议 6061 或 POM 样件',14,INK,'b','c')
 t(681,426,'磁铁   Ø10 × 2.5  ·  径向一对极',17,BLUE,'b','c')
 para(482,463,405,'磁铁口袋 Ø10.1，名义深 2.7。底部预留约 0.05 胶层。杯体用 M3 × 18 沉头中心螺钉穿过，装入磁铁前先锁定中心螺钉。',14)
 fig('feedback',900,156,246,265)
 t(1023,360,'磁铁与芯片名义间隙',13,GRAY,'cn','c')
 t(1023,401,'1.55 mm',26,RED,'mb','c')
 para(910,455,221,'选非磁紧固件，实测磁场。必须复核中心螺纹深度、杯体防转及磁铁防脱。',14)
 ln(52,626,1139,626,RULE)
 section(55,658,'舵盘固定',333,'PCD14 均布 4 个 M3，通孔 Ø3.3、沉孔口 Ø6.2。25T 花键及舵盘高度均待实测。',14)
 section(423,658,'滚轮与肩轴',335,'两端 R20，配 Ø3 × Ø8 × 3 轴承，内圈下垫 1 mm。滚轮靠肩轴光杆定位，不能压住外圈。',14)
 section(796,658,'角度方向',333,'校验 0.3 mm 以内的磁中心偏差。实物顺逆方向以 SPI 读数为准，整段避开 0° 跳变。',14)
 foot(5)
def servo():
 title('先用量规检查现有舵机','四个试配 STL 都是无动力量规。它们只用来发现尺寸问题，不能替代承载件。','FIT    /    A–D')
 fig('servo-mg',89,155,340,274.194);fig('servo-mg-top',89,465,340,142.58)
 hd(109.8,408.2,137,294,'54.4')
 vd(176.92,407.2,461,324,'42.0',13)
 hd(123.27,394.73,633,562,'49.5')
 t(256,682,'输出轴偏置 10.3，耳孔纵距 10',15,BLUE,'b','c')
 t(256,723,'名义包络，现场以实物为准',14,GRAY,'cn','c')
 fig('fit',552,145,542,246)
 y=418
 table(514,y,[71,201,350],['试件','名义尺寸','使用方法'],[
 ('A','窗口 41.3 × 20.3','耳孔四处 Ø3.4。用缺口对准舵机输出轴。'),
 ('B','8.10 / 8.25 / 8.40','按 1～3 个点辨认槽，检查整段滑动和晃量。'),
 ('C','M2 及 M3 嵌件底孔','小孔 3.1 / 3.2 / 3.3，大孔 4.0 / 4.1 / 4.2。'),
 ('D','Ø5.30 套孔，长 11','停机并可靠支撑后，用于检查周围净空。')],47,14)
 para(519,690,603,'D 不用于确定精密轴孔配合。用量具另测 Ø5 D 轴、13 轴伸、10 长的削平段及平面深度。舵机还需实测耳下高度 27、耳厚 2.6、线出口与可用转角。',14.5,GRAY)
 foot(6,'试配 STL 单位 mm    /    首次切片后核对单位和方向，按实际打印工艺复测')
def sequence():
 title('分步装配','最先确认孔位和线束，最后才接入动力。夹爪与机械臂分开试装，装配时不依靠通电保持姿态。','ASSEMBLY ORDER')
 fig('electronics',48,148,443,363);fig('transmission',95,519,349,227)
 lines=[
 ('轴套与支架','01 背面朝腕，四颗 M3 × 8 从后锁入 02。先核对四处热熔嵌件和孔深。舵机线从正 X 侧引出。'),
 ('舵机与摇臂','装舵机、03 与金属舵盘。标定中位后装 05、肩轴、滚轮和 06。此时不要接通负载。'),
 ('导轨与传感器','板 B 固定到 04 下方，芯片朝磁铁。传感器线先作应力释放。导轨两滑块保留在轨上，外侧槽臂由两侧送入。'),
 ('滑座与支柱','夹口设在 33 mm，把两个滚轮同时落入槽内。短 M2 × 6 锁到桥内，长 M2 × 14 穿轨面和桥连至支座。逐对移动至孔位可见。'),
 ('手指与主板','装两侧 08 和 10，再装主板 A、09 及四颗 M2 × 22。确认端子能插拔，通风槽无胶堵塞，JP1 保持断开。'),
 ('装至 J6','量出 1.5 mm 起始轴向间隙。先检查 D 面方位，渐进紧固，复测跳动、紧固件防松和轴向保持。勿靠强压装入。')]
 for i,(key,txt) in enumerate(lines):
  y=151+i*104
  t(524,y,str(i+1).zfill(2),19,RED,'mb');t(579,y,key,17,BLUE,'b')
  para(579,y+27,547,txt,14.3,INK,1.58)
  if i<5:ln(528,y+79,1132,y+79,RULE,.7)
 foot(7,'53 条直杆路径检查通过    /    不含手部、实际扳手弯段、压接工具、线束和带载场景')
def power():
 title('六芯线与舵机供电','A 板只用一颗舵机。USB 只负责电脑与 REF 的控制通信。电源分支先限流、后带载，夹爪控制不依赖 K230。','POWER    /    CAN')
 fig('electronics',47,154,407,356)
 table(485,153,[139,205,306],['接口','焊盘约定','核对要点'],[
 ('J1  主线','1、2 为 BUS24','母线输入，需受总开关和独立切断控制。'),
 ('','3 CANL、4 CANH','两根保持双绞，R5 终端电阻默认不装。'),
 ('','5、6 为 GND','动力正负都要双触点，勿用信号地回流。'),
 ('J2  舵机','1 G、2 JR6、3 SIG','先核实舵机线序。禁止与台式电源并接。'),
 ('J3  编码器','同号接板 B 的 J1','这是内部六线 SPI，禁止接 24 V 线束。'),
 ('J4  调试','1 G、2 CLK、3 DIO','4 NRST、5 TX、6 RX。取 TP3 作参考。'),
 ('JP1  许可','断开时 SHDN 被拉低','测流和台架校验前不装短路帽。')],43,14)
 ln(51,536,1135,536,RULE)
 section(54,577,'先验收供电路径',339,'J6 P2 贯通母线。先查实物空口、上游触点、走线、电源余量与全臂同时动作压降。没有数据时从底座受控低压入口另引保护支路，沿臂走线。',14.1)
 section(424,577,'板上电源链',330,'母线经保险、反接保护和降压模块得到 RAW6。逻辑稳压单独取自 RAW6。受控电子保险丝到 VSERVO，再经 R35 到 JR6。板上保险不能保护上游整段线束。',14.1)
 section(792,577,'电源验收',339,'24 V、85% 效率、二极管压降 0.6 V、逻辑预留 0.1 A 时，2 A 舵机负载约取 0.63 A 母线电流。实际要量端子峰值、纹波、温升和故障断开。',14.1)
 foot(8,'禁止直接把母线接入舵机    /    看焊盘编号，不凭线色和插头朝向判断')
def sampling():
 title('如何解释位置和电流','以下是设计分辨率和计算值。位置、信号幅度、带宽与电流误差均未做实物验收。','SENSING')
 section(60,162,'位置  /  MT6816',469,'SPI 以 1 kHz 设计节拍读取 14 位角度，检查奇偶校验与弱磁报警。摇臂角度换算为两指开度，不能识别单侧弯曲或物体滑动。',15.5)
 t(63,280,'g = 33 − 40 sin(θ)',24,BLUE,'mb')
 t(64,326,'g 为指垫净间距，θ 为相对中位的几何转角。',14,GRAY)
 # arc and crank projected into X-Y plane
 x=283;y=515
 for xx,yy,X,Y in [(84,y,492,y),(x,377,x,647)]:ln(xx,yy,X,Y,RULE,1)
 for deg in (-55.588,0,55.588):
  th=math.radians(deg);dx=117*math.sin(th);dy=117*math.cos(th)
  c=ACC if deg==0 else '#a7bac2'
  ln(x-dx,y-dy,x+dx,y+dy,c,8)
  for s in (-1,1):g.circle(x+s*dx,y+s*dy,10,'#ffffff',c,4)
 g.circle(x,y,13,'#ffffff',ACC,5)
 for sign in (-1,1):
  g.path([(x+117*math.sin(math.radians(k)),y+sign*117*math.cos(math.radians(k))) for k in range(-55,56)],None,RED,1.8,False)
 t(x,674,'两端总角程约 111.18°，还需留出标定余量。',14,INK,'cn','c')
 para(62,717,470,'中位每码约 0.015 mm。若角误差为 1.5°，仅角度一项即可对应约 1.05 mm 位置误差，尚未计入回差和刚度。',14.5,GRAY)
 ln(585,143,585,764,RULE)
 section(624,162,'电流  /  INA240A1',500,'分流电阻位于储能电容之后，测量进入舵机总成的电流，包含舵机内部控制器消耗。采样不等于绕组电流，也不能直接换算成夹持力。',15.4)
 t(625,280,'Vout ≈ 1.65 V + 0.50 V/A × I',21,BLUE,'mb')
 table(621,320,[137,153,217],['电流参考','输出电压','理想 12 位 ADC 码'],[(str(r['I_mA'])+' mA',f"{r['V']:.3f} V",str(r['adc'])) for r in wire['current_examples'] if 0<=r['I_mA']<=1800],37,14)
 para(624,611,498,'PA3 按 8 kHz 采样，RC 截止频率约 1.59 kHz。每 20 ms 汇总有符号均值和绝对峰值。峰值受模拟滤波和采样率限制，不能捕获所有瞬态。',14.4)
 para(624,708,503,'主通道名义 1.61 mA/码。IMON 位于保护器件内，用于趋势核对。低于 0.6 A 时不作为精度依据。',14.4,GRAY)
 foot(9,'受控台架用电流表、电子负载、示波器和卡尺作独立对照    /    禁止用堵转制造校准点')

def firmware():
 title('固件分工与标定前提','控制路径为电脑 USB → 原 REF → 1 Mbit/s CAN → 节点 7 → 单舵机。J1～J6 保留在原驱动系统。','CONTROLS')
 table(53,150,[232,290,564],['阶段','使用的构建或接口','允许做什么'],[
 ('1   结构与线序核对','不接动力','用四个量规和实际连接器确认空间。先解决防反插、独立停机和防坠。'),
 ('2   只测量','GV5-F103-monitor','采集编码器、ADC 和电压，驱动电源及 PWM 被禁止。无标定时开度留空。'),
 ('3   隔离假负载','单独构建 --load-only','必须断开舵机。执行显式双确认后短时供电，绝不输出 PWM。硬超时 5 s。'),
 ('4   位置实测','外部受限台架、原控制器留作对照','独立验证舵机角度、方向和可用端点，随后再装入夹爪采集双向数据。'),
 ('5   标定后构建','实测文件 + --enable-drive','只用于受保护的空载台架。先读当前开度，准备与使能必须保持当前位置。'),
 ('6   REF 适配','GV5-REF-F405-review','新端点 gv5_exchange 在编号 353。原 K230 软件未随此固件改版。')],55,15)
 ln(53,578,1140,578,RULE)
 section(55,614,'标定文件',331,'空表在 calibration 目录。每个方向 7 个位置点，每点至少记录表内 3 次。电流另测 5 点，每点 3 次。脚本只出待复核草稿。',14.3)
 section(426,614,'超时和停机',331,'150 ms 未续期、编码器失效、过流等会切断输出。保护关断可能掉件，必须有独立承接与动力切断。不能依赖软件急停。',14.3)
 section(797,614,'兼容性',332,'Fibre 描述符有变化。旧版固定校验值的客户端不能直接用。保留原固件和标定。禁止把普通步进驱动改拨码后冒充节点 7。',14.3)
 foot(10,'所有固件只做交叉编译和离线测试，未连接设备    /    空载台架之前禁止直接刷写实机')
def integration():
 title('整机上的位置与受力','整机姿态按本地视频款装配体。没有装入相机、真实线束、负载或外部工装。','VERIFICATION')
 fig('arm',34,151,544,477)
 t(54,662,'原机姿态，夹口 33 mm',20,INK,'b')
 para(54,704,497,'原臂 180 个零件实例和新增 180 个实例汇入同一装配根。候选接触对共 6 对，未检出大于 0.001 mm³ 的新增件对原机重叠。',14.7,GRAY)
 table(614,151,[224,305],['检查项','离线结果'],[
 ('机构开度','28 个开度位置 + 6,601 组行程计算'),
 ('原机干涉','固定姿态回读通过，未做全臂轨迹扫掠'),
 ('滚转包络','固定其余五轴，排除随动轴后约 1.5 mm'),
 ('全开滑块到轨端','1.25 mm，需验证防脱和限位余量'),
 ('质量估计','258～308 g，70% 等效实体时约 275 g'),
 ('质心，法兰坐标','约 (−1.8, −3.2, 46.9) mm'),
 ('对 J5 静态弯矩','约 0.329 N·m，工具轴水平'),
 ('对 J6 最大静态偏心矩','约 0.010 N·m，不含线缆和工件')],50,14.4)
 section(615,654,'仍需现场验证',510,'尚未达到 220 g 减重愿望。先称重、量惯量和线缆回扭，检查 J6 的轴承和保持能力。重新确认零位、工具坐标、相机视野及轨迹，不能沿用原轨迹直接试跑。',14.5)
 foot(11,'原装配的电机与壳体之间另有约 0.00247 mm³ 的微小相交，已独立记录，未归入新增件')
def field():
 title('首件核对记录','建议打印本页随试件保留。先在动力隔离条件下检查结构，电源验证应由具备相应能力的人员在独立试验台进行。','FIELD CHECK')
 t(55,151,'样件编号  ___________________        日期  ___________________        舵机型号  ___________________        复核人  ______________',15)
 table(53,188,[260,382,310,131],['项目','设计参考与核对内容','实测数据或记录编号','结论 / 签名'],[
 ('腕端轴与安装','轴径、D 面、轴伸、紧定、防松、旋转间隙','',''),
 ('夹指和导轨','空程、对称、全开端余量与防脱措施','',''),
 ('舵机耳座和花键','中心螺纹、转角余量与可用脉宽范围','',''),
 ('六芯线束','焊盘通断、载流、受控切断和 CAN 终端','',''),
 ('假负载','RAW6、JR6 波动、过压切断、过流和热稳态','',''),
 ('测流','零点、斜率、独立验证点最大误差与温漂','',''),
 ('开度','双向 7 点、额外验证点偏差、堵塞识别','',''),
 ('恢复行为','复位、断线、旧指令、拔跳线，确认不自启','',''),
 ('整机适配','实际重量、偏心、TCP、线缆余量、摄像头遮挡','',''),
 ('独立保护','急停、限位、支撑、防坠和防夹措施','','')],45,14.5)
 para(54,731,1070,'任一项无依据或未通过，保留原机回装方案。测出与图纸不同的尺寸时记录基准和照片，先改 CAD / 标定，再进入下一阶段。',15,RED)
 foot(12,'签字栏用于记录实测结果    /    本页留空即表示尚未完成现场验收')
if __name__=='__main__':
 for fun in [home,projection,exploded,hub,drive,servo,sequence,power,sampling,firmware,integration,field]:fun()
 g.save()
 with fitz.open(dest) as document:
  for i,page in enumerate(document):
   assert len(page.get_text())>90
   page.get_pixmap(matrix=fitz.Matrix(1,1)).save(str(ROOT/f'work/review-{i+1}.png'))
   if i in (0,1):page.get_pixmap(matrix=fitz.Matrix(2,2)).save(str(OUT/('GV5-orthographic.png' if i else 'GV5-cover.png')))
 print(dest, len(document) if not document.is_closed else 'complete')
