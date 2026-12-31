"""Printable GV4S design review sheets, with a power circuit and field sheet."""
from pathlib import Path
from reportlab.pdfgen import canvas
from reportlab.lib.colors import HexColor
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.pagesizes import A4,landscape
from reportlab.lib.units import mm
from PIL import Image
import os
base=Path(__file__).resolve().parent;out=base/'output'/'pdf'
out.mkdir(exist_ok=True,parents=True)
font=Path(os.environ.get('WINDIR','C:/Windows'))/'Fonts'
for name,f in [('CN','msyh.ttc'),('CB','msyhbd.ttc')]:
 pdfmetrics.registerFont(TTFont(name,str(font/f),subfontIndex=0))
ink='#1A2B38';muted='#485D70';red='#AC2A35';green='#006D5A';blue='#155B9B'
pale='#EBF1F5';line='#CED9DF';white='#FFFFFF';coral='#FFF0EA'
W,H=landscape(A4)
c=canvas.Canvas(str(out/'GV4S-6V.pdf'),pagesize=(W,H))
c.setTitle('Dummy GV4S | 结构评审与 6 V 供电')
def rect(x,y,w,h,fill=white,edge=line,rad=5):
 c.setFillColor(HexColor(fill));c.setStrokeColor(HexColor(edge));c.setLineWidth(.7)
 c.roundRect(x,H-y-h,w,h,rad,stroke=1,fill=1)
def t(x,y,s,sz=10,color=ink,b=False,align='L'):
 f='CB' if b else 'CN';c.setFont(f,sz);c.setFillColor(HexColor(color))
 w=pdfmetrics.stringWidth(s,f,sz)
 if align=='C':x-=w/2
 if align=='R':x-=w
 assert x>0 and x+w<W,(s,x,w)
 c.drawString(x,H-y,s)
 return w
def L(x,y,X,Y,color=ink,lw=1.1):
 c.setStrokeColor(HexColor(color));c.setLineWidth(lw);c.line(x,H-y,X,H-Y)
def dot(x,y,col):
 c.setFillColor(HexColor(col));c.circle(x,H-y,2,fill=1,stroke=0)
def arrow(x,y,X,Y,col=ink):
 L(x,y,X,Y,col,1.4)
 import math
 a=math.atan2(Y-y,X-x)
 for d in [-.48,.48]:L(X,Y,X-5*math.cos(a+d),Y-5*math.sin(a+d),col,1.5)
def head(n,title,tag):
 t(31,32,'DUMMY   /   GV4S',13,red,True);t(810,32,tag,10,muted,False,'R')
 t(30,68,title,23,ink,True)
 L(30,84,811,84,ink,1.5)
 L(30,557,811,557,line)
 t(30,576,'2026-12-21     设计评审版     ·     未通电验证     ·     不作为生产放行或无人运行许可',9,muted)
 t(810,576,f'{n}   /   4',10,ink,True,'R')
def box(x,y,w,h,title,sub='',col=ink,fill=white):
 rect(x,y,w,h,fill,col)
 t(x+w/2,y+(h/2-1 if sub else h/2+3),title,10.5,col,True,'C')
 if sub:t(x+w/2,y+h/2+14,sub,8.7,col,False,'C')
def pic(f,x,y,w,h):
 path=base/'review'/f
 c.drawImage(str(path),x,H-y-h,w,h,preserveAspectRatio=True,anchor='c')
def para(x,y,lines,sz=10.4,dy=17,color=muted):
 for i,s in enumerate(lines):t(x,y+i*dy,s,sz,color)
def row(x,y,w,txt,col=ink):
 rect(x,y,w,27,pale,pale,4);t(x+9,y+18,txt,10.4,col,True)
def end():c.showPage()
head(1,'保留原 J6 电机，减轻手腕外端','结构   /   25 mm 整机姿态')
pic('arm.png',28,97,489,376)
t(42,495,'整机模型没有包含现场腕部相机、电源板和线束。',10,muted)
t(42,515,'装上 50:1 减速器后，严禁沿用直驱固件运行。',11,red,True)
x=526
row(x,101,285,'原方框 GV4  →  窄身 GV4S')
for i,(name,v) in enumerate([('中间驱动座宽度','130 → 83 mm'),('包含导轨止挡的最大宽度','125.8 mm'),('夹爪估重','286 → 246 g'),('名义净开口','0 ～ 66 mm'),('腕心至指垫中心','210.6 mm')]):
 y=151+i*26;t(x+2,y,name,10,muted);t(809,y,v,11,ink,True,'R');L(x,y+8,811,y+8,line,.5)
para(x+2,289,['新支撑集中在摇臂两侧，保留原 120 mm 导轨。','质量不计谐波、10.8 g 定位件、相机和选配件。','窄桥抗扭、夹持力、回差和热稳定性都待测。'],9.8)
row(x,350,285,'先把供电做成独立小支路')
para(x,396,['两块 K230 继续由电脑 USB 供电。', '原 PCA9685 只输出 CH0 脉冲。', '新支路从从臂受控低压母线取电，腕前降至 6 V。','无需为此拆除当前夹爪，也无需重画关节驱动板。','原台式电源断开后再接新供电，禁止两路并联。'],10,19)
end()
head(2,'一套低压电源，两条独立支路','供电结构   /   任同学版 Dummy V2')
t(32,106,'电机支路保持原样。新增夹爪支路从控制开关后的低压分配点接出，走同一束线，采用独立正负线对。',10.4,muted)
box(31,152,131,54,'从臂受控低压母线','图纸标称 24 V，实机待测',ink,pale)
box(209,124,145,43,'原 REF 主控 P1','电机母线 + CAN')
box(404,124,166,43,'Motor-42 / Motor-35','保留原 P1 → P2 级联')
box(633,124,177,43,'J6 的 OUT 端口','先确认余量，首版不取电',red,coral)
L(162,179,183,179);L(183,145,183,233);dot(183,179,ink);arrow(183,145,209,145);arrow(354,145,404,145);arrow(570,145,633,145)
box(209,208,145,50,'支路保险与独立切断','从臂入口附近，低压侧',red)
box(404,208,166,50,'跨关节的一对柔性线','不共用 CAN 或信号回线',red)
box(633,208,177,50,'腕前稳压与过压关断','装在 J6 非旋转侧，6.0 V',red)
arrow(183,233,209,233,red);arrow(354,233,404,233,red);arrow(570,233,633,233,red)
box(31,295,131,48,'电脑 USB','两块 K230 常用供电',blue)
box(209,295,145,48,'腕部 K230','3.3 V / I²C / GND',blue)
box(404,295,166,48,'原 PCA9685','0x40  ·  CH0  ·  50 Hz',blue)
box(633,295,177,48,'MG996R 级舵机','信号、6 V、动力回线',green)
arrow(162,319,209,319,blue);arrow(354,319,404,319,blue);arrow(570,319,633,319,blue);arrow(722,258,722,295,red)
t(601,308,'缓冲',8.5,blue,False,'C')
row(31,368,379,'PCB 焊盘号   /   Motor-35、Motor-42 一致')
para(33,414,['P1 与 P2 的 1、2 为 VCC_IN，5、6 为 PGND。','3 为 CAN_L，4 为 CAN_H。P3 是下载和串口接口。','务必断电核对方向、通断及线序。不要根据颜色或左右判断。','两组并脚不等于已验证能承受两倍额定电流。'],10.1,19)
row(431,368,380,'排除的取电位置')
para(433,414,['板上 U6 是 ME3116，规格上限 1 A，已带其他负载。','REF P3 的电源脚关联 R27 / R29，不能当舵机 6 V 输出。','P2 是透传母线。额外电流将经过前级触点和线束。','任何新增负载前，先核总电源、入口开关和连接器余量。'],10.1,19)
rect(31,498,780,40,coral,coral);t(42,523,'停电或断开 PWM 都可能松爪。共享工位必须独立处理防坠、接物和失电防复动，电脑或摄像头不承担安全联锁。',10.5,red,True)
end()

head(3,'6.0 V 夹爪供电参考电路','低压功能原理图   /   完整网络见 6V-netlist.csv')
t(31,105,'F1 与 K1 放在支路起点。PROTECT 要单独选型并验收。图上电容数值以 µF 表示。未实现前只做限流假负载试验。',10.1,muted)
def cap(x,y,y2,label,sz=8.5):
 h=(y+y2)/2
 L(x,y,x,h-3);L(x-7,h-3,x+7,h-3);L(x-7,h+3,x+7,h+3);L(x,h+3,x,y2)
 dot(x,y,red);dot(x,y2,ink)
 t(x+10,h-2,label.split('/')[0],sz);t(x+10,h+10,label.split('/')[1],sz)
def resistor(x,y,w,name):
 rect(x,y-7,w,14,white,ink,1);t(x+w/2,y+3,name,8.4,ink,False,'C')
t(32,139,'+24 V',9.5,red,True);L(31,149,77,149,red)
resistor(77,149,26,'F1');L(103,149,117,149,red);L(117,149,134,138,red);L(136,149,148,149,red)
t(113,129,'K1 NO',8.4);box(148,135,60,28,'D1 防反',col=red)
L(208,149,367,149,red)
cap(219,149,270,'C1 10µ/50 V',8.1);cap(280,149,270,'C1B 22µ/50 V',8.1)
rect(367,122,132,139,pale,ink)
t(433,139,'U1  K78X6-3AR3',10,ink,True,'C')
for x,y,txt in [(374,154,'2/3/4   IN'),(439,154,'9/10/11 +Vo'),(374,202,'1   Ctrl'),(444,202,'12   Trim'),(399,249,'5/6/7/8   GND')]:t(x,y,txt,8.5)
L(433,261,433,270);L(31,270,808,270);dot(433,270,ink);t(32,284,'P0  动力回线',9)
L(367,198,342,198);L(342,198,342,219);dot(342,219,ink);L(342,219,342,241);dot(342,241,ink);L(342,241,342,270);dot(342,270,ink);t(310,256,'JP1',8.3)
L(499,149,664,149,red);L(499,198,509,198);resistor(509,198,43,'10.2k');L(552,198,557,198);resistor(557,198,42,'732k');L(599,198,604,198);L(604,198,604,149);dot(604,149,red)
t(550,183,'RT2 + RT1  /  0.1%',8.3,ink,False,'C')
cap(617,149,270,'C2 22µ/10 V',8.2)
box(664,127,80,44,'PROTECT','过压及过流',red)
L(704,171,704,270);dot(704,270,ink)
L(744,149,803,149,red);dot(803,149,red);t(806,138,'JS V+ 6 V',9.3,red,True,'R')
cap(752,149,270,'C3 100µ/16 V',8);t(806,285,'JS GND',9,ink,False,'R')
t(31,306,'K1 失电断开。JP1 是本地调试短接帽，短接时禁止输出，悬空即允许开启。RT1、RT2 从输出串到 Trim。',9.6,red)
row(31,320,780,'信号侧   /   复用原控制板，输出侧由受保护的 6 V 另降至 3.3 V')
box(31,369,133,53,'PCA9685','VCC、GND、CH0',blue)
box(247,362,151,67,'U2  ISO7710F D-8','输入 2  /  输出 6',blue,pale)
box(467,369,144,53,'R2   220 Ω','输出串阻',green)
box(676,369,134,53,'JS 信号','R3   10k 至 P0',green)
arrow(164,395,247,395,blue);arrow(398,395,467,395,green);arrow(611,395,676,395,green)
t(205,387,'CH0',8,blue,False,'C');t(433,387,'PWM',8,green,False,'C')
para(33,451,['U2 输入侧 1、3 接逻辑 3.3 V，4 接逻辑地，R1 10k 下拉输入。','输出侧 8 接 VISO33，5 接 P0，7 悬空。两侧各就近 100 nF。','原板 V+ 空置。舵机正负线直接去新支路，不能借信号地过电流。'],9.35,18)
para(447,451,['U3 TLV76033 / DBZ   2 接保护后 6 V，1 输出 VISO33，3 接 P0。','输入、输出各 1 µF 陶瓷。隔离器选 F 后缀，输入断电默认低。','该器件仅处理 PWM，不能判断旧指令，也不构成安全停止。'],9.35,18)
t(31,526,'U1 裸输出为 6.5 V。Trim 开路时可回到 6.5 V。必须先用假负载测量与验证过压切断，禁止直接接舵机试错。',10.4,red,True)
end()
head(4,'离场前把这些数字留下','现场核对表   /   所有空白项均未确认')
t(32,105,'先卸载并可靠承托两臂，再隔离动力后量尺寸。通电测量由熟悉设备的人员在隔离台架上完成。',10.5,muted)
rows=[
('从臂电源与接线','低压输出 ______ V    额定 ______ A    实测最大 ______ A    开关 / 接头额定 ______ A'),
('现有夹爪','舵机铭牌 __________________    电源设定 6.0 V    端电压最低 ______ V    电流峰值 ______ A'),
('母线与接头','实测最低 ______ V    最高含尖峰 ______ V    J6 OUT 是否空闲 ______    端子 / 线径 __________'),
('舵机耳座与花键','孔距 ______ × ______ mm    机身 ______ × ______ mm    花键 ______ 齿    有效角程 ______ °'),
('J6 与减速器','轴伸 ______ mm    可插深 ______ mm    紧定件位置 ______ mm    安装面至输出面 ______ mm'),
('旧工具基准','质量 ______ g    最大开度 ______ mm    25 mm 方块夹力 ______ N    周期 ______ s'),
('新模块假负载','无载 ______ V    动态最低 / 最高 ______ / ______ V    过压关断 ______    反复上电无自启 ______'),
('实物验证','新夹力 ______ N    温升 ______ ℃    反向间隙 ______ mm    J6 偏差 ______ °    丢帧 ______ 次'),
('相机与远程','固定视角 ______    USB 断开重连 ______    联锁与失电防坠验收 ________________________')]
for i,(title,desc) in enumerate(rows):
 y=122+39*i;rect(31,y,779,36,pale if i%2==0 else white,pale,2)
 t(42,y+22,title,10.5,ink,True);t(183,y+22,desc,10,ink)
t(33,500,'记录人 __________________    日期 __________________    未完成项 __________________________________',10.3)
t(33,533,'任一关键项未知时保持未验收。测试记录要和旧夹爪在相同供电、负载、占空比及抓取任务下比较。',10.3,red,True)
end()
c.save()
