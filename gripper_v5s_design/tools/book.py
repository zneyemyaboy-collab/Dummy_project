from pathlib import Path
import sys,json,math
from reportlab.pdfbase import pdfmetrics as pm
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas
from reportlab.lib.colors import HexColor
from PIL import Image
import fitz
root=Path(__file__).resolve().parents[1];o=root/'output'
W,H=1050,735
for n,f in [('b','msyhbd.ttc'),('cn','msyh.ttc'),('code','consolab.ttf')]:
 pm.registerFont(TTFont(n,'C:/Windows/Fonts/'+f,subfontIndex=0))
dest=o/'docs'/'GV5S-整机装配与选型.pdf'
p=canvas.Canvas(str(dest),pagesize=(W,H),pageCompression=1)
p.setTitle('Dummy V2 | 两款 66 mm 夹爪与 K230 装配评审');p.setAuthor('Dummy V2 / GV5S')
bg='#f5f6f6';ink='#172028';sub='#495861';red='#b32f35';green='#126c67';grey='#c8cfd3'
def col(c):return HexColor(c)
i=0
def text(x,y,s,sz=14,c=ink,font='cn',align='l',maxw=None):
 w=pm.stringWidth(s,font,sz)
 if maxw and w>maxw:sz*=maxw/w;w=maxw
 if align=='r':x-=w
 if align=='m':x-=w/2
 assert x>=0 and x+w<W+.1 and 0<y<H,(i,s,x,w)
 p.setFont(font,sz);p.setFillColor(col(c));p.drawString(x,H-y,s)
def line(x,y,X,Y,c=grey,th=.8):
 p.setStrokeColor(col(c));p.setLineWidth(th);p.line(x,H-y,X,H-Y)
def image(path,x,y,w,h):
 path=o/path
 with Image.open(path) as im:r=min(w/im.width,h/im.height);iw,ih=im.width*r,im.height*r
 p.drawImage(str(path),x+(w-iw)/2,H-y-h+(h-ih)/2,iw,ih)
def start(title,tag='',subtitle=None):
 global i
 i+=1;p.bookmarkPage(f'pg{i}');p.addOutlineEntry(title,f'pg{i}')
 p.setFillColor(col(bg));p.rect(0,0,W,H,fill=1,stroke=0)
 if not tag:return
 text(44,34,'DUMMY  /  V2      +      GV5S',13,red,'code')
 text(W-44,34,tag+'     /     '+f'{i:02d}',12,sub,'code','r')
 text(43,82,title,28,ink,'b')
 if subtitle:text(45,119,subtitle,13.4,sub,maxw=955)
 line(43,142,1007,142)
def end(note=None):
 if note:line(44,663,1007,663);text(44,699,note,13.1,sub,maxw=962)
 p.showPage()
def plate(n,file):
 start(n);path=o/(file+'.png')
 with Image.open(path)as im:ratio=min(W/im.width,H/im.height);w,h=ratio*im.width,ratio*im.height
 x=(W-w)/2;y=(H-h)/2
 image(path,x,y,w,h)
 p.setFillColor(col(bg));p.rect(x+w*.786,H-y-h*.063,.214*w,h*.063,fill=1,stroke=0)
 text(x+.962*w,y+.046*h,'CAD REVIEW     /     '+f'{i:02d}',12,sub,'code','r')
 end()
def para(x,y,title,lines,w=475,fs=14.4):
 text(x,y,title,18,ink,'b',maxw=w)
 for j,s in enumerate(lines):text(x,y+29+24*j,s,fs,sub,maxw=w)
def lbl(x,y,k,title,lines,w=550):
 text(x,y,k,15,red,'code');para(x+42,y,title,lines,w-42)
def link(x,y,name,url,s=12.5):
 text(x,y,name,s,green,'b');p.linkURL(url,(x,H-y-3,x+pm.stringWidth(name,'b',s),H-y+15),relative=0,thickness=0)
plate('整机总览','整机-带K230')
start('怎么选，先看抓取任务','DECISION','两款都保留独立的 J6 谐波。K230 可拆，夹爪的控制链路不依赖相机在线。')
rows=[
 ('指标','A   /   平行连杆舵机','B   /   同轴 28 步进'),
 ('更适合','轻量化、收拢后进窄处','定高抓取、保持指尖深度、复现视频外形'),
 ('净开度与横向占位','0–66 mm，合拢宽 58.3 mm，全开约 104.8 mm','0–66 mm，固定横轨宽 108 mm'),
 ('原 J6 端面到指尖','129.66–136.10 mm，随开度变化','141.25 mm，全程固定'),
 ('最厚处，未装相机','约 39.6 mm','约 33.2 mm'),
 ('腕心到夹持中心，半开','183.60 mm','192.25 mm'),
 ('旋转端估重，裸爪 / 带相机','约 111 / 184 g','约 235 / 308 g'),
 ('主要难点','销轴、齿相与连杆配组，补偿 6.44 mm 深度变化','驱动板尾部净空、轴长、螺纹与横向避障'),
 ('电机与接口','XC330-T288-T，9 V，半双工 TTL','28×30 级步进，15 V，28D RS485'),
 ('位置与电流','舵机反馈和支路电流，需标定','闭环板编码器和支路电流，需标定')]
for k,r in enumerate(rows):
 y=177+k*39
 for m,(x,w) in enumerate([(44,222),(277,354),(650,354)]):text(x,y,r[m],15 if not k else 13.4,ink if not k or m==0 else sub,'b' if k==0 else 'cn',maxw=w)
 line(44,y+13,1006,y+13)
text(44,594,'建议先试 B 的电机与尾盖配合。若 J6 原有抖动对负载特别敏感，优先试 A。',18,red,'b')
text(44,629,'重量按 33 mm 开度、B 电机 103 g、驱动组件 11 g、K230 整板 50 g 估算。外购件要以实际称重为准。',13.5,sub)
end('旋转端估重不含新增减速器、固定定位垫及其锁紧件、前臂控制板和工件。所有尺寸为 CAD 名义值，尚无实物性能结论。')
plate('裸爪整机','整机-裸爪')
plate('同尺度裸爪比较','AB-同尺度对比')
plate('B 缩短尺寸链','B-同轴版侧视')
plate('A 三视图','A-三视图')
plate('B 三视图','B-三视图')
for k in 'AB':
 a=k=='A'
 start(k+('    /    双侧连杆与扇形齿轮' if a else '    /    同轴电机、齿条与中置导轨'),'ASSEMBLY','左图为爆炸示意。每个自制件的 STEP 和试配 STL 按图号放在对应方案目录。')
 image('views/'+k+'-爆炸.png',26,151,410,504)
 if a:
  lbl(445,182,'01','先装 A01 和两块侧板',['Mini8 输出定位后锁三颗沉头螺钉。','用 A02、A03 固定舵机和隔套，注意左、右立柱形状。'])
  lbl(445,292,'02','按齿相装 A08 和 A09',['两个扇形齿轮差半个齿距，禁止用同一件直接镜像。','先调中位再验止挡，后侧 A10 需要 X330 惰轮附件。'])
  lbl(445,402,'03','配组连杆和轴套',['A12 四根等长。先无动力检查两侧能否同步移动。','两种带肩轴套不要混用，螺钉只压轴套，避免夹死。'])
  lbl(445,512,'04','按开度修正深度',['夹持中心相对输出面的轴向位置由连杆决定。','若开度为 g，距离为 43.5 + √[45² − (g/2 − 9.8)²] mm。'])
  link(488,628,'ROBOTIS 原厂尺寸与控制表','https://emanual.robotis.com/docs/en/dxl/x/xc330-t288/')
 else:
  lbl(445,177,'01','保留视频外形，去掉电机侧笼',['四个长螺钉从 B01 背面预穿，再装中心三孔。','B02 的承压台要落在电机金属面，不能靠 PCB 承力。'])
  lbl(445,288,'02','先核 28D 实物，再定尾盖',['现图假设 23 mm 方孔距、Ø5 D 轴前伸 14.2 mm。','板背突出按 6.6 mm 侧出线控制。不可默认原插头能装下。'])
  lbl(445,399,'03','沿正中装导轨',['B04 装前座，B05 紧定在 D 面。B06 两柱相对转 180°。','B07 装 108 mm 轨和两块 MGN05C，确认所有螺钉不顶底。'])
  lbl(445,510,'04','中位啮合，检查全行程',['先把 B10 固定到滑座，再把滑座接到导轨滑块和齿条。','33 mm 中位对齐。手动检查防脱、齿隙和指垫接触。'])
  link(488,628,'参考安装视频 · 手搓宅','https://www.bilibili.com/video/BV1XQxX6BEgc/')
  link(714,628,'HIWIN · MGN05C 尺寸','https://www.hiwin.de/en/Products/Linear-guideways/Blocks/Miniature-guides/MGN-HIRES-series/MGN05CZFCM/p/MGN05CZFCM')
 end('试印件只用于无动力试配。齿面、孔轴配合、材料、螺纹与固定工艺需在加工前单独确认。')
plate('K230 支架','K230-双支架')
plate('上下两种朝向','K230-上下对比')
plate('镜头视线与遮挡','K230-镜头视角')
start('腕部接口与 J6 抖动','JOINT 06','J5 原有减速器留在原位。J6 采用另一只与本地装配体同型的 Mini8-50，原电机轴保持不变。')
para(46,185,'安装基准',['J6 电机为 35-20，原模型轴径 5 mm，外伸 13 mm。','对角孔圈 Ø37.50，原端面止口 Ø26.10。','按本地几何，直接装会出现约 56.42 mm³ 的交叠。','定位垫厚 5.60，正反止口深度分别按 1.65、1.75 设计。','加垫后检查未见实体交叠，仍需量输入孔深和锁紧位置。'],446)
para(548,185,'坐标与速度',['腕心至原 J6 面 62.5 mm，至谐波输出面 95.6 mm。','输出面定位凸台 Ø8.94，中心三孔 PCD13。','50∶1 时，若工具转 60°/s，电机需要 500 rpm。','原 REF 是 1∶1，不能照旧使用旧角度、速度和回零配置。','实际方向、软限位与零位均待确认。'],451)
line(46,355,1004,355)
para(46,401,'先定位抖动来源',['固定并支撑负载，断电检查紧定、轴向窜动与线束回扭。','对照原空腕、装空爪、加相机、再加模拟负载的结果。','授权台架再看低速匀速、换向、静止保持三段。','记录驱动电流、母线最低值、角度误差和温升。'],445)
para(548,401,'换上谐波后的复核',['减速器能改变分辨率和折算惯量，但不能保证消除抖动。','装相机后要单独复测，电缆不得承受持续扭转。','对比的是几何包络，未验证整机动态、安全转速及寿命。','更改机位或工具后重做 TCP、相机内参与手眼标定。'],453)
text(45,587,'关键尺寸有版本差异。供应商若给出 Ø3 输入或 24.5 mm 输出基准，先退回接口核对。',17,red,'b')
text(45,625,'安全前提包括独立切电、防坠、机械支撑和夹点防护。断电有掉件风险。',14,sub)
end('来源为本机 Dummy-B v2 总装 STEP、Mini8 参数图，以及当前主控源码。未经实机确认不得直接烧写评审固件。')
plate('B 驱动与前臂板','B-驱动与前臂板')
start('S62    /    J5 后盖上的控制板','POWER + CAN','前臂板固定在不随 J6 自转的一侧。B 的电机后端保留 28D 驱动板。该接口不负责给 K230 供电。')
image('views/S62-装配.png',34,151,487,283)
image('views/S62-元件.png',527,151,475,283)
para(44,460,'安装空间',['PCB 62 × 28 × 1.6 mm，围绕四个固定点开缺口。','后盖拟换四颗 M3×35。新螺钉没有超出原穿入范围。','原模型的孔道未画全。需实测啮合深度和散热。'],454)
para(552,460,'装配档位互斥',['A 装 9 V 和单线 TTL，B 装 15 V 和 RS485。','J1 为 24 V 标称母线与 CAN，电源余量需实测。','必须先看独立装配清单，禁止混插，JP1 默认断开。'],450)
link(46,622,'MKS 官方驱动板资料','https://github.com/makerbase-motor/MKS-SERVO42D-57D')
link(270,622,'TRACO 模块规格','https://www.tracopower.com/products/tsr1.pdf')
link(469,622,'TI 电子保险丝','https://www.ti.com/lit/ds/symlink/tps2663.pdf')
link(660,622,'TI 电流检测','https://www.ti.com/lit/ds/symlink/ina240.pdf')
end('严格 PCB DRC 与 292 个焊盘网络检查通过。默认钢网含不装件，A、B 分开核过 238、240 个参考开窗。未做板厂放行。')
start('第一轮只验证能否装得下','CHECKLIST','先用量规和样件排除返工风险，再决定是否投入正式加工。每一步都保留回装原夹爪的条件。')
steps=[
 ('01','量 J6、谐波、输出盘','实测 D 面和轴伸、输入插深、止口、螺钉底孔和工具通道。先复核 00、01 两个量规。'),
 ('02','量执行器和接口','A 核舵盘和背侧惰轮。B 核轴长、尾部通长螺钉、驱动板焊点高度、端子及磁铁间隙。'),
 ('03','断电试装，转动和推拉检查','检查夹指滑动、齿形啮合、干涉、挡销和螺钉。确认 0、33、66 mm 三个位置和侧向载荷。'),
 ('04','实物画面与线束','镜头先按 A 47°、B 44° 设置。核实指尖、中心和目标入镜，避开工件、桌面与全行程电缆。'),
 ('05','电气分开验收','先在隔离台架测电压、纹波、保护关断及假负载阶跃。确认档位再接执行器。核对硬件默认状态。'),
 ('06','校准后再评估上机','正反方向各做七点标定，验证故障断电、失联、夹持力和温升。当前交付的监测镜像不会驱动夹爪。')]
for j,(n,h,s)in enumerate(steps):
 y=182+78*j;text(44,y,n,16,red,'code');text(102,y,h,17,ink,'b');text(102,y+27,s,13.4,sub,maxw=897)
text(45,643,'没有上机、打板、烧录或更改机器人现有标定。',15,red,'b')
end('交付中有可拖动整机、STEP、试配 STL、电子工程、程序源码与空白标定记录。工件重量、相机壳和额外线束均未计入。')
p.save()
with fitz.open(dest)as doc:
 for j,page in enumerate(doc):page.get_pixmap(matrix=fitz.Matrix(.53,.53)).save(str(root/'work'/f'book-{j+1}.png'))
 print(len(doc),dest.stat().st_size)
