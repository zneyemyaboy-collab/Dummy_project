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
dest=o/'docs'/'B-CAN-评审手册.pdf'
p=canvas.Canvas(str(dest),pagesize=(W,H),pageCompression=1)
p.setTitle('Dummy V2 | 单板 CAN 与精细夹爪评审');p.setAuthor('Dummy V2 / B-CAN')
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
 text(44,34,'DUMMY  /  V2      +      B-CAN',13,red,'code')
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
 p.setFillColor(col(bg));p.rect(x+w*.714,H-y-h*.063,.286*w,h*.063,fill=1,stroke=0)
 text(x+.962*w,y+.044*h,'B-CAN     /     '+f'{i:02d}',12,sub,'code','r')
 end()
def para(x,y,title,lines,w=475,fs=14.4):
 text(x,y,title,18,ink,'b',maxw=w)
 for j,s in enumerate(lines):text(x,y+29+24*j,s,fs,sub,maxw=w)
def lbl(x,y,k,title,lines,w=550):
 text(x,y,k,15,red,'code');para(x+42,y,title,lines,w-42)
def link(x,y,name,url,s=12.5):
 text(x,y,name,s,green,'b');p.linkURL(url,(x,H-y-3,x+pm.stringWidth(name,'b',s),H-y+15),relative=0,thickness=0)

plate('整机与尾板','B-CAN-整机')
plate('新旧指尖','B-CAN-细指对比')
start('先用量规判断能不能伸进去','FINE TIPS','两套指型沿用同一滑座。指根的三孔和 0–66 mm 设计开度均保留。细指适用于狭小工位，原短指适合接触面大的工件。')
image('views/slot-gauge.png',44,167,478,286)
para(546,181,'用三个槽做断电试配',['量规文件在 fit 目录，按 1∶1 打印。','槽边的圆点数标识工位，先用卡尺核实打印尺寸。','拆下一根细指，用手轻放。不要靠电机挤入量规。','测试宽度方向时，另一个方向保持开放。'],450)
data=[('圆点','槽宽','槽深','名义单侧余量'),('1','8 mm','1 mm','0.39 mm'),('2','10 mm','4 mm','0.58 mm'),('3','12 mm','8 mm','0.50 mm')]
for j,row in enumerate(data):
 yy=339+j*35
 for x,s in zip([549,652,757,858],row):text(x,yy,s,13.6,ink,'b' if not j else 'cn')
 line(548,yy+10,1001,yy+10)
para(44,495,'接触点与刚度',['末端保留圆角和平面，最后约 5 mm 指垫不刻防滑横纹。','同样的指尖横向力，按长度估算的根部弯矩提高约 20%。','长指更容易弯曲。先试小载荷，再确定材料和夹持力。'],466)
para(547,495,'哪些任务可能受益',['例如从治具槽中侧夹小连接器、塑料销和细管。','夹软件或易划伤表面先验证接触压力。','净宽只能反映可达性，不能代替重复定位测试。'],450)
end('单侧余量按槽宽减去相应插入深度的最大横向包络再除以二。量规只用于尺寸验证，不得代替夹持力试验。')
plate('细指三视图','B-CAN-三视图')
start('装配顺序与首件风险','ASSEMBLY','B01 至 B11 为零件图号。正中导轨采用一轨两滑块，对置齿条驱动平行开合。原电机两侧的外笼已取消。')
image('views/B-爆炸.png',40,150,390,503)
lbl(434,175,'01','先核 J6 和 Mini8',['新增 Ø5 输入、27.5 mm 基准的 Mini8-50，原 J5 不拆借。','定位垫厚 5.6 mm，原 J6 轴不截短。先试双止口与中心插深。'])
lbl(434,276,'02','用 B01 和 B02 固定驱动与电机',['先核四颗长螺钉的工具空间、前后螺钉是否相顶。','尾盖承压台必须接触金属端面，不能压板、磁铁或插头。'])
lbl(434,377,'03','装中置导轨，校准中位',['B04 和 B05 分别为前座与小齿轮。B06 两柱互转 180°。','B07 装 108 mm 轨和 MGN05C 滑块。检查沉头深度。'])
lbl(434,478,'04','细指按对安装',['先把 B10 固定到 B09，再接滑块与 B08。两侧保持同型。','开度 33 mm 时校对中位。检查齿隙和 0、33、66 mm 位置。'])
link(476,594,'视频参考 · 手搓宅','https://www.bilibili.com/video/BV1XQxX6BEgc/')
link(695,594,'滑块外形 · HIWIN','https://www.hiwin.de/en/Products/Linear-guideways/Blocks/Miniature-guides/MGN-HIRES-series/MGN05CZFCM/p/MGN05CZFCM')
end('B-CAN 是根据视频外形和本机装配体独立设计。齿形与内部结构没有作者原始图纸支持，配合面与紧固仍需首件确认。')
plate('腕部视野','B-CAN-镜头视角')
start('相机上置与下置','VISION','K230 通过可调托架安装，夹爪控制不依赖 K230。整机 STEP 提供两种静态角度，切换视图不会向实机下发指令。')
image('views/full-top.png',32,151,492,349);image('views/full-bottom.png',530,151,492,349)
para(47,518,'上置   /   桌面工作优先',['相机移到手腕上方，让出夹爪下侧空间。','主查看器默认打开此视图。实际换向需先核线缆与限位。'],446)
para(543,518,'下置   /   原始装配角度',['保留原模型中 J6 的朝向，需检查相机与桌面间隙。','44° 是相对工具轴的夹角。两种朝向都需要实物标定。'],457)
end('上置按输出端绕 J6 转半周建模。不要把 180° 当成实机可执行目标。回转包络检查仅覆盖 J1–J5 处于图示姿态的情况。')
plate('zRed v1.3 的 J6 备用口与转接线','B-CAN-线束')
start('一块 28D 的工作边界','SERVO28D CAN','机内原有 REF 直接管理夹爪，不增加新控制板。28D 为成品闭环驱动，使用其原厂硬件和固件。')
image('views/board.png',36,163,469,270)
para(528,179,'驱动板负责快速闭环',['SERVO28D CAN 使用磁编码器反馈，在本地执行电流、速度','与位置闭环。需实机确认总线闭环模式。','J1 接受控电源，J3 接 CAN，J2 接绕组。三者不可混接。','核对轴伸 14.2 mm、方孔距 23 mm、板厚与编码器间隙。','按 6.6 mm 低型出线预留，原立式插头需另量净空。'],475)
line(44,440,1006,440)
para(45,485,'zRed 供电尚待实测',['28D 暂按 12 至 24 V 核对。启动和制动峰谷都要测。','原设计给双线供电标注 3 A，前段与六轴共享。','实装端子、整臂电流和温升未核实，暂勿直供。'],455)
para(544,485,'拆掉独立分流器后的变化',['REF 读取 0x38 的驱动器上报值。不能直接等同于','原支路电流、绕组电流或指尖力。读不到可信的电流，','程序只保留诊断，不允许进入动作流程。'],460)
link(46,625,'28D CAN 原厂原理图','https://github.com/makerbase-motor/MKS-SERVO42D-57D/blob/master/Hardware/MKS%20SERVO28D_CAN%20V1.0_002%20Schematic.pdf')
link(529,625,'28D 套件与工作范围','https://manuals.plus/ae/1005008634620249')
end('断电检查 P2 的 5、6 脚是否与电源负极直通。若 3、4 脚直通负极，停用上一页接法。勿凭插头颜色或丝印上电。')
start('CAN 接入前，先把 28D 单独配置好','COMMISSIONING','ID 和波特率必须在与机械臂总线断开的独立台架上配置。软件不会自动改址、校零、使能或扫描未知设备。')
q=[
 ('01','确认端接和地址','核对 REF 端、J6 的 S1 第四位和 28D 的 SW1，只在总线两端各留 120 Ω。出厂 ID 0x001 与原臂广播使能重叠。'),
 ('02','核对独立 ID 与速率','预留标准帧 0x3F0，组地址 0x3F1，1 Mbit/s。先核实总线没有同 ID 设备。禁止使用 0、7 或已有地址。'),
 ('03','确认驱动配置','总线闭环 SR_vFOC，累加校验，指令有应答、主动推送关闭。关闭自动回零和启动动作。'),
 ('04','验证保护和停机','校准磁编码器、测试过载与偏差保护。核实心跳保护确实生效，断电及失联时可能掉件。'),
 ('05','逐项读回','检查硬件号、模式、电流设定、配置、编码器、电流、转速、使能与堵转。0x38 不支持则不使能。'),
 ('06','标定后才进入动作测试','七点量块正反各测，开度行程不能跨单圈接缝。先测空载、再低速试件。确认 J6 的方向、减速比和零点。')]
for j,(n,title,note)in enumerate(q):
 y=183+75*j;text(45,y,n,16,red,'code');text(101,y,title,17,ink,'b');text(102,y+28,note,13.7,sub,maxw=889)
link(45,643,'协议依据 · Makerbase V1.0.9，第 30–40、49–54、96–98 页','https://github.com/makerbase-motor/MKS-SERVO42D-57D/blob/master/User%20Manual/V1.0.9/MKS%20SERVO42%2657D_CAN%20User%20Manual%20V1.0.9_20261112.pdf')
end('仅接收分配给 28D 的完整 ID。当前 REF 工程为独立副本，交付的观察镜像锁定夹爪和六轴驱动写操作。未烧录。')
start('夹持策略和验收','CONTROL','28D 在板内闭环，原 REF 根据开度、速度和电流做外层判定。以下是软件设定与离线验证，尚无实测性能数据。')
para(45,189,'开合与精细区',['12 mm 节径的齿轮同时驱动两根齿条。','理论上每圈总开度变化 24π mm，66 mm 约 315.13°。','细夹模式接近目标时，单次最多 64 个反馈计数，','对应约 0.295 mm 的总开度变化，等待回读后再推进。'],442)
para(542,189,'接触候选与限时保持',['低速下连续三个电流样本超过标定阈值，才停止推进。','过流、堵转、位置异常、丢反馈和通信超时会请求停机。','触碰状态限时 1.5 s，不能用于持续悬吊或防坠。','没有力传感器，不能直接按牛顿控制夹持力。'],465)
line(45,336,1006,336)
para(45,381,'已完成',['上下置整机均保留原机 180 个几何实例。','检查 3,301 个齿形位置、67 档开度和相机投影。','REF 交叉编译与 HEX 回读通过。','分发测试覆盖 2,048 个标准 ID，含错误帧与模拟故障。'],451)
para(545,381,'尚未验证',['实物 28D 的固件、安装、实际电压电流语义和响应延时。','夹指材料、回差、夹持力、线缆回扭、接插件和温升。','真实 640 × 480 视场，手眼变换和工具中心。','带载动态、整臂扫掠和原有 J6 的抖动成因。'],458)
text(45,556,'标称开度 0–66 mm。当前控制源码把动作目标留在 1–65 mm 内，避开未实测的机械端点。',16,red,'b',maxw=949)
text(45,607,'驱动器断电、总线异常和堵转保护均可能释放工件。独立急停和防坠保护必须由现场措施保证。',14,sub)
end('资料目录中提供试配件、主控补丁、观察固件、空白标定表和只读核验表。不要把模拟示例当成现场数据。')
p.save()
with fitz.open(dest)as doc:
 for j,page in enumerate(doc):page.get_pixmap(matrix=fitz.Matrix(.6,.6)).save(str(root/'work'/f'guide-{j+1}.png'))
 print(len(doc),dest.stat().st_size)
