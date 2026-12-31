from pathlib import Path
from reportlab.pdfgen import canvas
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfbase import pdfmetrics as pm
from reportlab.lib.colors import HexColor
from PIL import Image
import json,math
p=Path(__file__).resolve().parent
o=p/'output';w=p.parent/'work/standard_shaft';v=o/'views'
def read(q):return json.loads(q.read_text('utf8'))
f=read(w/'clearance.json');s=read(o/'single-rail/checks.json')
assert f['TCP_origin_to_tip_mm']==147.75 and s['effective_length']==154.55
assert f['shaft_plane_to_grub']==12.07 and s['grub_center']==12.5
for n,file in [('m','msyh.ttc'),('b','msyhbd.ttc'),('code','consolab.ttf')]:pm.registerFont(TTFont(n,'C:/Windows/Fonts/'+file,subfontIndex=0))
W,H=1100,760
dest=o/'B-标准轴试配说明.pdf'
c=canvas.Canvas(str(dest),pagesize=(W,H),pageCompression=1)
c.setTitle('Dummy V2 | 标准长轴 B 方案 · 装配评审')
c.setAuthor('Dummy V2 / B-CAN')
bg='#F2F5F7';ink='#142C37';sub='#445B68';teal='#006D65';orange='#A3451B';line='#C0CCD1';blue='#005780'
count=0
def tx(x,y,t,size=15,col=ink,face='m',span=996,align='l'):
    ww=pm.stringWidth(t,face,size)
    if ww>span:size*=span/ww;ww=span
    if align=='r':x-=ww
    if align=='c':x-=ww/2
    assert size>=11.4 and x>=0 and x+ww<W+1 and 0<y<H,(x,y,t,size)
    c.setFillColor(HexColor(col));c.setFont(face,size);c.drawString(x,H-y,t)
    return ww
def ln(x,y,u,z,col=line,th=.8):
    c.setStrokeColor(HexColor(col));c.setLineWidth(th);c.line(x,H-y,u,H-z)
def img(n,x,y,width,height):
    q=v/(n+'.png')
    with Image.open(q)as im:
        r=min(width/im.width,height/im.height);a=r*im.width;b=r*im.height
    c.drawImage(str(q),x+(width-a)/2,H-y-height+(height-b)/2,a,b)
def start(title,note,tag):
    global count
    count+=1;c.bookmarkPage('p'+str(count));c.addOutlineEntry(title,'p'+str(count))
    c.setFillColor(HexColor(bg));c.rect(0,0,W,H,fill=1,stroke=0)
    tx(45,34,'DUMMY  /  V2      B     28D CAN',14,teal,'code')
    tx(1055,34,tag+f'    /    {count:02d}',14,sub,'code',align='r')
    tx(43,84,title,31,ink,'b')
    tx(46,120,note,15.4,sub);ln(45,142,1055,142)
def end(s):
    ln(45,705,1055,705);tx(45,734,s,13.2,sub);c.showPage()
def para(x,y,title,lines,wd=452):
    tx(x,y,title,19,ink,'b',wd)
    for j,k in enumerate(lines):tx(x,y+31+26*j,k,15,sub,'m',wd)
def hd(x,y,label,value,cl):
    tx(x,y,value,27,cl,'b',218);tx(x,y+29,label,14.4,sub,'m',220)
def table(y,w,head,rows,step=45):
    for i,ele in enumerate([head,*rows]):
        for j,t in enumerate(ele):
            tx(48+sum(w[:j]),y+i*step,t,14.6,sub if i==0 else (teal if j==1 else ink),'b'if i==0 or j<2 else'm',w[j]-12)
        ln(45,y+i*step+12,1055,y+i*step+12)
def link(x,y,t,u,wd=430):
    a=tx(x,y,t,14,blue,'b',wd);c.linkURL(u,(x,H-y-3,x+a,H-y+16),relative=0,thickness=0)
start('保留 20.5 mm 电机轴，让夹指从两边滑动','B 版标准轴试配方案。沿用同轴 28 步进电机、一块成品 CAN 板、J6 谐波和上置 K230。两侧夹指仍由一个小齿轮同步。','DESIGN REVIEW')
img('guide',32,152,638,374)
para(684,197,'为什么能缩短',['原来的整轨和中心螺钉挡住轴端。','现将两根短轨分别装在横梁的左右两边，','中间留 8 mm，电机轴穿过横梁中央通孔。','青色是短轨，橙色是轴端。'],367)
para(684,377,'需要付出的代价',['两根导轨要对齐，滑块长度必须与模型一致。','横梁、齿条和滑座需要换版。','试装前仍要核实 D 面、端子和线环尺寸。'],368)
ln(45,546,1055,546)
hd(48,598,'J6 安装面到指尖，含谐波','147.75 mm',teal)
hd(309,598,'相对原短轴版的长度变化','+0.50 mm',teal)
hd(571,598,'横梁中央通孔','Ø6.50 mm',ink)
hd(837,598,'首次断电试配建议范围','2 至 64 mm',orange)
tx(46,676,'原短轴版本为 147.25 mm。新增 0.50 mm 来自电机机身按 30.50 mm 建模，滑轨结构没有再增加轴向长度。',15,ink,'m')
end('设计参考与实物分开验收。CAD 只做几何核查，不证明寿命、承载、夹持力或通电安全。图中未建模的软线需要单独检查。')
start('每侧一根 50 mm 短轨，轴端从中间通过','正视图省略夹指和滑座，直接看两块滑块的位置。标注尺寸单位为 mm，尺寸用于采购核对，图像不可当作 1 比 1 钻孔模板。','GUIDES')
img('rail0',35,177,500,170);img('rail66',559,177,500,170)
tx(282,178,'完全闭合 · 内端余量 0.50',15,sub,'b',460,'c')
tx(809,178,'完全张开 · 外端余量 0.50',15,sub,'b',460,'c')
ln(45,366,1055,366)
tx(48,402,'横梁正面孔位与两根短轨的关系',18,ink,'b')
def X(t):return 550+8.3*t
for k in [-1,1]:
    a,b=sorted([4*k,54*k]);c.setFillColor(HexColor('#157F82'));c.rect(X(a),H-489,X(b)-X(a),41.5,stroke=0,fill=1)
for v0 in [-44,-29,-14,14,29,44]:
    c.setFillColor(HexColor('#FFFFFF'));c.circle(X(v0),H-468.25,9.96,stroke=0,fill=1)
    tx(X(v0),434,f'{v0:+}',14,sub,'code',55,'c')
c.setFillColor(HexColor('#d97525'));c.circle(X(0),H-468.25,20.75,stroke=0,fill=1)
for a,b,t in [(-54,-4,'50'),(-4,4,'8'),(4,54,'50')]:
    ln(X(a),513,X(b),513,sub);ln(X(a),497,X(a),520,sub);ln(X(b),497,X(b),520,sub);tx((X(a)+X(b))/2,539,t,16,ink,'b',48,'c')
para(47,581,'孔位与滑块',['两轨同方向，均为端距 10、孔距 15、每轨三孔。','滑块长 16、宽 12、总高 6，两孔跨轨中心距 8。','若商家提供的是 19 mm 长滑块，要重新排布。'],485)
para(557,581,'余量怎么算',['一侧行程 33，滑块长 16，合计占用 49。','50 mm 的轨道剩下 1 mm，两端各分 0.5。','把试配开度限在 2 至 64，两端最小余量增至 1.5。'],491)
end('使用同一安装面和直基准边定位，核对两边高度与滑动阻力。2 至 64 mm 是断电试装建议，不是修改后的固件限位。')
start('装配变化集中在前端','保留原夹指与软垫。B05 小齿轮绕局部 Y 轴翻转 180°，轮毂朝轴尖，齿面朝电机。下图仅作分层示意。','ASSEMBLY')
img('layers',29,164,582,403)
para(625,188,'先在桌面做断电试装',['1. 用孔位试板比对两轨，确认滑块的孔向。','2. B07 装六颗轨道螺钉，中间不要装螺钉。','3. B08、B09 左右件绕轴互转 180°，各两件。','4. 两只防脱挡销移出滑块路径，核实固定方式。'],428)
para(625,365,'轴的削平面比总长度更关键',['紧定螺钉中心距前安装面 12.07。模拟螺钉覆盖范围','约 11.06 至 13.08。按最长 21.0 的轴端算，末端','完整削平段至少要覆盖约 9.94，另留装配与公差余量。','实物削平面长度未知，4.50 是截面厚度。'],430)
ln(45,557,1055,557)
tx(45,595,'安装与工艺边界',18,ink,'b')
tx(45,627,'模型以 4 颗 M2.5×6 前座沉头螺钉试排，名义旋入 2.65。后端贯穿螺钉必须与前螺钉分开核对有效深度、接触和预紧。',15,sub)
tx(45,660,'B08 延长了连接滑座的部分。实物应检查齿根、悬臂挠度、回差和偏载。STEP 中的底孔与螺钉均是简化外廓，未指定加工公差。',15,sub)
end('局部几何验证中，开度约 14.15 或 51.85 时，直径 2.10 的模拟工具能沿 X 方向接近紧定螺钉。尚未验证实际扳手与接线空间。')
start('与加厚前座的整轨方案比较','两种改法都保留普通轴。双轨版优先压缩长度，备选的整轨版可少改零件。不要混用两版的横梁、齿轮方向或滑座。','TRADE-OFF')
table(180,[222,383,404],['项目','双短轨 · 本次优先试配','单整轨 · 加厚前座备选'],[
 ('导轨与滑块','2 × 50，分别带一个短滑块','1 × 108，带两个短滑块'),
 ('结构变化','B07 穿孔，B08、B09 换版，B05 翻装','B04 改为厚 10.15 的整体前座'),
 ('整机局部轴向长度','147.75，含谐波','154.55，含谐波'),
 ('电机轴长 21.0 时','轴端低于轨顶 0.95，孔单边余量 0.75','轴端距横梁 0.65'),
 ('主要风险','两轨共线、轨端余量、齿条连接处刚度','增加 6.8 长度，腕端力矩和相机视野需复核')],40)
img('whole',36,410,378,280)
para(426,456,'整机与相机验证',['双轨整机 STEP 已重新读回，共 180 个原机实例、157 个夹爪与相机实例。','J1 至 J5 仅核静态参考姿态，未做带载全臂轨迹验证。','K230 在 44°、400 × 240 模型下检查 67 档开度，670 条目标射线中，','9 条被完全闭合的软垫遮挡，开度 1 至 66 未观察到目标点遮挡。'],612)
tx(426,619,'暂缓下单加工',17,orange,'b')
tx(426,649,'先拿到实际电机的 D 面、孔深和尾板接插件尺寸，再核实导轨工程图与上电保护。',14.8,sub,'m',620)
end('相机、后端线束、整臂装配和视线数据以双轨版为准。整轨备选只验证局部实体，未重新验证相机及整臂。')
start('实物确认清单','数量按一台计算。下列内容可以直接用于询价。供应商页面是规格参考，没有确认某个具体批次已经匹配图纸。','FIT CHECK')
table(182,[208,155,646],['零件','数量','要求或待确认项'],[
 ('MKS 28D CAN MT','1 套','28×30 级电机，轴径 5，实测轴伸、D 面、止口、23×23 前孔距及后端含线高度'),
 ('MGN5 短轨','2 根','长 50，宽 5，高 3.6。孔距 15，两端各 10，三孔，确认沉孔与 M2 头部形式'),
 ('MGN5C 短滑块','2 个','长 16、宽 12、安装高 6。跨轨两孔 M2，中心距 8，螺纹深约 1.5'),
 ('B07 / B08 / B09','1 / 2 / 2','先无负载试装，检验平行度、行程、齿侧间隙、卡滞及螺钉突出量'),
 ('B02、J6、K230','沿用方案','尾盖按相对两侧电源与 CAN 重新安排开窗。端子仍是包络，线环与实际孔位待量')],45)
tx(46,466,'先做这一步',19,ink,'b')
tx(46,499,'请商家给带尺寸的导轨和滑块图。首件可以只印 Rail-Spacing-Test.stl，按实际导轨检查三孔、8 mm 中缝和直线对齐。',15,sub)
tx(46,529,'断电核对后再决定其余机械件。真实 CAN 回读、J6 供电余量和夹持动作都需要独立验收。不要直接接电或批量下单。',15,sub)
ln(45,557,1055,557)
link(47,594,'短轨长度与短滑块孔型参考 · RobotDigg','https://www.robotdigg.com/product/839/440C-SUS-MGN5-linear-rail-with-carriage')
link(558,594,'滑块尺寸参考 · FON','https://www.fonlinearguide.com/product/en/mgn5.html')
link(47,628,'电机套餐候选 · 创客基地','https://item.taobao.com/item.htm?id=729403520934')
link(558,628,'28D CAN 原理图 · Makerbase','https://github.com/makerbase-motor/MKS-SERVO42D-57D/blob/master/Hardware/MKS%20SERVO28D_CAN%20V1.0_002%20Schematic.pdf')
tx(46,676,'询价要注明 16 mm 短滑块、横向两孔及导轨端距。仅看 MGN5C 型号无法确认所有孔位。',15,orange,'b')
end('本资料只供结构选择与试装。对应目录 standard_shaft，保留原 14.2 mm 方案作对照。')
c.save();print(dest.name,dest.stat().st_size,'pages',count)
