"""Draw two field reference pages from checked Motor-35 pads. No device access."""
from pathlib import Path
from reportlab.pdfgen.canvas import Canvas
from reportlab.lib.colors import HexColor
from reportlab.pdfbase import pdfmetrics as pm
from reportlab.pdfbase.ttfonts import TTFont
import sys,csv,json,hashlib,math
D=Path(__file__).resolve().parent;P=D.parent
sys.path.insert(0,str(P/'electrical'))
import check_source as source,verify_wrist as wrist
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
document=json.loads((P/'reports/zRed-J6.json').read_text('utf-8'))
s=wrist.pcb(source.src,source.src.read_bytes());pads=s['pads']
assert s['pcb_sha256']==document['pcb']['Motor-35']['source']['pcb_sha256']
assert s['pin_order']['P2']==s['pin_order']['P1']==['VCC_IN','VCC_IN','CAN_L','CAN_H','PGND','PGND']
assert s['pin_order']['P3']!=s['pin_order']['P2']
assert pads['U5.6']['net']==pads['P2.3']['net']=='CAN_L' and pads['U5.7']['net']==pads['P2.4']['net']=='CAN_H'
ys=[pads[f'P2.{i}']['xy'][1]for i in range(1,7)]
pitch=[round((a-b)*wrist.UNIT,6)for a,b in zip(ys,ys[1:])]
span=round((ys[0]-ys[5])*wrist.UNIT,6)
assert max(abs(v-1.5)for v in pitch)<.001 and abs(span-7.5)<.001
assert all(t['footprint']=='CONN-TH_HC-ZH1.5-6A-s'for t in source.get() if t['ref']=='P2')
assert all(sha(P.parent/src)==hashval for src,hashval in document['references'].items()if src.endswith(('dummy使用指南v1.3.pdf','dummy V2版本_bom.xlsx','can28.pdf','canbook.pdf')))
lst=list(csv.reader((P/'output/接口/B-CAN-线束表.csv').open(encoding='utf-8-sig')))
expected=[('1、2','VCC_IN','J1','1'),('3','CAN_L','J3','1'),('4','CAN_H','J3','2'),('5、6','PGND','J1','2')]
assert [tuple(r[1:5])for r in lst[1:5]]==expected
out=D/'output/pdf';out.mkdir(parents=True,exist_ok=True)
f=out/'J6-28D-接线卡.pdf'
check={'pcb':s['source'],'sha256':s['pcb_sha256'],'board':s['pin_order'],'pad_intervals_mm':pitch,'span_mm':span,'J6_P2_to_28D':expected,
       'P2.3':pads['U5.6']['net'],'P2.4':pads['U5.7']['net'],'verified_on_device':False,'power_authorized':False}
W=840;H=1188
for n,file in [('m','msyh.ttc'),('b','msyhbd.ttc'),('code','consolab.ttf')]:pm.registerFont(TTFont(n,'C:/Windows/Fonts/'+file,subfontIndex=0))
q=Canvas(str(f),pagesize=(W,H),invariant=1)
q.setTitle('Dummy V2  |  J6 到 28D CAN 转接线');q.setAuthor('Dummy V2  /  B')
dark='#172D36';gray='#465F68';muted='#638087';thin='#CBD9D8';accent='#006D5B';paper='#FFFFFF'
pos='#C0392B';neg='#283641';low='#1267B1';high='#A65300';pcb='#EBF2F1';tblock='#DFEDE6'
def text(x,y,label,size=19,col=dark,font='m',width=None,align='l'):
    label=str(label);w=pm.stringWidth(label,font,size)
    if width and w>width:size*=width/w;w=width
    if align=='c':x-=w/2
    if align=='r':x-=w
    assert 0<x and x+w<=W and size>=13.5 and y<H-5,(label,x,w,y,size)
    q.setFillColor(HexColor(col));q.setFont(font,size);q.drawString(x,H-y,label);return w
def line(x,y,b,c,col=thin,lw=1,dash=False):
    q.setLineWidth(lw);q.setStrokeColor(HexColor(col))
    if dash:q.setDash(9,5)
    q.line(x,H-y,b,H-c);q.setDash()
def square(x,y,w,h,fill,edge=None,r=0,lw=1):
    q.setFillColor(HexColor(fill));q.setStrokeColor(HexColor(edge or fill));q.setLineWidth(lw)
    q.roundRect(x,H-h-y,w,h,r,stroke=int(edge is not None),fill=1)
def dot(x,y,r,fill,edge=None,lw=1):
    q.setFillColor(HexColor(fill));q.setStrokeColor(HexColor(edge or fill));q.setLineWidth(lw)
    q.circle(x,H-y,r,stroke=int(edge is not None),fill=1)
def lines(x,y,items,size=18.5,step=30,col=gray,width=760):
    for k,t in enumerate(items):text(x,y+k*step,t,size,col,'m',width)
def trace(points,col,lw=4,dash=False):
    q.setStrokeColor(HexColor(col));q.setLineWidth(lw);q.setLineJoin(1)
    if dash:q.setDash(10,5)
    p=q.beginPath();p.moveTo(points[0][0],H-points[0][1])
    for xx,yy in points[1:]:p.lineTo(xx,H-yy)
    q.drawPath(p);q.setDash()
def sh(x,y,label):text(x,y,label,23,dark,'b',750)
def top(no,head,lead):
    text(35,40,'DUMMY V2   /   J6    +    SERVO28D CAN',17,accent,'code')
    text(805,40,'zRed v1.3    /    %02d    of    02'%no,16,gray,'code',align='r')
    text(34,95,head,35,dark,'b',770)
    text(35,135,lead,19,gray,'m',769)
    line(35,157,805,157,dark,1.4)
def bottom(label):
    line(35,1126,805,1126)
    text(35,1161,label,15.8,gray,'m',770);q.showPage()
def link(x,y,t,u):
    w=text(x,y,t,16.4,low,'b');line(x,y+4,x+w,y+4,low,.7)
    q.linkURL(u,(x,H-y-7,x+w,H-y+18),relative=0,thickness=0)
    return x+w+25
top(1,'J6 的六芯排线怎样接到夹爪','保留 J5 到 J6 原线。新增一根 ZH1.5 单头 6P 尾线，散线端分到 28D 的两排螺丝端子。')
text(35,195,'仅适用于已核对针序的 zRed v1.3 原板。断电核线，先独立台架验证。',20,pos,'b',763)
# Reference frame for both boards is the component side, never the mating plug view.
text(176,246,'J6  /  Motor-35',22,dark,'b',265,'c')
text(634,246,'MKS 28D CAN V1.0',22,dark,'b',298,'c')
square(41,308,246,298,pcb,'#86A09E',27,2)
square(507,308,260,298,pcb,'#86A09E',23,2)
for x in [63,265,529,745]:
    for y in [330,584]:dot(x,y,9,paper,'#8EA6A4',2)
square(111,305,109,39,paper,gray,3,1.6)
for k in range(6):dot(123+k*17,324,4,muted)
text(165,370,'P1 接上游',17,gray,'b',135,'c')
square(38,393,31,132,paper,gray,3,1.3)
for j in range(6):dot(53,405+21*j,4.3,muted)
text(85,438,'P3',20,gray,'b');text(85,467,'勿接',18,pos,'b')
square(124,557,82,50,dark,None,4)
for k in range(4):square(136+k*17,568,7.5,26,paper)
text(164,544,'S1 朝下',16,gray,'b',117,'c')
square(244,370,53,178,paper,accent,3,1.8)
text(230,436,'P2',22,accent,'b',53,'r')
text(230,465,'从上',16,gray,'m',53,'r')
text(230,488,'往下',16,gray,'m',53,'r')
pins=[(282,386+i*29)for i in range(6)]
for ix,((xx,yy),col)in enumerate(zip(pins,[pos,pos,low,high,neg,neg]),1):
    text(260,yy+6,str(ix),18,col,'code',20,'c');dot(xx,yy,6.5,col)
# 28D terminal order is determined by the blue motor connector facing upward.
square(576,302,122,52,'#206AA1',None,4)
for j,t in enumerate(['A+','A-','B+','B-']):
    dot(592+j*30,317,6,paper)
    text(592+j*30,346,t,15,paper,'code',26,'c')
text(637,378,'J2 电机',16,low,'b',106,'c')
square(504,401,38,135,tblock,'#609579',4,1.6)
square(732,389,38,159,tblock,'#609579',4,1.6)
def screw(x,y,col,on):
    dot(x,y,9.7,paper,col,2 if on else 1.4);line(x-4.5,y+4.5,x+4.5,y-4.5,col,2)
text(523,386,'J3',18,gray,'code',44,'c')
text(751,376,'J1',18,gray,'code',44,'c')
for i,t in enumerate(['5V','GND','IN','H','L']):
    y=418+i*25;col=high if i==3 else low if i==4 else muted
    screw(523,y,col,i>=3);text(552,y+6,t,18.5,col,'code',56)
for i,t in enumerate(['V+','GND','COM','EN','STP','DIR']):
    y=406+i*25;col=pos if i==0 else neg if i==1 else muted
    screw(751,y,col,i<=1);text(721,y+6,t,18.5,col,'code',54,'r')
text(637,461,'28D',22,accent,'b',72,'c');text(637,487,'CAN',17,accent,'b',72,'c')
square(585,568,105,23,dark,None,2)
for i in range(8):dot(596+11.6*i,579,2.8,paper)
text(637,558,'OLED 朝下',15.5,gray,'b',122,'c')
# Motors and debug headers are deliberately not attached to this harness.
trace([(282,386),(337,386),(337,276),(388,276)],pos,4,True)
trace([(282,415),(337,415),(337,386)],pos,4,True)
dot(337,386,6.5,pos);square(388,262,116,28,paper,pos,3,1.8)
text(446,282,'支路保护',16,pos,'b',99,'c')
trace([(504,276),(804,276),(804,406),(761,406)],pos,4,True)
trace([(282,531),(337,531),(337,643),(804,643),(804,431),(761,431)],neg,4,True)
trace([(282,502),(337,502),(337,531)],neg,4,True)
dot(337,531,6.5,neg);text(537,634,'供电负极回路',16,neg,'b',210,'c')
trace([(282,444),(362,444),(459,518),(513,518)],low,4.8)
trace([(282,473),(355,473),(463,493),(513,493)],paper,12.5)
trace([(282,473),(355,473),(463,493),(513,493)],high,4.8)
dot(282,473,6.5,high)
text(404,425,'CAN 双绞',17,accent,'b',131,'c')
text(403,553,'交叉处不相接',15.5,gray,'m',138,'c')
line(36,686,82,686,low,4);text(96,692,'实线为 CAN',17,gray,'m')
line(289,686,335,686,pos,4,True);text(349,692,'虚线为待验电源，未通过前不要接入',17,pos,'b',448)
line(35,714,805,714)
for x0,title in [(40,'J6 右侧 P2'),(224,'线束处理'),(489,'28D 正面端子位置')]:text(x0,745,title,17,gray,'b')
line(35,760,805,760,muted)
rows=[('1、2  母线正','两根绝缘汇接，加保护','右排最上，V+  /  J1.1',pos),
      ('3  CAN_L','一根，和 4 双绞','左排最下，L  /  J3.1',low),
      ('4  CAN_H','一根，和 3 双绞','左排倒数第二，H  /  J3.2',high),
      ('5、6  电源负','两根绝缘汇接','右排从上数第二，GND  /  J1.2',neg)]
for k,(a,b,c,col)in enumerate(rows):
    y=796+49*k
    text(40,y,a,19.5,col,'b',173);text(224,y,b,18.4,dark,'m',252)
    text(489,y,c,18.7,col,'b',309);line(35,y+14,805,y+14)
text(36,1003,'先辨认板端焊盘，再测到每根线。线色和插头正反面都不能定针号。',19.3,dark,'b',762)
lines(36,1042,['若 P2 的 3、4 脚直通电源负极，可能是更改版，立即停用本图。','左排 5V、GND、IN 和右排 COM、EN、STP、DIR 均不接这根线。5V 禁接母线。'],18.4,33,pos,763)
bottom('图示为两板元件面，颜色只区分电气信号。J6 取电尚未实测，首次到货接法见第 2 页。')
top(2,'到货先单独测，再接回机械臂','测试期间 J6 保持原样，28D 不接整臂。台架用的 USB-CAN 只用于联调，装机不必保留。')
sh(35,201,'01   对照旧插头选单头尾线')
lines(36,241,['按原线找同系列、同卡扣的 ZH1.5 单排 6P 带线母壳，另一头六根散线，逐根编号。',
              '相邻针距 1.50 mm，第一至第六针中心距 7.50 mm。针距相同仍需核对外形与防呆。'],18.5,31)
# The dimension is between pin centres. No implicit numbering of a mating-face view.
x1=87;dx=44;x2=x1+5*dx
for i in range(6):dot(x1+i*dx,318,6.4,dark)
for a in [x1,x2]:line(a,330,a,382,muted,1.3)
line(x1,365,x2,365,accent,1.5)
for a,sign in [(x1,1),(x2,-1)]:
    for dy in [-5,5]:line(a,365,a+sign*10,365+dy,accent,1.6)
text((x1+x2)/2,353,'5 × 1.50 mm',16,gray,'code',165,'c')
text((x1+x2)/2,402,'7.50 mm  /  示意非原大',16,accent,'b',282,'c')
lines(361,315,['若用采购表所列兆星弯座，配套线端是','ZX-ZH1.5-6PJK 胶壳和 ZX-ZH1.5-DZ 端子。','该端子图列 26 至 32 AWG。旧清单 22 AWG','不可硬压或剪股。整链载流能力仍须验证。'],17.6,28,gray,435)
line(35,433,805,433)
sh(35,476,'02   独立台架只验证这一套 28D')
lines(36,516,['先固定空载电机，断开电源与 USB 后接线。电机原有四根相线保持在蓝色 J2。','按实板规格使用限流、受保护的直流电源，参考范围 12 至 24 V，接 J1 的 V+ 和 GND。','USB-CAN 总线侧的 H、L 各接 J3 同名端，参考地按适配器说明接 J3 的 GND。','不要接 5V。先核对上电行为、板型、位置和电流回包，避免上电自启或自动回零。'],18.4,31)
text(36,659,'28D 常见默认 ID 0x001 与原臂广播使能地址重叠。不要用出厂设置直接入网。',18.2,pos,'b',764)
line(35,684,805,684)
sh(35,725,'03   合并到原臂之前逐项确认')
def item(y,head,body):
    text(38,y,head,18.7,accent,'b',129)
    lines(176,y,body,17.8,26,gray,622)
item(766,'核对线序',['隔离所有电源和 USB，确认无电再逐线测通断。P2 的 1、2 对母线正，',
                   '5、6 对电源负。3、4 分别核到原板 U5 的 6、7 脚，防止 H/L 颠倒。'])
item(834,'选择供电',['只有母线动态电压、全链载流和保护合格，才接第 1 页虚线。若仅排线',
                   '余量不足，从同一合规电源另引受保护的正负线，P2 只接 3、4，其余绝缘。'])
item(902,'配置通信',['独立核实 1 Mbit/s、项目预留标准 ID 0x3F0 和组地址 0x3F1。',
                   '主控须有夹爪协议支持。观察版锁定动作，接好线不会自动获得夹取功能。'])
item(970,'末端匹配',['确认 28D 为新末端后，将腕端终端从 J6 的 S1 第 4 位迁至 28D 的 SW1。',
                   '不改关节地址。两端各一个 120 Ω，断电量 H/L 约 60 Ω 只能初筛。'])
item(1038,'留弯曲余量',['在腕部动静两侧固定线缆，转动处留活动弯，汇接点避开反复弯曲区。',
                    '避免拉扯端子或绕轴绷紧。未核实转角和线束前，不尝试连续旋转。'])
a=link(37,1103,'28D 实物接线图','https://ae-pic-a1.aliexpress-media.com/kf/Sc6f67c2f36194929a6e8cb0ca7cdc2a74.png')
a=link(a,1103,'28D 原理图','https://github.com/makerbase-motor/MKS-SERVO42D-57D/blob/b2797df7902ce9f1c1943187f4f0285502c2b729/Hardware/MKS%20SERVO28D_CAN%20V1.0_002%20Schematic.pdf')
a=link(a,1103,'兆星胶壳','https://item.szlcsc.com/8494947.html')
a=link(a,1103,'端子线规','https://atta.szlcsc.com/upload/public/pdf/source/20260330/CF9C01A46D81902E1E249F8D92DE4460.pdf')
link(a,1103,'终端电阻检查','https://kvaser.com/developer-blog/how-to-test-your-can-termination-works-correctly/')
bottom('依据 zRed《dummy 使用指南 v1.3》、Motor-35 原始 PCB 与 28D CAN V1.0_002 图纸。实物优先。')
q.save()
check['pdf_sha256']=sha(f)
(D/'核查.json').write_text(json.dumps(check,indent=2,ensure_ascii=False)+'\n','utf8')
print('J6 P2',span,'mm',s['pin_order']['P2'],f.stat().st_size)
