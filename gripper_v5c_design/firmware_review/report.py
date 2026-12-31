"""Printable Chinese technical brief, generated only from local evidence and synthetic checks."""
from pathlib import Path
import csv,hashlib,json,math
from reportlab.pdfgen import canvas
from reportlab.pdfbase import pdfmetrics as pm
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.colors import HexColor as color
D=Path(__file__).resolve().parent
P=D.parent
def data(path):return json.loads((D/path).read_text('utf8'))
def rows(path):return list(csv.DictReader((D/path).open(encoding='utf-8-sig')))
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
v=data('validations.json');e=data('evidence.json')
g=data('engineering.json');r=data('guarded/integration.json')
assert r['core_patch_sha256']==v['review_sha256']==sha(D/'guarded/contact-review.patch')
assert r['patch_sha256']==sha(D/'guarded/REF-observe-review.patch') and not r['motion_binary']
assert v['dense']['sustained']['locked']==4304 and g['grip_cases']==640
assert v['stock_files']['matched']==81 and v['standard_shaft']['matched']==34
def url(k):return next(q['原址'] for q in rows('manifest.csv')if k in q['公开路径'])
def issue(num):return e['owner_comments'][str(num)]['url']
def prompt(o):return e['can_manuals'][str(o)]['url']
sz=1100,770
dest=D/'output/pdf/B-28D-源码与可行性核查.pdf';dest.parent.mkdir(parents=True,exist_ok=True)
for n,f in [('regular','msyh.ttc'),('bold','msyhbd.ttc'),('mono','consolab.ttf')]:
    pm.registerFont(TTFont(n,'C:/Windows/Fonts/'+f,subfontIndex=0))
c=canvas.Canvas(str(dest),pagesize=sz,pageCompression=1,invariant=1)
c.setTitle('Dummy V2 | B 方案的源码、通信与夹持验证');c.setAuthor('Dummy V2 / B CAN')
ink='#182C36';sub='#3F5863';muted='#607680';line='#CED9DA';deem='#EDF2F2'
green='#056B5B';red='#AB3D21';blue='#125E96';yellow='#A35A0F'
W,H=sz;i=0
def tx(x,y,t,s=16,col=ink,face='regular',w=None,align='l'):
    text=str(t);width=pm.stringWidth(text,face,s)
    if w and width>w:s*=w/width;width=w
    assert s>=12 and x>=0,(i,t,s)
    if align=='c':x-=width/2
    if align=='r':x-=width
    assert x>=0 and x+width<=W and 8<y<H-3,(i,t,x,y,width)
    c.setFillColor(color(col));c.setFont(face,s);c.drawString(x,H-y,text)
    return width
def lin(x,y,a,b,cl=line,sw=1,dash=False):
    c.setStrokeColor(color(cl));c.setLineWidth(sw)
    if dash:c.setDash(4,3)
    c.line(x,H-y,a,H-b);c.setDash()
def rect(x,y,w,h,col):
    c.setFillColor(color(col));c.rect(x,H-y-h,w,h,stroke=0,fill=1)
def dot(x,y,col,r=3):
    c.setFillColor(color(col));c.circle(x,H-y,r,stroke=0,fill=1)
def link(x,y,name,url,fs=14):
    w=tx(x,y,name,fs,blue,'bold');lin(x,y+4,x+w,y+4,blue,.5);c.linkURL(url,(x,H-y-6,x+w,H-y+fs),relative=0,thickness=0)
    return x+w+26
def para(x,y,ls,w=997,s=16,dy=28,cl=sub):
    for k,t in enumerate(ls):tx(x,y+k*dy,t,s,cl,w=w)
def title(y,txt,x=48,w=990,col=ink):
    tx(x,y,txt,20,col,'bold',w)
def heading(head,subhead,tag):
    global i
    i+=1;c.bookmarkPage(f's{i}');c.addOutlineEntry(head,f's{i}')
    tx(49,35,'DUMMY V2    /    SERVO28D CAN     +     B',14,green,'mono')
    tx(1050,35,f'{tag}       {i:02}  /  08',14,sub,'mono',align='r')
    tx(46,87,head,32,ink,'bold',998)
    tx(49,125,subhead,16.5,sub,w=1002)
    lin(48,148,1052,148,ink,1)
def end(txt):
    lin(48,714,1052,714)
    tx(49,743,txt,13.4,sub,w=884)
    tx(1051,743,'2026-12-29',13,muted,'mono',align='r');c.showPage()
def table(y,widths,head,items,h=39,colors=None,x=48,s=15.3):
    offsets=[x+sum(widths[:j])for j in range(len(widths))]
    assert len(head)==len(widths) and x+sum(widths)<=1054
    for j,t in enumerate(head):tx(offsets[j]+2,y,t,14.5,muted,'bold',widths[j]-12)
    lin(x,y+13,x+sum(widths),y+13,muted,.85)
    for k,row in enumerate(items):
        assert len(row)==len(head)
        for j,t in enumerate(row):
            col=(colors or {}).get((k,j),ink)
            tx(offsets[j]+2,y+1+(k+1)*h,t,s,col,'bold'if j==0 or col!=ink else 'regular',widths[j]-13)
        lin(x,y+14+(k+1)*h,x+sum(widths),y+14+(k+1)*h,line,.72)
def point(idx,y,head,lines):
    tx(48,y,f'{idx:02}',17,green,'mono');tx(90,y,head,19,ink,'bold',495)
    para(90,y+30,lines,505,15.8,25)
def stats(y,values):
    w=1004/len(values)
    for k,(num,l,col)in enumerate(values):
        x=48+k*w
        if k:lin(x-18,y-26,x-18,y+39)
        tx(x,y,num,29,col,'bold',w-28);tx(x,y+31,l,14.5,sub,w=w-28)
# 1
heading('B 方案可以继续，先验证一套电机和板卡','保留 28 步进、标准长轴双短轨和单块 CAN 驱动板。现阶段能确认主控接入路径，实发板的反馈能力仍待核实。','DECISION')
c.drawImage(str(P/'standard_shaft/output/views/hand.png'),626,H-637,391,456,preserveAspectRatio=True,anchor='c')
tx(820,663,'项目装配模型  /  隐去上置 K230 以展示结构',13.6,muted,'regular',412,'c')
point(1,197,'主控适配可以自己做',[
 '原臂 REF 发 CAN 指令，成品 28D 执行电机闭环。',
 '沿用机内总线，不增加第二块电机驱动或串口转换板。',
 'K230 可以用作视觉辅助，拔掉相机也保留控制链路。'])
point(2,347,'位置有协议依据，电流需要逐批确认',[
 '0x31 读编码器。0x38 在新版资料中回传电流和电压。',
 '0x83 只描述设定值。未见直接以牛顿回传夹持力的接口。',
 '接触候选只表示值得停下来检查，不能据此提起工件。'])
point(3,496,'采购只考虑套餐四，数量一套',[
 '核对 SERVO28D CAN 2830 MT 的板型、回包和轴端平面。',
 '条件满足后先做独立台架验证。不要先买整套 CNC 零件。',
 '现方案保留整根 20.50 mm 轴，无需定制 300 套短轴。'])
tx(48,661,'暂缓整机接电、吊载与批量加工',18,red,'bold')
end('本次控制验证全程离线。未下单、未向第三方发送消息、未连接机械臂或刷写固件。尾盖仍为安装空间示意。')
# 2
heading('厂家只公开了部分软件，版本号也有歧义','已核对官方仓库的两个分支、历史手册、上位机源代码和作者答复。蓝色下划线可打开证据。','EVIDENCE')
title(190,'同名 V1.0.9 手册的差别')
table(229,[230,131,176,230,237],['手册版本标记','页数','28D CAN 板型','0x31 位置 / 0x98 心跳','0x38 电流及电压'],[
 ['2025 年 11 月版本','106','6，见第 33 页','第 27 / 44 页','检索和逐节核对未见'],
 ['2026 年 9 月版本','118','6，见第 38 页','第 32 / 50 页','第 3 页新增，第 40 页详述']],40,{(1,4):green})
a=link(50,355,'旧版手册原件',prompt(2025));a=link(a,355,'新版手册原件（文件日期 2026-11-12）',prompt(2026));link(a,355,'厂家对 28D 手册适用性的答复',issue(36))
para(49,399,['旧版没有记载，不能倒推出旧板一定不支持。新版列出了协议，也不能证明某个店铺的库存已经支持。'],1000,16.2,26,red)
title(455,'公开文件分别能解决什么')
para(49,493,[
 'V1.0.3 的 source code 是 Windows Forms 串口工具。Form1.cs 第 139 行列出板型 6，未搜到 0x38 指令常量。',
 'V1.0.9.2 的 PC 软件包可见 2 个 EXE 和 3 个 DLL。官方示例有 14 个 Arduino 文件，未发现可构建的 28D 电机工程。',
 '两个分支中的升级文件均为 IAP_S42&57D_20260822.bin，83,968 字节，Git 对象一致。未核实 28D 刷写兼容性。',
 '28D 和 42D 电路图均标 N32L403KBQ7，板型编号和时钟电路有差异。不要凭相同主芯片给 28D 刷这份文件。'],1000,15.5,31)
a=link(50,650,'原厂闭源答复',issue(33));a=link(a,650,'不支持自刷程序',issue(30));a=link(a,650,'公开的电脑端源码包',url('source code.zip'));a=link(a,650,'升级文件说明页',url('20260822.bin'));link(a,650,'关于电流模式的答复',issue(39))
end('23 个官方文件逐项核对 Git 对象与 SHA256。两份手册的章节和源文件链接在 evidence.json 和 manifest.csv 中。')
# Independent public host implementations
clients=data('interop.json')
assert clients['clients']==6 and clients['files']==22 and clients['positions'][0]==[16384,16384,0]
source=clients['source_urls']
heading('开源控制端能交叉核对协议，不能替实发板背书','抽查 6 个第三方项目中的 22 个源码或说明文件。只读文本并核对 Git 对象，未运行下载的程序。','CROSS-CHECK')
title(188,'开源项目分别提供了什么')
table(230,[214,371,419],['来源','能交叉核对的部分','直接用于 Dummy 的风险'],[
 ['STM32F4 示例','说明列出 28D，位置查询使用 0x31','所查位置函数的地址参数只有 8 位，容不下 0x3F0'],
 ['Python CAN 库','标注兼容 28D，支持位置、电流设定','位置代码只读前 4 字节，不能直接用于开度换算'],
 ['MKSCanTester','位置用有符号 48 位，电压和电流各 16 位','作者实测为 57D 1.0.6，该板对 0x38 无应答']],39,{(1,2):red})
a=link(50,394,'STM32F4 位置实现',source['mks.c']+'#L88-L121');a=link(a,394,'Python 位置实现',source['servo.py']+'#L180-L186')
a=link(a,394,'Rust 回包实现',source['response.rs']+'#L320-L328');link(a,394,'作者的实机记录',source['hardware.md']+'#L223-L229')
title(450,'只取前四个字节会丢失一整圈')
tx(49,498,'00 00 00 00 40 00',25,green,'mono');tx(367,498,'完整读出 16,384，截取前四字节会得到 0。',16.5,sub)
tx(49,534,'FF FF FF FF FF F0',25,green,'mono');tx(367,534,'完整读出 -16，截取前四字节会得到 -1。',16.5,sub)
para(49,586,[
 '手册第 38 页的版本字段也有歧义。57D 旧板记录显示，六字节 0x40 回包可能没有单独引导标志。',
 '最终候选对六字节 0x40 只留原始字段。穷举尾字段 256 种值，均未取得身份确认。七字节版本还要核对全部配置。',
 '0x38 与 0x40 的长度规则不同。新版手册第 40 页的两条 0x38 示例都是六字节，本项目严格检查长度与累加校验。'],1000,15.5,31)
end('比对的是公开协议与样本，不推断实发 28D 的固件版本。原始链接和复算结果见 public_clients.json 及 interop.json。')
# 3
heading('主控已适配单板 CAN 协议，供电余量需另验','架构保留原厂闭环。厂家商品图中的内部更新频率不能当成 CAN 电流回读频率。','INTEGRATION')
for x,t,below in [(50,'电脑端','显示、记录、监督'),(280,'原臂 REF','CAN1 主控分流'),(560,'J6 的 P2','物理走线与母线'),(832,'28D CAN','磁编码器和电机闭环')]:
    tx(x,204,t,21,green,'bold');tx(x,232,below,14.6,sub)
for left,right,t in [(164,262,'USB'),(423,539,'CAN1'),(704,812,'同一总线')]:
    lin(left,200,right,200,muted,1.3);lin(right-6,196,right,200,muted,1.3);lin(right-6,204,right,200,muted,1.3)
    tx((left+right)/2,190,t,13,muted,'regular',100,'c')
table(287,[203,363,438],['核对项','已有依据','实物验收重点'],[
 ['CAN 通信','原臂 1 Mbit/s，标准帧，预留 0x3F0','默认 0x001 与原臂广播使能地址重合，禁止直接并入'],
 ['zRed v1.3 接口','P2 的 3、4 为 CAN_L、CAN_H','另版 3、4 为电源地。断电核实版本、针序和终端'],
 ['J6 取电','原版 P2 的 1、2 接 VCC_IN，5、6 接 PGND','共享线束载流、支路保护、插头温升与再生过压待测'],
 ['独立故障保护','0x98 可配置失联停止，默认值 0 表示关闭','模拟总线中断时无法确认失能。须验证独立断电和防坠']],44,{(0,2):red,(1,2):red})
title(530,'为什么还不能直接从 J6 上电')
para(49,566,[
 '之前的 PLECS 压力场景中，六轴等效 2.88 A 加驱动支路 0.42 A，共用首段峰值 3.301 A，超过项目 3 A 筛查值。',
 '按 12 V 电源带载时输入最低 11.348 V。24 V 上浮 5% 的轻载样例最高 25.154 V。两者均越过资料中的 12 至 24 V。',
 '这些是边界假设，尚未测出你的实机峰值。若共享干线余量不足，可从臂内同一电源另走受保护支路，再核电压。'],1000,15.3,29)
a=link(50,681,'28D CAN 原理图',url('28D_CAN V1.0_002'));a=link(a,681,'42D CAN 原理图',url('42D_CAN V1.0_003'));a=link(a,681,'28D CAN 正背面实物图',g['board_assets'][0]['url']);link(a,681,'厂家产品参数图',g['board_assets'][1]['url'])
end('现有 52 组电路仿真和 CAN 负载模型用于筛查。总线报错、板端停止、支路断电与夹持保持要分别验收。')
# 4
heading('CAN 按时回包，也可能重复同一个旧读数','下图用同一条模拟轨迹展示误判。故障来自刻意设置的慢刷新，尚未测出实发 28D 的内部刷新周期。','COUNTEREXAMPLE')
title(191,'15 ms 的短时阻力如何被误认成持续受阻')
tx(49,226,'电流示例  /  mA',14,sub,'bold')
lin(626,219,650,219,green,2.5);tx(657,225,'模拟真实输入',14,green)
dot(817,219,red,4);tx(830,225,'驱动回传值（0x38）',14,red)
x=lambda t:122+t/205*890
Y=lambda v:411-(v-60)/380*154
rect(x(72),253,x(87)-x(72),158,'#FCECE1')
for ma in [120,250,380]:
    lin(122,Y(ma),1012,Y(ma),line,.8);tx(104,Y(ma)+5,ma,13.3,sub,'regular',align='r')
for t in (0,30,60,90,120,150,180):
    lin(x(t),253,x(t),411,line,.7);tx(x(t),432,t,13.3,sub,'regular',align='c')
tx(1012,433,'ms',13.3,sub,'regular',align='r')
lin(122,411,1012,411,muted)
def plot(pts,col,lw=2.6):
    for a,b in zip(pts,pts[1:]):lin(x(a[0]),Y(a[1]),x(b[0]),Y(b[1]),col,lw)
plot([(0,120),(72,120),(72,380),(87,380),(87,120),(205,120)],green)
d0=rows('hold_example.csv')
cnt=0
for t in d0:
    if t['tx'].startswith('38 '):
        b=bytes.fromhex(t['rx']);value=int.from_bytes(b[3:5],'big');tt=int(t['time_after_move_ms'])
        if value>200:
            assert t['source_time_ms']=='86';cnt+=1
        dot(x(tt),Y(value),red,4.8)
assert cnt==4
tx(x(80),244,'72 至 87 ms',13.5,red,'bold',120,'c')
lin(x(165),299,x(165),411,muted,1,True)
tx(x(165)-8,339,'165 ms 请求停车',14,ink,'bold',167,'r')
tx(x(195),266,'195 ms 误判',14,red,'bold',149,'r')
para(49,478,[
 '板内每 150 ms 更新一次。控制器在 100、130、160、195 ms 收到的电流回复均来自第 86 ms 的同一次采样。',
 '未限制数据延迟的中间版已复查停车状态，仍有 15 / 150 个相位误报。按时收到回复不能证明读数已刷新。'],1000,15.5,30)
title(565,'最终候选如何处理',col=green)
para(49,602,[
 '上限未知或超过 70 ms，候选拒绝动作。该值沿用项目试算窗口，未作为厂家性能指标，也不能单独证明安全。',
 '已验证上限时，先检查起步前新电流、夹紧方向和连续位置，再请求停车。收到 F4=1 只说明停车开始。',
 '等超过已验证的延迟上限，再完整核对 6 项新应答。检查时间计入原有 1.5 秒保持时限，未延长夹持时间。'],1000,15.5,29)
end('原始反例见 hold_example.csv。这里的 120 和 380 mA 均为模拟注入值。第 86 ms 由模拟器记录，回包不含这一时间戳。')
# 5
heading('能挡住哪些错误，还会漏掉什么','对同一批合成信号复测。每类 144 组，覆盖两个旋向、四种调度周期、三种应答延时和六个起始相位。','VALIDATION')
table(193,[322,287,395],['典型情况','原控制逻辑','最终候选逻辑'],[
 ['启动前电流先升高','120 组已起步，24 组未动','144 组均在第一步前拦截'],
 ['转速为零但位置还在变化','144 组报接触候选','144 组因矛盾锁定'],
 ['正常闭合后稳定受阻的样例','144 组报接触候选','144 组复核后报候选，仍未证明已夹稳'],
 ['停车后的 9 类异常','1,296 组过早进入候选','全部没有报候选。失联时无法确认失能'],
 ['所有读数同时冻结，仍按时应答','144 组报接触候选','故意提供错误延迟上限时，144 组仍误报']],40.5,{(0,2):green,(1,2):green,(4,2):red})
title(461,'在给定延迟上限下再做 49,700 组检查')
def bar(y,name,items,total):
    tx(48,y+4,name,15,ink,'bold',205)
    start=267
    for count,col in items:
        rect(start,y-11,515*count/total,18,col);start+=515*count/total
    tx(810,y+4,f'{total:,} 组',15,sub,'bold')
bar(508,'持续受阻',[(20546,green),(4304,yellow)],24850)
bar(549,'短暂受阻 15 ms',[(24850,blue)],24850)
for x0,col,txt in [(48,green,'20,546 组进入接触候选'),(353,yellow,'4,304 组保守锁定'),(602,blue,'24,850 组继续下一小步，零接触误报')]:
    rect(x0,575,12,12,col);tx(x0+22,587,txt,14.6,sub)
para(49,633,[
 '枚举 1 至 70 ms 的整数刷新周期及所有整数相位。分别让整组、仅电流、仅转速、仅位置或仅状态延迟，调度取 5 和 10 ms。',
 '持续受阻时没有样例继续夹紧。被识别的样例在受阻后 93 至 258 ms 发出停车请求。这段时延不能用作硬件保护保证。'],1000,15.1,30)
end('场景计数不代表实机概率。冻结反例刻意违反可信上限假设，无法单靠同一块驱动板自己证明反馈可靠。')
# 6
heading('主控已经能编译，整段慢速夹取仍有时间限制','完整 REF 工程仅链接只读观察版本。动作分支使用 PC 测试替身，测试中的电流、转速和负载均为构造量。','FIRMWARE')
stats(207,[('2,048','标准 CAN 地址逐一验证',green),(f"+{g['FLASH_bytes_delta']:,} B",'候选观察版闪存增量',ink),(f"+{g['RAM_bytes_delta']} B",'普通 RAM 增量',ink),('0 次','对真实设备写入',green)])
para(49,296,[
 f"原观察版重建后的 350,192 字节逐字节一致。候选版 {r['image']['bytes']:,} 字节，主控与上位机离线测试通过，原始文件未覆盖。",
 '两次链接都将 64 KiB CCMRAM 保留给 ucHeap，不能据此判断运行时堆余量。实际任务栈、调度抖动和电流仍需实测。'],1000,15.4,28)
title(383,'长行程按原 14 秒上限处理')
table(423,[207,267,530],['离线试验','结果','工程含义'],[
 ['9,744 组行程组合','6,096 完成，3,648 拒绝','被拒的样例均未移动。通过的最长 11.996 秒，使用理想运动模型'],
 ['144 组原行程再测','136 完成，8 组先拦截','包括原来 5 组超时及 3 组保守拒绝。保持行程和速度上限'],
 ['65 mm 至 1 mm 慢夹','单段预算 22.188 秒','不能靠一次慢夹覆盖全程。此为保守预算，实际执行时间会不同'],
 ['48 组独立确认试验','8 组完成，40 组未续行','中间停在 33 mm。无确认、接触或故障时不自动发第二个命令']],41,{(2,1):red})
para(49,653,[
 '优先把夹爪预置在已知工件宽度附近，再做短行程慢夹。1.5 秒测试保持上限到时会请求停止和失能，可能松爪。',
 '运动授权、真实夹持时长、意外掉电防坠及负载保护尚未解决。当前候选只能用于评审，不能拿来吊载。'],1000,15.3,29,red)
end('可复现记录见 guarded/integration.json、guarded/retest.json 和 guarded/replay。本地交付版本保持只读。')
# 7
heading('先核实一套，再决定是否加工','下表按双齿条机构反推电机需求。夹爪两侧对称接触、物体居中、竖直受载。未包含偏心、冲击和指根变形。','BENCH PLAN')
title(189,'B05 节圆半径 6 mm  /  两侧夹指共同分担负载')
para(49,225,[
 '示例取静摩擦系数 0.4、有效效率 0.8、设计系数 2。每侧正压力 F = 2m(g + a) / (2μ)，持续轴端转矩 T = 2Fr / η。'],1000,15.3)
items=[]
for mass in [50,100,200]:
    u,w=[x for x in g['example']if x[0]==mass]
    items.append([f'{mass} g',f'{u[-2]:.2f} N',f'{u[-1]:.1f} mN·m',f'{w[-1]:.1f} mN·m'])
table(269,[185,235,285,299],['假设工件质量','静态每侧正压力','静止所需转矩','向上 2 m/s² 所需转矩'],items,36,{(1,2):green,(1,3):green})
para(49,424,['这些数字是选型需求。尚未核实这套电机在实际散热条件下的持续转矩。驱动板的 0 至 3 A 配置范围不能当作电机额定值。'],1000,15,27,red)
title(475,'向商家取证和首件验收')
for j,(n,t)in enumerate([
 ('板卡与固件','同一块 28D CAN 的 0x40、0x31、0x38 和 0x98 原始回包，附实发固件日期。核对工作电流设定。'),
 ('采样能力','同一 0x83 设定下比较空载、受控带载和退开。对照独立仪器测更新延迟，确认 I_ACT 的物理含义。'),
 ('尺寸和力矩','D 面须覆盖安装面前 11.06 至 13.08 mm。核对前孔、带插头尾部高度、线环外廓和低速持续转矩。'),
 ('首件顺序','先隔离核对板卡，断电检查 2 至 64 mm。具备独立切电和防坠后做受控试验，最后决定 CNC。')]):
    y=518+j*42;tx(49,y,n,15.5,green,'bold');tx(205,y,t,15.3,ink,w=845)
a=link(49,692,'CAN 版电机与线环照片',g['board_assets'][3]['url']);a=link(a,692,'CAN 接口照片',g['board_assets'][2]['url']);link(a,692,'参考商品页，非实发证明','https://item.taobao.com/item.htm?id=729403520934')
end('仅在实测后换算开度。编码器每计数约对应 4.60 微米理论开度，不能据此宣称机械精度。量化指尖力需独立测力与标定。')
assert i==8
c.save()
print('created',dest.name,i,dest.stat().st_size)
