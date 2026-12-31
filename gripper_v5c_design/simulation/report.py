"""Regenerate the Chinese engineering brief from the checked CSVs. Vector charts in ReportLab."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
from pathlib import Path
import json,csv,math,re
import numpy as np
from reportlab.pdfgen import canvas
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfbase import pdfmetrics as pm
from reportlab.lib.colors import HexColor
from make_models import RESULTS as d,ROOT as root
for n,f in [('cn','msyh.ttc'),('b','msyhbd.ttc'),('code','consolab.ttf')]:
    pm.registerFont(TTFont(n,'C:/Windows/Fonts/'+f,subfontIndex=0))
def data(n):return list(csv.DictReader((d/(n+'.csv')).open(encoding='utf-8-sig')))
def j(n):return json.loads((d/(n+'.json')).read_text('utf8'))
def wave(n):return np.loadtxt(d/'traces'/(n+'.csv'),delimiter=',',skiprows=1).T
s={r['case']:r for n in ['link','phase','buck']for r in data(n)}
def num(n,k,z=3):return f'{float(s[n][k]):.{z}f}'
aux=j('electronics');sense=aux['sense'];net=j('network')
assert len(j('cases'))==52 and all(x['passed']=='True'for x in data('numeric_checks')) and len(data('numeric_checks'))==105
W,H=1100,770
dest=root/'28D-zRed-仿真报告.pdf'
c=canvas.Canvas(str(dest),pagesize=(W,H),pageCompression=1)
c.setTitle('Dummy V2 | zRed 腕部与 SERVO28D CAN 驱动板仿真');c.setAuthor('Dummy V2 / B-CAN')
bg='#FFFFFF';ink='#162933';sub='#435C67';teal='#006D64';red='#AC3C27';line='#CEDAD9';blue='#135988';gray='#83979D';amber='#9B550D'
i=0
def col(a):return HexColor(a)
def tx(x,y,t,size=15,cl=ink,font='cn',limit=None,align='l'):
    t=str(t)
    w=pm.stringWidth(t,font,size)
    if limit and w>limit: size*=limit/w;w=limit
    if size<11.8 and font!='code': raise ValueError((i,'font too small',size,t))
    if align=='r':x-=w
    if align=='c':x-=w/2
    assert 0<=x and x+w<W+1 and 8<y<H-4,(i,t,x,y,w)
    c.setFillColor(col(cl));c.setFont(font,size);c.drawString(x,H-y,t)
    return w
def ln(x,y,a,b,color=line,width=.8,dash=False):
    c.setStrokeColor(col(color));c.setLineWidth(width)
    if dash:c.setDash(4,4)
    c.line(x,H-y,a,H-b);c.setDash()
def heading(title,subtitle,tag):
    global i
    i+=1;c.bookmarkPage(f'p{i}');c.addOutlineEntry(title,f'p{i}')
    tx(47,34,'DUMMY  /  V2      +      SERVO28D CAN',14,red,'code')
    tx(1053,34,f'{tag}     /     {i:02}',14,sub,'code',align='r')
    tx(44,87,title,32,ink,'b',999)
    tx(47,125,subtitle,16,sub,limit=1003)
    ln(46,146,1054,146)
def end(note):
    ln(46,716,1054,716)
    tx(47,744,note,13.3,sub,limit=998);c.showPage()
def para(x,y,lines,width=985,size=15,space=25,cl=sub):
    for n,t in enumerate(lines):tx(x,y+n*space,t,size,cl,limit=width)
def table(x,y,widths,head,rows,h=40,highlight=None,sz=15.2):
    offsets=[x+sum(widths[:k])for k in range(len(widths))]
    for k,t in enumerate(head):tx(offsets[k]+3,y,t,14,sub,'b',widths[k]-12)
    ln(x,y+13,x+sum(widths),y+13,gray)
    for l,row in enumerate(rows):
        assert len(row)==len(head)
        for k,v in enumerate(row):
            clr=(highlight or {}).get((l,k),ink)
            tx(offsets[k]+3,y+1+(l+1)*h,v,sz,clr,'b'if k==0 or clr!=ink else 'cn',widths[k]-10)
        ln(x,y+14+(l+1)*h,x+sum(widths),y+14+(l+1)*h)
def stats(rows,y=204):
    w=1006/len(rows)
    for n,(big,t,cl)in enumerate(rows):
        x=47+n*w
        if n:ln(x-19,y-23,x-19,y+38)
        tx(x,y,big,28,cl,'b',w-31);tx(x,y+32,t,14.3,sub,limit=w-29)
def chart(x,y,w,h,curves,xlim,ylim,xt,yt,xlab,ylab,refs=()):
    l=x+57;r=x+w-16;u=y+27;b=y+h-40
    X=lambda v:l+(v-xlim[0])*(r-l)/(xlim[1]-xlim[0])
    Y=lambda v:b-(v-ylim[0])*(b-u)/(ylim[1]-ylim[0])
    tx(x,y+8,ylab,13.5,sub,'b')
    tx(r,b+37,xlab,13,sub,align='r')
    for yv in yt:
        ln(l,Y(yv),r,Y(yv),line,.55)
        tx(l-9,Y(yv)+4,f'{yv:g}',12.4,sub,align='r')
    for xv in xt:
        ln(X(xv),u,X(xv),b,'#DFE6E6',.55)
        tx(X(xv),b+17,f'{xv:g}',12.4,sub,align='c')
    for v,cl in refs:ln(l,Y(v),r,Y(v),cl,1,True)
    ln(l,b,r,b,gray);ln(l,b,l,u,gray)
    keys=x+w-10
    for xs,ys,color,label in reversed(curves):
        ww=pm.stringWidth(label,'cn',13)
        tx(keys,y+8,label,13,color,align='r')
        ln(keys-ww-25,y+3,keys-ww-5,y+3,color,2.4);keys-=ww+46
        assert keys>x+5,(i,label)
        xs=np.asarray(xs);ys=np.asarray(ys)
        mask=(xs>=xlim[0]-1e-9)&(xs<=xlim[1]+1e-9)
        assert mask.any()and min(ys[mask])>=ylim[0]-.001 and max(ys[mask])<=ylim[1]+.001,(i,label,min(ys[mask]),max(ys[mask]),ylim)
        path=c.beginPath()
        for j0,(a1,a2) in enumerate(zip(xs[mask],ys[mask])):
            if j0==0:path.moveTo(X(a1),H-Y(a2))
            else:path.lineTo(X(a1),H-Y(a2))
        c.setLineWidth(1.75);c.setStrokeColor(col(color));c.drawPath(path)
def link(x,y,title,url,w=455):
    ww=tx(x,y,title,14,teal,'b',limit=w)
    c.linkURL(url,(x,H-y-4,x+ww,H-y+15),relative=0,thickness=0)
heading('单板 CAN 方案保留，J6 直接供电待实测','Dummy V2 的 zRed 版腕部，接一块 MKS SERVO28D CAN。结论适用于 B 版细指夹爪。','REVIEW')
stats([('52 组','PLECS 原生电路工况',teal),('105 项','数值复核均通过',teal),('3.30 A','共享线束压力工况',red),('5 次','144 组动作仿真中的超时',red)])
tx(47,302,'决定装机前，先看四个结果',21,ink,'b')
table(46,343,[168,369,470],['检查项','本次结果','对设计的影响'],[
 ('接口与通信','P2 对应电源正、CAN_L/H 和地','使用专用转接线，保留单板。控制由 REF 直接发给 28D。'),
 ('共享供电','重负载示例下首段达到 3.301 A','高于原说明的 3 A 设计值。实机余量未知，暂不直供。'),
 ('回灌与检测','设定回灌时，J1 最高 23.71 V，板内达 26.03 V','只看电源表或慢速回包会遗漏板内瞬态。'),
 ('全行程夹取','65 mm 合到 1 mm，慢速夹取触发 14 秒超时','分段并重新确认的方案在离线测试通过，未写入实体控制器。')
],56,{(1,1):red,(3,1):red},15.3)
tx(47,626,'推荐接法',19,teal,'b')
para(47,658,['P2 接 CAN。若同一受控电源的电压、总功率和瞬态都合格，但原臂线束余量不足，可另引有保护的正负线对到 J1。','两种取电路径只能选一种。电源本身超范围时，单独引线也无效。K230 保持原供电。'],998,15.7,27)
end('本报告为离线仿真，没有接触串口、发送 CAN 帧、烧录固件或执行实机动作。数值复核通过仅说明模型内部一致。')
heading('接线先认准 J6 的右侧 P2','用户指定 zRed 版。核对依据为署名 zRed 的 v1.3 指南第 4、5 页及 Motor-35 原板焊盘。','INTERFACE')
tx(47,187,'原板与成品驱动的对应关系',20,ink,'b')
table(46,228,[215,203,229,360],['P2 焊盘','线名','28D 接口','用途与限制'],[
 ('1、2','VCC_IN','J1.1   V+','正极经保护分支，取电待验。'),
 ('3','CAN_L','J3.1   CANL','控制与反馈共用双绞线。'),
 ('4','CAN_H','J3.2   CANH','注意 REF 首段图上的方向差异。'),
 ('5、6','PGND','J1.2   GND','动力回路与正极选同一供电路径。')
],45,{(0,3):red})
tx(47,472,'用实板确认方向',19,teal,'b')
para(47,507,['有拨码开关的元件面朝自己，P1 朝上、S1 在下，右侧 P2 从上向下依次是 1 至 6。左边靠按键的是调试口 P3。','断电、隔离 USB 回供并确认放电后，核对两端正负和信号。若 3、4 对电源负极直通，则是另一种针序，停用本表。','J2 只接两相绕组。J1.3 至 6、J3.3 至 5 在此方案中均留空。禁止把六芯线直接插进 J1。'],997,15.2,26)
tx(47,618,'为什么不能混用两套资料',19,ink,'b')
para(47,649,['Motor-35 的两套 Gerber 与原 PCB 的 79 段 CAN 走线全部吻合。随附的焊盘更改版把 CAN 移到 5、6，3、4 改为地。','原作者说明每极双 26 AWG 设计最大 3 A。购买表另列 22 AWG，标准配套端子仅支持 26 至 32 AWG，需确认实物压接。'],1000,15.1,27)
end('单独引动力时，P2 的 1、2、5、6 均绝缘，J1.2 接同源回路地，复核 CAN 共模与地电位差。J3.5 为 5 V，绝对禁止接母线。')
heading('首段承载六轴和夹爪的合计电流','20 组供电工况。用等效阻抗表征原臂共用路径，将其余关节集中为等效负载。具体电源设定和分段电阻未实测。','INPUT')
table(45,191,[251,138,150,152,316],['工况','J1 最低 / V','J1 最高 / V','臂首段峰值 / A','判断'],[
 (tag,num(k,'J1_min_V'),num(k,'J1_max_V'),num(k,'arm_trunk_peak_A'),note) for k,tag,note in [
 ('step_12','12 V 负载阶跃','低于 12 V 工作下限'),
 ('step_18','18 V 中间工况','在范围内，未核实全臂兼容性'),
 ('step_24','24 V 负载阶跃','本次阶跃在范围内'),
 ('upper_tolerance','24 V 上浮 5%','高于 24 V 工作上限'),
 ('shared_heavy','24 V 共用线束重载','高于原设计 3 A'),
 ('dedicated_pair','同源独立动力线，同样重载','电源总峰值仍为 3.301 A')]],37,{(0,4):red,(3,4):red,(4,4):red},15.1)
tx(46,478,'启动尖峰对电源爬升速度很敏感',19,ink,'b')
rr=aux['ramp']['at24']
chart(45,516,466,178,[([r['rise_ms'] for r in rr],[r['peak_A']for r in rr],blue,'启动峰值')],(0,5),(0,38),[0,1,2,3,4,5],[0,10,20,30],'爬升时间 / ms','A')
para(544,526,['24 V 理想阶跃、输入电容完全放电时，模型峰值 36.18 A。','加入 1 ms 和 5 ms 线性爬升，分别降到 2.69 A 和 0.54 A。','前者来自 PLECS，爬升扫描用独立 RLC 方程计算。','此处不含电源限流、保险丝热模型和其他关节同时上电。','不可用该尖峰直接选保险。实机要测冷启动的幅值和时长。'],503,14.8,31)
end('基础工况设共用 0.22 Ω、末段 0.18 Ω、线感 2 µH。轴负载由 1.4 A 升至 2.2 A，VM 负载由 0.09 A 升至 0.42 A，重载时轴电流升至 2.88 A。')
heading('J1 插头电压正常，板内仍可能出现尖峰','在 VM 侧人为注入 0.5 A、持续 0.6 ms 的回灌电流。此处用于检验电路反应，未把该幅值当作真实夹爪的制动能量。','REGENERATION')
t,ib,ii,j1,vm,pa=wave('regen_small')
chart(47,176,1006,273,[(t*1000,j1,blue,'输入 J1'),(t*1000,vm,red,'二极管后 VM'),(t*1000,pa*16.4,teal,'PA3 折算')],(1.5,6),(23.1,26.35),[1.5,2,2.6,3,4,5,6],[23.5,24,24.5,25,25.5,26],'时间 / ms','电压 / V')
stats([('23.71 V','J1 峰值',blue),('26.03 V','板内 VM 峰值',red),('23.98 V','回灌结束时 PA3 折算',teal),('1.033 ms','分压滤波时间常数',ink)],497)
para(47,583,['D1 串在正极，反向时把板内储能与上游隔开。R21、R22 与 C40、C41 让采样滞后，0.1 ms 电压矩形脉冲仅能建立约 9.2%。','增大回灌到 1 A、持续 1 ms 后，模型 VM 峰值为 30.84 V，简化 TVS 吸收约 9.41 mJ。不能把 SMF26A 当作 24 V 钳位器。','对比参照绕组 4 mH、0.6 A 的磁场能量约 0.72 mJ，主图假设回灌约 7.4 mJ。实际回灌还受速度、惯量、负载和驱动策略影响。','J1 工作范围与板内器件耐压需分别核对。测量点至少覆盖 J1 和 VM，不能只看 0x38 的低速回读。'],999,15.2,28)
end('VM 名义电容 111.9 µF、ESR 假设 60 mΩ。D1 用 0.32 V 加 70 mΩ，D2 用 28.9 V 加 2.78 Ω 分段模型。未做浪涌标准试验。')
heading('相电流与 5 V 纹波分别校核','17 组单相 H 桥与 15 组同步降压仿真。两者均用固定占空比检验功率级，不能据此判断原厂闭环动态。','POWER STAGES')
tx(47,189,'A 相绕组电流',19,ink,'b')
tx(565,189,'5 V 负载从 250 mA 升到 450 mA',19,ink,'b')
t,dc,coil,sh,br=wave('phase_18')
chart(44,220,482,213,[((t-t[-1])*1e6,coil*1000,blue,'20 kHz')],(-200,0),(577,622),[-200,-150,-100,-50,0],[580,590,600,610,620],'相对结束时间 / µs','mA')
t1,_,_,v=wave('rail_step');t2,_,_,v2=wave('rail_step_C_half')
chart(559,220,493,213,[(t1*1e6,v,teal,'67.6 µF'),(t2*1e6,v2,red,'33.8 µF')],(12,50),(5.00,5.17),[12,20,30,40,50],[5,5.05,5.1,5.15],'时间 / µs','V')
para(47,470,['VM 取 17.3 V，参考绕组 5.6 Ω、4 mH。均值 0.600 A，','峰峰纹波 34.36 mA。电感减少 20% 后为 42.95 mA。','同一占空比下，热态电阻示例降到 0.497 A，低阻示例','升到 0.747 A。固定占空比无法保证恒电流。','R9 在特定低侧回路，本例正向导通可测时间约 80%。','应核对电流采样时刻、符号和消隐时间。'],475,15,29)
para(565,470,['MD8942 在 1.1 MHz、17.3 V 输入和 250 mA 下，','标称输出约 5.153 V，稳态纹波约 3.36 mV 峰峰值。','固定占空比保持 20 µs 后，67.6 µF 情形降至 5.095 V，','减半电容时降至 5.048 V。内部调节器未纳入此结果。','3.3 V 线性稳压器按 100 mA 负载估算耗散 0.185 W。','还需测量 5 V、3.3 V 的启动、低负载纹波及温升。'],478,15,29)
end('桥臂以 30 mΩ、120 ns 死区和理想体二极管近似。降压级取电感 10 µH、DCR 0.10 Ω、输出 ESR 10 mΩ。不含开关寄生、磁饱和、PFM 和芯片限流。')
heading('采样分辨率与准确度分开验收','按原理图 R9/R18 为 50 mΩ，差分电阻比 6.65，基准 1.65 V。ADC 假设为 3.3 V 参考、12 位单端。','FEEDBACK')
stats([('332.5 mV/A','理想差分电流增益',blue),('2.42 mA','电流每码理论步距',blue),('13.21 mV','VM 折算每码步距',blue),('4.60 µm','开度每码理论步距',teal)])
tx(47,296,'0.6 A 时的误差敏感性',20,ink,'b')
table(46,335,[186,144,150],['模拟校准方式','中位数 / mA','95 分位 / mA'],
 [(t,f"{z['abs_median_mA']:.2f}",f"{z['abs_P95_mA']:.2f}")for t,z in zip(['未校准','仅校零','理想两点校准'],sense['case_600mA'])],43,{(0,2):red,(2,2):teal})
para(46,522,['60,000 组独立均匀扰动，固定随机种子。电阻与分流器','取 ±1%，电源参考 ±2%，偏置假设 ±2 mV，运放失调','取 ±3.5 mV。静态校准未建模温漂、噪声和带宽误差。','这些分布用于灵敏度筛查，不能解释成实物良率。'],475,14.8,26)
tx(564,296,'单独验证参考电流环',20,ink,'b')
para(564,335,['另建双相平均 RL 模型，参考 PI 在 20 kHz 采样，','加入一拍延迟，并扫描电压、电阻、电感和采样偏差。','未实现 Makerbase 闭源控制算法。'],479,15.2,28)
para(564,457,['基准零偏时，静止电流首达 90% 用时 0.35 ms。','当两通道各加 80 mA 偏差，静止基准稳态约 0.526 A。','243 组中，20 组从未达到目标的 90%，27 组的稳态','幅值不足 90%。失败工况保存在 pi_unreached.csv 等表。'],478,14.9,27)
tx(564,603,'0x38 的电流定义必须与仪器比对',17,red,'b',475)
tx(47,672,'14 位编码器配合双齿条的 6 mm 节圆半径，单圈开度变化约 75.40 mm。38 计数的位置容差约 0.175 mm，另有回差与软垫压缩。',15,ink,'cn',998)
end('额定值与理想换算不构成夹持力精度承诺。控制板的 I_ACT 仍待确认，不能把它直接当作直流输入电流或指尖力。')
heading('全行程慢速夹取会触发超时','用现有 B-CAN 控制状态机和有限速度电机模型闭环测试。仿真接收即时应答，机械接触、背隙和厂商内部轨迹仍需实测。','MOTION')
tx(46,185,'从 65 mm 到 1 mm，保留原来 14 秒超时',20,ink,'b')
def bar(label,y,start,value,color,caption):
    tx(47,y,label,15,ink,'b',155)
    x=214+start*40
    ln(x,y-5,x+value*40,y-5,color,12)
    tx(x+value*40+12,y,caption,14.3,color,'b',1050-(x+value*40+12))
for t0 in (0,4,8,12,14,16):
    x=214+40*t0
    ln(x,215,x,388,red if t0==14 else line,1,t0==14)
    tx(x,408,f'{t0} s',12.4,red if t0==14 else sub,align='c')
bar('普通位置移动',250,0,7.64,blue,'7.64 s')
bar('一次慢速夹取',304,0,14.005,red,'14.005 s 超时，开度 2.62 mm')
bar('重新确认后分段',360,0,7.76,teal,'')
ln(214+40*8.26,355,214+40*15.78,355,teal,12)
tx(214+40*15.78+10,360,'7.76 + 0.50 + 7.52 s',14,teal,'b')
tx(214+40*8.01,382,'独立确认',12.2,teal,'cn',align='c')
tx(47,466,'为什么要在中间重新确认',19,ink,'b')
para(47,503,['控制器每 5 ms 调度。夹取分为 240 计数的小段，末段降至 64 计数，每段检查到位后才推进。手册 acc = 2 对应约 12.7 ms 增加 1 rpm。','测试 144 组行程和调度组合，其中 5 组发生超时。若假设电机瞬间达到指令速度，可能错误地预测全行程能够成功。','另做 48 组独立分段测试。先到 33 mm，再检查静止、反馈、接触及授权。第一段遇到接触、过流、断线、堵转或未获确认时都不继续。','仿真用 0.5 s 表示独立确认等待。两次操作分别计时，总时间更长。没有自动重发指令，没有放宽单次超时或增加电机速度。'],993,15,32)
tx(47,674,'装机建议先把空载开度设在工件宽度附近，缩短带接触检测的夹取距离。不要依靠延长超时来掩盖运动异常。',16,red,'b',995)
end('原始控制器只在 PC 内存里运行。分段是单独模拟的操作流程，未写入 REF 或 28D。零件尺寸、实际传动比和方向需七点实测标定。')
heading('CAN 带宽有余量，断线保护要靠本地验证','REF 定时器为 200 Hz，CAN1 为 1 Mbit/s，采样点 66.7%。总线负载估算包含位填充上界、帧尾和帧间隔。','CAN & FAULTS')
stats([('32.4%','六轴每拍各一问一答',blue),('35.9%','加六类夹爪轮询',teal),('37.8%','全部按 8 字节估算',teal),('22 ms','控制器单请求应答期限',ink)])
tx(47,295,'故障注入，5 ms 调度',20,ink,'b')
table(46,336,[230,152,168],['故障条件','报错 / ms','失能应答 / ms'],[
 ('过流、供电越界或堵转','5 至 30','15 至 40'),
 ('0x38 全部应答丢失','30 至 55','35 至 60'),
 ('主机停止续约','130 至 150','135 至 155'),
 ('CAN 持续断开','5','无法收到'),
 ('仅 5 ms 的过压回读','6 次中识别 1 次','其余均漏检')],42,{(3,2):red,(4,2):red},14.3)
tx(630,295,'终端位置比数量更重要',18,ink,'b',409)
para(630,335,['检查 REF 的 R24 是否装配、J6 的 S1 第四位和','28D 的 SW1。总线两端分别保留 120 Ω。若 28D','成为新末端，只迁移原来的腕端终端。','67 组差分线模型包含漏装、多装、线长及电容变化。','标准端接在参考采样点的差分高电平约 1.98 V。','无端接时，释放后采样仍可达 2.03 V。','未计收发器传播延时、地偏移、干扰和仲裁重传。'],420,14.5,29)
para(47,621,['共 60 组故障或接触场景。表中失能是模拟驱动回应的时间，不能当作机械停稳时间。断网后无法依靠上位机发送失能。','需独立测试 28D 的 0x98 心跳停机、受控切电及防坠。先隔离配置 1 Mbit/s 与 0x3F0，核对组号 0x3F1，避免默认 ID 0x001 冲突。','REF 当前关闭自动重传。总线占用估算不包含错误帧、其他负载和排队，不承诺故障时延。'],1001,14.4,28)
end('通信仿真不替代示波器眼图。采用 2.15 m 参考链、120 Ω、5 ns/m，主从收发器以简化差分模型表示。现机未插入新节点。')
heading('供电选择还要看线束分流和热条件','以 0.6 A 电流矢量静止保持、六轴等效 2.2 A 为例。下表将绕组发热与尾板耗散分开，未把 0.6 A 当作实际母线负载。','POWER & HEAT')
def row(x):
    return [str(x['V_supply_V'])+' V','基准'if x['case']=='room'else '高损耗',f"{x['V_J1_V']:.3f}",f"{x['DC_in_A']:.3f}",f"{x['coil_W']:.3f}",f"{x['board_eq_W']:.3f}"]
table(46,192,[121,134,180,211,170,190],['电源','假设','输入 J1 / V','夹爪直流输入 / A','绕组损耗 / W','板上等效耗散 / W'],[row(k)for k in aux['electrothermal']],37,{(0,2):red,(1,2):red,(4,3):teal,(5,3):teal})
tx(47,475,'密闭尾盖下的热敏感性',19,ink,'b')
para(47,510,['24 V 基准耗散约 0.71 W，高损耗示例约 1.14 W。','以整体热阻 25、45、70 K/W，热时间常数 180 s 扫描，','高损耗示例的 300 秒温升约为 23、42、65 K。','此处为板级等效温升，缺少真实散热路径、电机传热、','环境温度及封装参数，不能据此判定结温合格。'],479,14.8,28)
tx(568,475,'双针并联不一定均流',19,ink,'b')
para(568,510,['首段若流过 3.30 A，两针均分时为每针 1.65 A。','假设并联路径电阻为 2 比 1，其中一路将承载 2.20 A。','若另一路接触不良，单针可能承担几乎全部电流。','实物应核对插针、胶壳、端子与导线压接匹配，并检查','关节活动后两路电流与接头温升。'],474,14.8,28)
tx(47,683,'不建议仅凭“24 V / 6 A”电源铭牌及双针结构给整臂新增负载。若实装不是 BOM 线束，按真实料号重新核算。',15.5,red,'b',995)
end('基准 / 高损耗假设分别为 5.6 / 6.72 Ω 绕组、30 / 60 mΩ 开关、95 / 145 mA 辅助负载、85% / 78% 降压效率。温升须以实机热测为准。')
heading('装机前还需要哪些证据','电源、线束和 28D 均未做实物验收。所有虚拟测试都与机械臂隔离，未连接串口，也未修改任何电机参数。','NEXT CHECKS')
for n,title,ls in [
 ('01','确认板型和端子',['先支撑并卸载机械臂，切断供电与 USB 回供，确认放电。按右侧 P2 定位并核对正负、H/L 及端接。','确认电源标称值、实装插座及压接件料号、线规与源端保护。勿仅按丝印或导线颜色判断。']),
 ('02','确认真实母线余量',['由具备条件的人员用差分探头和电流探头，记录冷启动、正常动作、保持、减速时的 J1 与 VM 峰谷。','先独立台架，再按条件联机。首段和夹爪支路分别测量峰值、持续时间、分流和温升。不得带电插拔。']),
 ('03','校准采样和动作',['核实所购电机电流、相阻、相感及驱动固件。校零后用独立仪器比对 0x38、相电流及入口电流。','完成七点开度和真实夹持力测试。先小行程，确认急停、断网、掉电与重启行为，避免夹持物坠落。'])]:
    y0={'01':190,'02':305,'03':420}[n]
    tx(46,y0,n,18,red,'code');tx(104,y0,title,19,ink,'b')
    para(104,y0+31,ls,940,14.8,25)
ln(47,517,1054,517)
tx(47,552,'可点击的元件与协议资料',18,ink,'b')
for row0,(t0,u0,t1,u1)in enumerate([
 ('Makerbase / 28D CAN V1.0_002 原理图','https://github.com/makerbase-motor/MKS-SERVO42D-57D/blob/master/Hardware/MKS%20SERVO28D_CAN%20V1.0_002%20Schematic.pdf','Makerbase / CAN 手册 1.0.9，第 40、50、79、96 和 115 页','https://github.com/makerbase-motor/MKS-SERVO42D-57D/blob/master/User%20Manual/V1.0.9/MKS%20SERVO42%2657D_CAN%20User%20Manual%20V1.0.9_20261112.pdf'),
 ('原驱动作者 / 供电设计说明','https://www.bilibili.com/video/BV1934y1w7XW/','StepperOnline / 参考绕组 11HS12-0674S，非实购确认','https://www.omc-stepperonline.com/nema-11-bipolar-1-8deg-7ncm-9-91oz-in-0-67a-3-8v-28x28x31mm-4-wires-11hs12-0674s'),
 ('MD8942 / 5 V 电源级','https://atta.szlcsc.com/upload/public/pdf/source/20210111/C2684786_C5A17F3684CFA3101E999F532F59A797.pdf','NXP / TJA1051 系列收发器','https://www.nxp.com/docs/en/data-sheet/TJA1051.pdf'),
 ('Gainsil / GS8632 运算放大器','https://en.gainsil.com/images/product/19_2.pdf','Diotec / SMF26A 参考钳位参数','https://diotec.com/en/product/SMF26A.html')]):
    link(47,585+30*row0,t0,u0);link(536,585+30*row0,t1,u1,505)
end('复核文件位于 simulation 目录。交互波形包含 52 组原生 PLECS 输出，results/cases.json 记录变量、通道、时间步长、采样与终值。')
c.save();print('PDF',dest.name,i,dest.stat().st_size)
