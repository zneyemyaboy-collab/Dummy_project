"""Generate the zRed v1.3-specific harness. No communication or firmware changes.
The alternate 35-board layout is an exclusion case, never a second cable to fit blindly.
"""
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
from functools import lru_cache
import csv,json,hashlib
R=Path(__file__).resolve().parents[1]
O=R/'output'
out=O/'接口'
def check():
    j=json.loads((R/'reports/zRed-J6.json').read_text('utf8'))
    b=j['pcb']['Motor-35']
    expected=['VCC_IN','VCC_IN','CAN_L','CAN_H','PGND','PGND']
    assert b['source']['pin_order']['P2']==b['source']['pin_order']['P1']==expected
    assert b['changed']['pin_order']['P2']==['VCC_IN','VCC_IN','PGND','PGND','CAN_L','CAN_H']
    assert j['power_release'] is False
    for f,d in j['references'].items():
        assert hashlib.sha256((R.parent/f).read_bytes()).hexdigest()==d,f
    q=json.loads((R/'reports/Motor35-P2.json').read_text('utf8'))
    assert b['source']['pcb_sha256']==q['sha256']
    assert hashlib.sha256((R.parent/q['source']).read_bytes()).hexdigest()==q['sha256']
    assert [x['net']for x in q['source_pads']if x['ref']=='P2']==expected
    assert len([1 for x in j['gerber']if x['board']=='Motor-35' and sum(s['direct_matches'] for s in x['can_segments']['source'].values())==79])==2
    return b['source']['pads']
def table():
    rows=[
        ['适用版本与起点','焊盘号','信号','28D 接口','针号','状态','说明'],
        ['zRed v1.3 · J6 P2','1、2','VCC_IN','J1','1','待验，禁止先上电','两个正极为同一母线。确认实板、容量、电压及支路保护后，用适配的汇接件接 V+。独立引线方案下两针均不接。'],
        ['zRed v1.3 · J6 P2','3','CAN_L','J3','1','须核实','与 4 双绞。断电核对 U5.6 及 S1.5 同网。'],
        ['zRed v1.3 · J6 P2','4','CAN_H','J3','2','须核实','与 3 双绞。断电核对 U5.7 及 R12.1 同网。'],
        ['zRed v1.3 · J6 P2','5、6','PGND','J1','2','与正极同选','同一动力回路的两根地。若另引动力，改由同一受控分支负线接 J1.2，此处两脚绝缘，避免重复回路。'],
        ['28D','—','COM、EN、STP、DIR','J1','3、4、5、6','留空','按 CAN 控制方案绝缘留空。禁用原六芯线直插。'],
        ['28D','—','IN1','J3','3','留空','未接外部限位开关。'],
        ['28D','—','GND','J3','4','参考地','本方案经 J1.2 与臂共参考地，J3.4 不另做动力回路。另引线时复核共模与回流。'],
        ['28D','—','5V','J3','5','禁止接母线','不得接 12/24 V、K230 或电机相线。'],
        ['电机','A+、A-、B+、B-','两相绕组','J2','1、2、3、4','独立','按电机资料确认相序。'],
        ['28D','SW1','120 Ω','CAN','物理末端','按拓扑','复核 REF 端、J6 S1 第四位及 28D SW1。整条总线仅两端各保留一个 120 Ω。'],
        ['排除项','—','焊盘更改版','—','—','此表不适用','若 3、4 对电源负极直通或 5、6 为 CAN，停止。对照新版图纸逐点查线。']]
    with (out/'B-CAN-线束表.csv').open('w',encoding='utf-8-sig',newline='') as f:csv.writer(f).writerows(rows)
def plate(pads):
    w,h=2210,1480
    bg='#F5F6F6';ink='#141F29';mute='#465B66';line='#C2CCD0';red='#AE3235'
    blue='#1B5E97';gold='#925514';blk='#36434C';green='#006860'
    im=Image.new('RGB',(w,h),bg);d=ImageDraw.Draw(im)
    @lru_cache(None)
    def font(sz,bold):
        return ImageFont.truetype('C:/Windows/Fonts/'+('msyhbd.ttc'if bold else'msyh.ttc'),sz)
    def text(x,y,s,sz=30,c=ink,b=False,a='lm',mw=None):
        ff=font(sz,b);bb=d.textbbox((x,y),s,font=ff,anchor=a)
        assert bb[0]>=0 and bb[2]<w and bb[1]>=0 and bb[3]<h and (mw is None or bb[2]-bb[0]<=mw),(s,bb,mw)
        d.text((x,y),s,c,font=ff,anchor=a)
    def rule(x,y,xx,yy,c=line,l=2):d.line((x,y,xx,yy),c,l)
    def pin(x,y,c,r):
        d.ellipse((x-r,y-r,x+r,y+r),fill=c)
    text(78,54,'DUMMY    /    V2       +       B-CAN',26,red,True)
    text(2133,54,'J6     /     zRed    v1.3',27,mute,True,'rm')
    text(75,134,'J6 备用口接夹爪    /    zRed 版',57,ink,True)
    text(78,218,'P2 与 P1 共用母线。REF 通过 CAN1 收发命令与反馈，夹爪的闭环控制由一块 SERVO28D CAN 完成。',31,mute,mw=2050)
    rule(78,273,2132,273)
    text(81,338,'先找对右侧 P2',39,ink,True)
    text(81,397,'看有拨码开关的元件面，P1 朝上。',28,mute)
    # Map original Altium pad centres to a component-side locator. No mirroring.
    def xy(key):
        x,y=pads[key]['xy'];return round(167+0.00442*x),round(985-0.00442*y)
    d.rounded_rectangle((100,461,683,1091),radius=66,fill='#E6EEED',outline='#78918F',width=4)
    for x in (158,624):
        for y in (512,1037):
            d.ellipse((x-21,y-21,x+21,y+21),fill=bg,outline='#9BADAD',width=5)
    for ref,c in [('P1',mute),('P3',mute),('P2',green)]:
        pts=[xy(f'{ref}.{i}') for i in range(1,7)]
        padx,pady=(29,45)if ref=='P1'else(47,29)
        xs,ys=zip(*pts)
        d.rounded_rectangle((min(xs)-padx,min(ys)-pady,max(xs)+padx,max(ys)+pady),8,fill='white',outline=c,width=4)
        for idx,(x,y) in enumerate(pts,1):
            co=([red,red,blue,gold,blk,blk][idx-1] if ref=='P2' else '#8B9D9E')
            pin(x,y,co,10 if ref=='P2'else 7)
            if ref=='P2':text(x+25,y,str(idx),18,co,True,'mm')
    text(385,589,'P1   上游',27,ink,True,'mm')
    text(224,660,'P3',30,mute,True)
    text(225,704,'调试口',25,mute)
    text(225,750,'勿接',26,red,True)
    text(545,667,'P2',36,green,True,'rm')
    text(546,719,'接夹爪',27,green,True,'rm')
    text(548,772,'往下数 1 至 6',23,mute,False,'rm')
    text(393,862,'Motor-35   /   J6',31,ink,True,'mm')
    d.rounded_rectangle((338,945,489,1052),9,fill='#D4DFDF',outline=mute,width=3)
    for i in range(4):rule(361,963+i*23,465,963+i*23,mute,5)
    text(312,995,'S1',27,ink,True,'rm')
    text(398,1150,'焊盘定位示意    ·    勿按插头正面左右照抄',24,mute,False,'mm')
    text(820,338,'P2 分接到 28D 的两个接口',39,ink,True)
    text(820,410,'J6 焊盘',28,mute,True);text(1080,410,'网络',28,mute,True)
    text(1578,410,'28D 焊盘',28,mute,True);text(1850,410,'用途',28,mute,True)
    for y,n,net,port,lab,c in [(512,'1、2','VCC_IN','J1.1   V+','正极经保护',red),
                               (646,'3','CAN_L','J3.1   L','通信双绞线',blue),
                               (780,'4','CAN_H','J3.2   H','通信双绞线',gold),
                               (914,'5、6','PGND','J1.2   GND','电源回路',blk)]:
        rule(820,y-66,2132,y-66)
        text(824,y,n,39,c,True);text(1080,y,net,38,c,True)
        rule(1335,y,1500,y,c,5);d.polygon([(1489,y-11),(1510,y),(1489,y+11)],fill=c)
        text(1578,y,port,37,c,True);text(1850,y,lab,32,c,True)
    rule(820,982,2132,982)
    text(820,1039,'J2 接电机绕组。J1.3 至 6 和 J3.3 至 5 在本方案中均留空。',29,ink,mw=1310)
    text(820,1100,'禁止六芯直插。J3.5 是 5 V，严禁接主电源。',32,red,True,mw=1310)
    text(820,1155,'若中间两针接电源地，属于另一种线序，立即停用本图。',28,mute,mw=1310)
    rule(78,1211,2132,1211)
    text(79,1271,'取电待实测    /    断电核对针序与极性，确认输入电压、整臂余量和端子载流后再接电。',34,red,True,mw=2050)
    text(80,1346,'28D 暂按 12 至 24 V 核对。若仅线束承载不足，动力正负线一起改从同一受控电源的保护支路引出。',29,ink,mw=2050)
    text(80,1410,'改走支路时悬空并绝缘 P2 的 1、2、5、6，仅接 CAN 双绞线并复核共地。切勿把两个取电点并联。',28,mute,mw=2050)
    im.save(O/'B-CAN-线束.png',compress_level=5)
    im.resize((1140,763),Image.Resampling.LANCZOS).save(R/'work/B-CAN-线束.jpg',quality=92)
def build():
    out.mkdir(exist_ok=True,parents=True)
    p=check();plate(p);table()
if __name__=='__main__':build()
