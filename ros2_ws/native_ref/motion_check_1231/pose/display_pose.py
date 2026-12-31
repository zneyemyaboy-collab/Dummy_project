"""REF 六轴读数显示。界面只接收角度快照，不持有设备或操作接口。"""
from __future__ import annotations

from collections import deque
from datetime import datetime
from functools import lru_cache
import json
import math
import os
from pathlib import Path
import threading
import time
from PIL import Image, ImageDraw, ImageFont

from pose_read import DURATION, HISTORY, HZ, HERE, positions

W, H = 1140, 692
INK, MUTED, BLUE = '#132736', '#476074', '#123145'
OUT, GOOD, LINE = '#AF4317', '#07665A', '#D4E0E6'
FONTS = Path(os.environ.get('WINDIR','C:/Windows'))/'Fonts'
FILES = dict(txt='msyh.ttc', strong='msyhbd.ttc', num='consola.ttf', big='consolab.ttf')
AXIS_SPAN = (2.5, 2.7, 2.7, 1.45, .35, 10.5)


@lru_cache(maxsize=28)
def font(kind, size):
    return ImageFont.truetype(str(FONTS/FILES[kind]),size)


def number(x, n=4):
    return f'{x:.{n}f}'.replace('-','−')+'°'


def gauge(a, i, left, right):
    mid=(a['low']+a['high'])/2
    radius=max(AXIS_SPAN[i],abs(a['angle']-mid)*1.12)
    def scale(value):
        return round((left+right)*.5+(value-mid)*(right-left)/(2*radius))
    return tuple(scale(a[k]) for k in ('low','high','resting','angle'))


def picture(row, *, live, detail, countdown=0):
    image=Image.new('RGB',(W,H),'#FBFCFE')
    draw=ImageDraw.Draw(image)

    def txt(x,y,string,size=17,colour=INK,kind='txt',anchor='lm'):
        f=font(kind,size)
        draw.text((x,y),string,font=f,fill=colour,anchor=anchor)

    draw.rectangle((0,0,W,109),fill=BLUE)
    draw.rectangle((36,25,40,84),fill='#55D7BE')
    txt(58,41,'六轴起始姿态',28,'#FFFFFF','strong')
    txt(58,78,'DUMMY  V2    /    REF     ·     只读',15,'#BFD4DF','strong')
    if row is None:
        txt(35,209,'当前没有有效读数',25,BLUE,'strong')
        txt(35,267,detail[:61],16,OUT)
        if len(detail)>61:
            txt(35,304,detail[61:122],16,OUT)
        txt(35,382,'未授权任何移动，窗口不会唤醒、使能或修改设备。',17,MUTED)
        txt(35,647,'按 Esc 关闭窗口。',16,MUTED)
        return image
    axes=positions(row['q'])
    n=sum(not a['inside'] for a in axes)
    when=datetime.fromisoformat(row['when'])
    label='实时读数' if live else '静态记录'
    txt(400,41,f'{label}    ·    REF 休眠    ·    电机失能',17,'#FFFFFF','strong')
    txt(400,78,when.strftime('%Y-%m-%d  %H:%M:%S')+'   '+when.strftime('%z'),16,'#BFD4DF','num')
    title=f'{n} 轴超出起始范围' if n else '六轴均在起始范围内'
    txt(W-34,42,title,22,'#FFC695' if n else '#98E6D5','strong','rm')
    txt(W-34,78,('仅核对角度，不能据此使能'),15,'#C5D9E4','txt','rm')

    txt(36,142,'关节',15,MUTED,'strong')
    for x,label in ((217,'实测角度'),(346,'Resting'),(572,'允许的起始角度'),(1102,'超出量')):
        txt(x,142,label,15,MUTED,'strong','rm')
    txt(625,142,'位置对照',15,MUTED,'strong')
    txt(925,142,'各轴独立刻度',14,MUTED,'txt','rm')
    draw.line((34,167,W-34,167),fill='#B3C5D0',width=2)
    for i,a in enumerate(axes):
        top=168+i*62
        cy=top+31
        colour=GOOD if a['inside'] else OUT
        if i%2:
            draw.rectangle((26,top+1,W-26,top+61),fill='#F2F6F9')
        txt(36,cy,a['axis'],22,INK,'big')
        txt(217,cy,number(a['angle']),21,INK,'big','rm')
        txt(346,cy,number(a['resting'],0),19,MUTED,'num','rm')
        txt(572,cy,f"{number(a['low'],2)}  ~  {number(a['high'],2)}",18,INK,'num','rm')
        low,high,rest,value=gauge(a,i,625,925)
        draw.line((625,cy,925,cy),fill='#B2C5CF',width=2)
        for edge in (625,925):
            draw.line((edge,cy-4,edge,cy+4),fill='#A7BDC8',width=1)
        draw.rectangle((low,cy-7,high,cy+7),fill='#94D8C9')
        for edge in (low,high):
            draw.line((edge,cy-7,edge,cy+7),fill=GOOD,width=1)
        draw.line((rest,cy-12,rest,cy+12),fill=BLUE,width=2)
        draw.ellipse((value-7,cy-7,value+7,cy+7),fill=colour,outline='#FFFFFF',width=2)
        if a['inside']:
            txt(1102,cy,'范围内',16,colour,'strong','rm')
        elif a['excess']<.00005:
            txt(1102,cy,'边界外',16,colour,'strong','rm')
        else:
            txt(1102,cy,number(a['excess']),21,colour,'big','rm')
        draw.line((34,top+61,W-34,top+61),fill=LINE,width=1)

    draw.rectangle((36,562,60,573),fill='#94D8C9')
    txt(70,568,'起始范围',14,MUTED)
    draw.line((171,558,171,578),fill=BLUE,width=2)
    txt(183,568,'Resting 参考值',14,MUTED)
    draw.ellipse((322,562,334,574),fill=OUT)
    txt(343,568,'超出范围',14,MUTED)
    draw.ellipse((435,562,447,574),fill=GOOD)
    txt(456,568,'范围内',14,MUTED)
    txt(W-36,568,'J2、J3 仅采用失能下垂容差，不能用于轨迹判断',14,MUTED,'txt','rm')
    draw.rectangle((0,598,W,H),fill='#E9F0F4')
    txt(36,624,detail,16,BLUE,'strong')
    txt(36,661,'请保持动力隔离和可靠支撑。读数不能证明设备已断电或机械零点正确。',15,MUTED)
    if live:
        txt(W-36,661,f'{countdown} 秒后关闭    ·    Esc 退出',15,MUTED,'txt','rm')
    else:
        txt(W-36,661,'历史记录，不会自动更新',15,MUTED,'txt','rm')
    return image


def export(source):
    data=json.loads(Path(source).read_bytes())
    from pose_read import summarize
    meta=summarize(data['rows'])
    if not meta['disabled'] or meta!=data['summary']:
        raise ValueError('记录无效')
    detail=f"{meta['seconds']:.1f} 秒内采集 {meta['samples']} 帧    ·    最大反馈年龄加读取时间 {meta['max_age_plus_rtt_ms']:.2f} ms"
    picture(data['rows'][-1],live=False,detail=detail).save(Path(source).with_suffix('.png'))


def monitor(collect):
    import tkinter as tk
    from PIL import ImageTk

    root=tk.Tk()
    root.title('Dummy V2   |   六轴起始姿态  ·  只读')
    scale=min(1.,(root.winfo_screenwidth()-54)/W,(root.winfo_screenheight()-105)/H)
    size=(round(W*scale),round(H*scale))
    root.resizable(False,False)
    label=tk.Label(root,bd=0,highlightthickness=0)
    label.pack()
    def show(im):
        if size!=(W,H):
            im=im.resize(size,Image.Resampling.LANCZOS)
        pic=ImageTk.PhotoImage(im,master=root)
        label.configure(image=pic)
        label.image=pic
    show(picture(None,live=True,detail='正在核对主控身份、通信协议和失能状态，请稍候。'))
    stop=threading.Event()
    inbox=deque(maxlen=3)
    recent=deque(maxlen=HISTORY)
    total=0
    began=time.monotonic()
    ended=False
    def receive(row):
        inbox.append(('sample',row))
    def worker():
        try:
            collect(stop,HZ*DURATION,receive)
            inbox.append(('done',None))
        except Exception as exc:
            inbox.append(('error',str(exc)))
    def close(*_):
        stop.set()
        root.destroy()
    def tick():
        nonlocal ended, total
        if ended:
            return
        changed=False
        while inbox:
            kind,payload=inbox.popleft()
            if kind=='done':
                close()
                return
            if kind=='error':
                ended=True
                stop.set()
                recent.clear()
                show(picture(None,live=True,detail='已停止采集。'+payload))
                return
            recent.append(payload)
            total+=1
            changed=True
        if recent:
            r=recent[-1]
            if time.perf_counter_ns()-r['received_ns']>500_000_000:
                stop.set()
                ended=True
                recent.clear()
                show(picture(None,live=True,detail='超过 0.5 秒没有新鲜读数，已清空显示并结束采集。'))
                return
            if changed:
                detail=f"已接收 {total} 帧    ·    反馈年龄加读取时间 {r['age_ms']+r['rtt_ms']:.1f} ms"
                if len(recent)==HISTORY:
                    span=max(max(col)-min(col) for col in zip(*(x['q'] for x in recent)))
                    detail+=f'    ·    最近 {HISTORY} 帧最大角度波动 {span:.4f}°'
                show(picture(r,live=True,detail=detail,countdown=max(0,math.ceil(DURATION-time.monotonic()+began))))
        root.after(40,tick)
    root.protocol('WM_DELETE_WINDOW',close)
    root.bind('<Escape>',close)
    root.after(40,tick)
    root.after(DURATION*1000,close)
    task=threading.Thread(target=worker,name='REF-read-only')
    task.start()
    try:
        root.mainloop()
    finally:
        stop.set()
        task.join(timeout=2.0)
