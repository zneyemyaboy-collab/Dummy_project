"""用两个 Chrome 页面实际操作和录屏，按浏览器时间戳对齐。不录配对码和实拍画面。"""
import base64
import json
from pathlib import Path
import subprocess
import threading
import time
import sys
import imageio_ffmpeg
from show_ui import ROOT,browser,sync_playwright
sys.path.insert(0,str(ROOT))
from dummy_studio.server import LocalServer

OUT=ROOT/"build"/"phone-demo"
DEST=ROOT/"review"/"手机与电脑同步演示.mp4"
OUT.mkdir(exist_ok=True,parents=True)
# 这个圆点只在录屏中显示真实指针位置。它不产生事件，不改变被测控件。
MARKER="""()=>{
 const dot=document.createElement('div');
 dot.setAttribute('aria-hidden','true');
 dot.style.cssText='position:fixed;top:0;left:0;z-index:400;pointer-events:none;border:2px solid #79deff;border-radius:50%;background:#5dd4ff44;box-shadow:0 0 0 3px #164e7477;opacity:0;transition:opacity .16s;width:30px;height:30px';
 document.body.appendChild(dot);
 let held=false,to=0;
 const show=e=>{dot.style.transform='translate('+(e.clientX-15)+'px,'+(e.clientY-15)+'px)';dot.style.opacity=1};
 addEventListener('pointerdown',e=>{clearTimeout(to);held=true;show(e)},true);
 addEventListener('pointermove',e=>{if(held)show(e)},true);
 addEventListener('pointerup',()=>{held=false;to=setTimeout(()=>dot.style.opacity=0,290)},true)
}"""


def cast(page,folder):
    folder.mkdir(exist_ok=True)
    client=page.context.new_cdp_session(page)
    frames=[]
    def receive(event):
        i=len(frames)
        ts=event["metadata"].get("timestamp",time.time())
        at=folder/f"f{i:05d}.jpg"
        at.write_bytes(base64.b64decode(event["data"]))
        frames.append([ts,at.name])
        client.send("Page.screencastFrameAck",{"sessionId":event["sessionId"]})
    client.on("Page.screencastFrame",receive)
    client.send("Page.startScreencast",{"format":"jpeg","quality":96,"everyNthFrame":1})
    return client,frames


def capture():
    s=LocalServer(0)
    s.studio.observation.launcher=lambda _mode:(_ for _ in ()).throw(AssertionError("no hardware in demo"))
    thread=threading.Thread(target=s.serve_forever,daemon=True);thread.start()
    notes=[]
    def note(text):
        print(text,flush=True);notes.append([time.time(),text])
    try:
        with sync_playwright() as pw:
            b=browser(pw)
            pc=b.new_page(viewport=dict(width=1392,height=810),device_scale_factor=1,locale="zh-CN")
            ph=b.new_page(viewport=dict(width=844,height=390),device_scale_factor=1,
                          has_touch=True,is_mobile=True,locale="zh-CN")
            pc.goto(s.url,wait_until="domcontentloaded")
            pc.locator('body[data-ready=yes]').wait_for(timeout=60000)
            pc.locator(".phone-open").click()
            pc.locator("#phone-network").select_option("127.0.0.1")
            with pc.expect_response(lambda r:r.url.endswith("/api/phone/start")) as response:
                pc.get_by_role("button",name="开启配对").click()
            pairing=response.value.json()
            ph.goto(pairing["url"]+"#"+pairing["invite"],wait_until="domcontentloaded")
            ph.locator('body[data-ready=yes]').wait_for(timeout=40000)
            pc.locator(".phone-dialog").wait_for(state="detached")
            for p in (pc,ph):
                p.evaluate("document.fonts.ready")
                p.evaluate(MARKER)
            def wait(ms):
                ph.wait_for_timeout(ms)
            wait(850)
            c1,pc_frames=cast(pc,OUT/"pc")
            c2,mobile_frames=cast(ph,OUT/"mobile")
            def press(label):
                ph.get_by_role("button",name=label,exact=True).tap()
            def drag(p,selector,x0,x1,steps=18):
                r=p.locator(selector).first.bounding_box()
                assert r,selector
                def xy(ratio):
                    return (r["x"]+r["width"]*ratio,r["y"]+r["height"]*.5)
                p.mouse.move(*xy(x0))
                p.mouse.down()
                for i in range(1,steps+1):
                    v=i/steps
                    p.mouse.move(*xy(x0+(x1-x0)*v*v*(3-2*v)))
                    wait(24)
                p.mouse.up()
            wait(400)
            assert pc_frames and mobile_frames
            start=time.time()
            note("手机拖动刻度尺，同步调整关节")
            wait(640)
            drag(ph,".ruler",.91,.08)
            wait(430)
            note("在手机上调整夹爪开口")
            drag(ph,'[aria-label="夹爪开口"]',.42,.76,13)
            wait(400)
            note("记录新点位，电脑同步更新示教序列")
            press("记录点位")
            pc.locator(".knot").nth(4).wait_for(timeout=5000)
            wait(550)
            press("示教")
            wait(630)
            press("转到 P02")
            wait(480)
            note("两端共用同一条预演时间轴")
            press("播放预演")
            wait(2450)
            press("暂停预演")
            wait(400)
            note("电脑调姿，手机跟随")
            pc.locator("nav").get_by_text("调姿",exact=True).click()
            wait(420)
            drag(pc,'[aria-label="J1 滑杆"]',.46,.56,22)
            wait(650)
            note("只读观测，回放六轴历史记录")
            press("观测")
            wait(420)
            press("查看六轴记录 · 193 帧")
            wait(420)
            press("播放记录")
            wait(1200)
            if ph.get_by_role("button",name="暂停记录",exact=True).count():
                press("暂停记录")
            wait(830)
            end=time.time()
            for client in (c1,c2):
                client.send("Page.stopScreencast")
            assert not s.studio.observation.proc
            assert all(abs(start-frames[0][0])<5 for frames in (pc_frames,mobile_frames))
            assert all(len(set(name for _,name in frames))==len(frames) for frames in (pc_frames,mobile_frames))
            meta=dict(start=start,end=end,notes=notes,pc=pc_frames,mobile=mobile_frames)
            (OUT/"record.json").write_text(json.dumps(meta,ensure_ascii=False),"utf8")
            print("frames",len(pc_frames),len(mobile_frames),"seconds",round(end-start,2),flush=True)
            b.close()
    finally:
        s.shutdown();s.server_close()


def encode():
    data=json.loads((OUT/"record.json").read_text("utf8"))
    a,z=data["start"],data["end"]
    ff=imageio_ffmpeg.get_ffmpeg_exe()
    params=[ff,"-hide_banner","-loglevel","error","-y"]
    for side in ("pc","mobile"):
        frames=sorted(data[side])
        prev=next((k for k,f in enumerate(frames) if f[0]>a),len(frames))-1
        frames=frames[max(0,prev):]
        frames[0][0]=a
        lines=[]
        for i,(ts,name) in enumerate(frames):
            if ts>=z:break
            next_ts=min(z,frames[i+1][0]) if i+1<len(frames) else z
            lines.extend([f"file '{side}/{name}'",f"duration {max(.001,next_ts-ts):.6f}"])
        lines.append(lines[-2])
        (OUT/f"{side}.txt").write_text("\n".join(lines)+"\n","ascii")
        params.extend(["-f","concat","-safe","0","-i",f"{side}.txt"])
    # 只做等速排版。两边沿用实录时间，画面静止时用上一帧补齐。
    filters=[
        "[0:v]fps=24,scale=1392:810:flags=lanczos,setsar=1,format=yuv420p,pad=2304:900:24:66:color=0x080f19[board]",
        "[1:v]fps=24,scale=844:390:flags=lanczos,setsar=1,format=yuv420p[phone]",
        "[board][phone]overlay=x=1436:y=230:repeatlast=1"]
    font="fontfile='C\\:/Windows/Fonts/msyh.ttc'"
    labels=[
        "drawtext="+font+":text='电脑端':fontsize=24:fontcolor=0x88d6ff:x=28:y=21",
        "drawtext="+font+":text='手机横屏 · 浏览器模拟':fontsize=24:fontcolor=0x88d6ff:x=1438:y=181"]
    notes=data["notes"]
    for i,(ts,text) in enumerate(notes):
        t1=max(0,ts-a)
        t2=notes[i+1][0]-a if i+1<len(notes) else z-a
        labels.append("drawtext="+font+f":text='{text}':fontsize=27:fontcolor=0xdbe9f7:x=1438:y=653:enable='gte(t,{t1:.3f})*lt(t,{t2:.3f})'")
    params.extend(["-filter_complex",";".join(filters)+","+",".join(labels),
                   "-t",str(round(z-a,3)),"-an","-c:v","libx264","-crf","16","-threads","4",
                   "-pix_fmt","yuv420p","-preset","veryfast","-movflags","+faststart",str(DEST)])
    subprocess.run(params,cwd=OUT,check=True,timeout=200)
    print(DEST,DEST.stat().st_size,flush=True)


if __name__=="__main__":
    if "--encode" not in sys.argv:capture()
    encode()
