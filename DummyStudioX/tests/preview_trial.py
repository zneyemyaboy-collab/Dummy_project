"""只录制新建的离线试验台窗口，确认鼠标操作和三维联动。"""
from __future__ import annotations
import base64,importlib.util,math,threading,time,tempfile,subprocess,sys,json
from pathlib import Path
import imageio_ffmpeg,av
from show_ui import ROOT,OUT,browser,open_page,sync_playwright
from preview_session import CURSOR
sys.path.insert(0,str(ROOT))
from dummy_studio.server import LocalServer

def record(page,ctx,folder):
    clock=[];chapters=[]
    c=ctx.new_cdp_session(page)
    def frame(e):
        c.send("Page.screencastFrameAck",{"sessionId":e["sessionId"]})
        stamp=e["metadata"].get("timestamp") or time.time()
        if not e.get("data") or clock and stamp<=clock[-1]:return
        (folder/f"f{len(clock):05d}.jpg").write_bytes(base64.b64decode(e["data"]))
        clock.append(stamp)
    c.on("Page.screencastFrame",frame)
    page.evaluate(CURSOR)
    loc=page.locator
    def button(name):return page.get_by_role("button",name=name,exact=True)
    mouse=page.mouse;wait=page.wait_for_timeout
    position=[852,575]
    def fly(x,y,d=.45):
        sx,sy=position
        begin=time.perf_counter()
        while True:
            t=min((time.perf_counter()-begin)/d,1.)
            u=t*t*(3-2*t)
            mouse.move(sx+(x-sx)*u,sy+(y-sy)*u)
            if t>=1:break
            wait(13)
        position[:]=[x,y]
    def click(v,d=.44,rest=195):
        el=button(v) if isinstance(v,str) else v
        el.wait_for()
        el.scroll_into_view_if_needed()
        box=el.bounding_box()
        assert box is not None and el.is_enabled(),str(v)
        fly(box["x"]+box["width"]*.5,box["y"]+box["height"]*.5,d)
        wait(70);mouse.down();wait(75);mouse.up();wait(rest)
    def choose(label,value):
        el=page.get_by_label(label,exact=True)
        box=el.bounding_box()
        fly(box["x"]+box["width"]-15,box["y"]+box["height"]*.5,.41)
        el.select_option(value);wait(520)
    def chapter(name):
        chapters.append(dict(start=round(clock[-1]-clock[0],3) if clock else 0,title=name))
        print(chapters[-1],flush=True)
    def phase(name):loc('.bench-device em[data-state="'+name+'"]').wait_for()
    page.locator(".trace").wait_for()
    mouse.move(*position)
    c.send("Page.startScreencast",dict(format="jpeg",quality=95,maxWidth=1440,maxHeight=900,everyNthFrame=1))
    try:
        chapter("轨迹预检")
        wait(680);click(loc("nav").get_by_text("试验台",exact=True))
        loc(".bench-verdict").wait_for()
        wait(690)
        click("一键自检",.46,350)
        loc(".gate-summary.verified").wait_for(timeout=46000)
        wait(1450)
        click("回到试验台",.45,430)
        click(loc(".bench-matrix .bad").first,.55);wait(600)
        choose("轨迹来源","fast")
        loc(".bench-primary").filter(has_text="仅降速").wait_for()
        wait(560);click(loc(".bench-primary"),.52)
        button("进入虚拟控制").wait_for();wait(640)
        choose("轨迹来源","cycle")
        chapter("六轴往返与跟随误差")
        click("进入虚拟控制");phase("sleep")
        click("装载虚拟起点",.56,430);click("唤醒",.35,380);phase("idle")
        click("使能",.32,360);phase("ready");click("模拟执行",.52)
        phase("running")
        fly(935,539,.42);wait(1320)
        click("误差",.36)
        fly(908,606,.45)
        phase("ready");loc(".bench-receipt.pass").wait_for();wait(720)
        chapter("故障注入与锁定")
        choose("故障注入","freeze");wait(330);click("模拟执行",.58)
        phase("fault");fly(990,448,.45);wait(1240)
        click("复位",.54);phase("idle");click("休眠",.54);phase("sleep")
        chapter("接触抓取与分组对照")
        click("实验室");loc(".bench-force").wait_for();wait(480)
        click("抓取特写",.65,760);click("播放回放",.51)
        fly(941,588,.55);button("播放回放").wait_for(timeout=32000)
        wait(500)
        choose("实验组","2");click("夹取",.52,400)
        assert button("整机视角").is_visible(),"对照组未保留抓取特写"
        click("播放回放",.57)
        fly(961,612,.49);wait(3110);click("暂停回放",.5,530)
        click("整机视角",.45,600)
        chapter("复核标记与策略")
        click("顶视复核",.67,620);loc(".plane-lab").wait_for()
        click(loc(".bench-strip button").nth(3),.52,520)
        click("ACT 对比",.55);loc(".bench-mae").wait_for();wait(390)
        choose("预测方式","direct");click("播放回放",.5);fly(922,590,.5);wait(2420)
        click("分段回收",.55);loc(".bench-recovery").first.wait_for();wait(460)
        click("播放回放");button("播放回放").wait_for(timeout=15000);wait(380)
        chapter("历史起点与回位限制")
        click("真机前复核",.68,1800);click("回位故障测试",.45,1190)
        click("回到试验台",.48);click("视觉抓取",.5)
        choose("实验组","0");click("平移",.42,750);fly(965,589,.5);wait(770)
    finally:c.send('Page.stopScreencast')
    return clock,chapters

def encode(folder,clock,chapters):
    n=len(clock)
    assert n>140
    body=["ffconcat version 1.0"]
    for i,t in enumerate(clock):
        body.extend([f"file f{i:05d}.jpg","option framerate 1000","duration %.6f"%((clock[i+1]-t) if i+1<n else .6)])
    body.extend([f"file f{n-1:05d}.jpg","option framerate 1000"])
    (folder/"take.ffconcat").write_text("\n".join(body),encoding="ascii")
    ff=imageio_ffmpeg.get_ffmpeg_exe()
    output=ROOT/"review/试验台操作演示.mp4"
    temp=folder/"bench.mp4"
    subprocess.run([ff,"-nostdin","-loglevel","error","-y","-threads","2","-safe","0","-f","concat","-i","take.ffconcat",
        "-an","-vf","fps=30,format=yuv420p","-c:v","libx264","-threads","3","-preset","veryfast","-crf","15","-movflags","+faststart",str(temp)],
        cwd=folder,timeout=410,check=True)
    subprocess.run([ff,"-loglevel","error","-xerror","-threads","2","-i",str(temp),"-f","null","-"],timeout=155,check=True)
    temp.replace(output)
    with av.open(str(output)) as file:
        stream=file.streams.video[0]
        seconds=round(float(stream.duration*stream.time_base),6)
        frames=stream.frames
        assert not file.streams.audio and frames>0 and stream.width==1440 and stream.height==900
    meta=dict(pixels=[1440,900],captures=n,duration_s=seconds,frames=frames,audio=False,
            bytes=output.stat().st_size,chapters=chapters,decoded=True)
    print(meta,flush=True)
    (ROOT/"review/trial_video.json").write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding="utf8")
    for i,ch in enumerate(chapters):
        subprocess.run([ff,"-loglevel","error","-y","-ss",str(ch["start"]+2.5),"-i",str(output),"-vf","scale=864:-2",
            "-frames:v","1",str(OUT/f"trial-preview-{i}.png")],check=True,timeout=25)

def run():
    service=LocalServer(0)
    calls=[]
    def reject(*args,**kw):
        calls.append(1)
        raise AssertionError("No device or VM access for demonstration")
    service.studio.observation._launch=reject
    service.studio.planner.start=reject
    threading.Thread(target=service.serve_forever,daemon=True).start()
    with tempfile.TemporaryDirectory(prefix="trial-take-",dir=ROOT/"build") as folder:
        try:
            with sync_playwright() as pw:
                b=browser(pw)
                try:
                    ctx=b.new_context(viewport=dict(width=1440,height=900),device_scale_factor=1,locale="zh-CN")
                    page=open_page(ctx,service.url)
                    page.wait_for_timeout(670)
                    stamps,chapters=record(page,ctx,Path(folder))
                except BaseException:
                    page.screenshot(path=str(OUT/"trial-record-failure.png"))
                    raise
                finally:b.close()
        finally:service.shutdown();service.server_close()
        assert not calls
        encode(Path(folder),stamps,chapters)
if __name__=="__main__":run()
