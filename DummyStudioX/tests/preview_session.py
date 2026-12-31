"""隔离桌面的真实软件操作录像。只录制新建的本机仿真页。无用户桌面、设备访问或外部标签。"""
import base64,json,math,os,subprocess,sys,time,threading,tempfile
from pathlib import Path
import imageio_ffmpeg
from show_ui import ROOT,OUT,open_page,browser,sync_playwright
sys.path.insert(0,str(ROOT))
from dummy_studio.server import LocalServer

CURSOR="""()=>{
 const pointer=document.createElement('div'); pointer.id='demo-pointer';
 pointer.style.cssText='position:fixed;z-index:10000;pointer-events:none;top:0;left:0;width:24px;height:28px;display:none;filter:drop-shadow(0 1px 3px #0008)';
 pointer.innerHTML='<svg viewBox="0 0 22 26" style="width:22px;height:26px"><path d="M2 2L3.9 21 8.4 16.4 12.7 24 16.8 21.6 12.1 14.4 19.7 13.6Z" fill="white" stroke="#0c1726" stroke-width="1.3" stroke-linejoin="round"/></svg>';
 document.body.append(pointer);
 const move=e=>{pointer.style.display='block';pointer.style.transform='translate('+(e.clientX-2)+'px,'+(e.clientY-2)+'px)'};
 window.addEventListener('pointermove',move,true);
 window.addEventListener('pointerdown',e=>{
    move(e);
    const pulse=document.createElement('div');pulse.style.cssText='position:absolute;top:-7px;left:-7px;width:18px;height:18px;border-radius:100%;background:#65d4ff44;border:1px solid #79e4ff;z-index:-1';
    pointer.append(pulse);pulse.animate([{opacity:1,transform:'scale(.4)'},{opacity:0,transform:'scale(2.5)'}],{duration:430}).onfinish=()=>pulse.remove();
 },true)
}"""

def record(page,c,folder):
    clock=[]
    channel=c.new_cdp_session(page)
    def frame(e):
        channel.send('Page.screencastFrameAck',{"sessionId":e["sessionId"]})
        if not e.get('data'):return
        stamp=e["metadata"].get("timestamp") or time.time()
        if clock and stamp<=clock[-1]:return
        (folder/f'f{len(clock):05d}.jpg').write_bytes(base64.b64decode(e["data"]))
        clock.append(stamp)
    channel.on('Page.screencastFrame',frame)
    page.evaluate(CURSOR)
    mouse=page.mouse
    def button(n):return page.get_by_role("button",name=n,exact=True)
    def wait(ms):page.wait_for_timeout(ms)
    position=[887,571]
    mouse.move(*position)
    def tween(fn,duration):
        start=time.perf_counter()
        while True:
            u=min(1,(time.perf_counter()-start)/duration)
            v=u*u*(3-2*u)
            x,y=fn(v)
            mouse.move(x,y);position[:]=[x,y]
            if u>=1:break
            wait(11)
    def fly(x,y,d=.44):
        sx,sy=position
        tween(lambda t:(sx+(x-sx)*t,sy+(y-sy)*t),d)
    def click(el,d=.42):
        r=el.bounding_box()
        assert r, str(el)
        fly(r['x']+r["width"]*.5,r['y']+r['height']*.5,d)
        wait(80);mouse.down();wait(80);mouse.up()
    def iso():
        click(page.locator(".view-name"))
        click(button("透视图"),.22)
        wait(560)
    page.locator(".trace").wait_for()
    channel.send("Page.startScreencast",dict(format="jpeg",quality=95,maxWidth=1440,maxHeight=900,everyNthFrame=1))
    wait(770)
    fly(770,488)
    mouse.down();fly(592,523,1.45);mouse.up()
    wait(450);iso()
    click(button("J2"),.68)
    wait(320)
    box=page.locator(".dial-svg").bounding_box()
    cx,cy,r=box["x"]+box["width"]*.5,box["y"]+box["height"]*.5,box["width"]*.35
    def at(deg):return cx+math.sin(math.radians(deg))*r,cy-math.cos(math.radians(deg))*r
    fly(*at(-53.6),.69)
    mouse.down();tween(lambda a:at(-53.6+40*a),1.07)
    wait(240);tween(lambda a:at(-13.6-23*a),.7);mouse.up()
    wait(360)
    page.keyboard.press('Escape')
    click(button("恢复所选点位"),.64)
    wait(370)
    page.keyboard.press('w');wait(630)
    click(button('张开'),.48);wait(720)
    page.keyboard.press("Control+z");wait(400)
    iso()
    click(button("切换曲线"),.6)
    click(button("六轴角度"),.23)
    wait(230)
    track=page.locator(".track").bounding_box()
    fly(track["x"]+track["width"]*.17,track['y']+37,.3)
    fly(track["x"]+track["width"]*.72,track['y']+37,1.45)
    wait(330)
    fly(848,690,.25)
    page.get_by_label("播放倍速").select_option("2")
    click(page.locator(".project"),.58)
    click(button("离线回放绕障"),.32)
    page.locator(".play[aria-label='暂停']").wait_for(timeout=15000)
    fly(951,598,.55)
    page.locator(".play[aria-label='播放']").wait_for(timeout=22000)
    wait(520)
    page.keyboard.press("w");wait(1080)
    fly(927,566,.34);wait(670)
    channel.send('Page.stopScreencast')
    return clock

def encode(folder,clock):
    assert len(clock)>90
    n=len(clock)
    info={"pixels":[1440,900],"captures":n,"duration_s":round(clock[-1]-clock[0]+.7,3),"audio":False}
    print(info,flush=True)
    body=['ffconcat version 1.0']
    for i,t in enumerate(clock):
        body.append(f"file f{i:05d}.jpg")
        body.append("option framerate 1000")
        body.append("duration %.6f"%((clock[i+1]-t) if i+1<n else .7))
    body.extend([f"file f{n-1:05d}.jpg","option framerate 1000"])
    (folder/"take.ffconcat").write_text('\n'.join(body),encoding="ascii")
    ff=imageio_ffmpeg.get_ffmpeg_exe()
    out=ROOT/"review/工作台操作演示.mp4"
    subprocess.run([ff,"-nostdin","-loglevel","error","-y","-threads","2","-safe","0","-f","concat","-i","take.ffconcat",
        "-an","-vf","fps=30,format=yuv420p","-c:v","libx264","-threads","3","-preset","veryfast","-crf","15","-movflags","+faststart",str(out)],
        cwd=folder,timeout=220,check=True)
    subprocess.run([ff,"-v","error","-xerror","-threads","2","-i",str(out),"-f","null","-"],check=True,timeout=95)
    for i in [1,5,8,11,16,19,int(max(1,info["duration_s"]-1))]:
        if i>=info["duration_s"]:continue
        subprocess.run([ff,"-loglevel","error","-y","-ss",str(i),"-i",str(out),"-vf","scale=880:-2","-frames:v","1",str(OUT/("capture-"+str(i)+".png"))],timeout=30,check=True)
    (ROOT/"review/capture.json").write_text(json.dumps(info,indent=2),encoding="utf8")
def run():
    service=LocalServer(0)
    def reject(*args,**kwargs):
        raise AssertionError("only offline projection")
    service.studio.observation._launch=reject;service.studio.planner.start=reject
    threading.Thread(target=service.serve_forever,daemon=True).start()
    with tempfile.TemporaryDirectory(prefix="studio-take-",dir=ROOT/"build") as folder:
        try:
            with sync_playwright() as pw:
                b=browser(pw)
                try:
                    ctx=b.new_context(viewport=dict(width=1440,height=900),device_scale_factor=1,locale="zh-CN")
                    page=open_page(ctx,service.url)
                    page.wait_for_timeout(650)
                    stamps=record(page,ctx,Path(folder))
                finally:b.close()
        finally:service.shutdown();service.server_close()
        encode(Path(folder),stamps)
if __name__=="__main__":run()
