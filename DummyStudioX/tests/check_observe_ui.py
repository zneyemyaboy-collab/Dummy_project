"""模拟端点 + 彩条，验证 GUI 和 SDK，不接设备，不含用户照片。"""
from __future__ import annotations
import io, json, os
from pathlib import Path
import sys
import threading
import time
from PIL import Image,ImageDraw
from show_ui import browser,open_page,OUT,ROOT,sync_playwright
sys.path[:0]=[str(ROOT),str(ROOT/"tests")]
from dummy_studio import Dummy
from dummy_studio.server import LocalServer
from dummy_studio.observation import Observation
from test_observation import packet,pair,sample,JOINTS

def chart(wrist):
    im=Image.new("RGB",(640,480),"#102237")
    draw=ImageDraw.Draw(im)
    for i,c in enumerate(("#21446a","#f9a45c","#88b495","#ec573b","#325771","#a8baca")):
        draw.rectangle((i*108,0,i*108+108,480),fill=c if not wrist else ["#789ca6","#894b62","#efd98e","#f88163","#6772a7","#2a435b"][i])
    draw.rectangle((0,194,640,286),fill="#273445")
    draw.text((198,226),"SYNTHETIC  /  "+("WRIST" if wrist else "TOP"),fill="white",font_size=23)
    buf=io.BytesIO();im.save(buf,format="JPEG",quality=81)
    return buf.getvalue()
class Pipe:
    def __init__(self,done):self.done=done;self.closed=False
    def close(self):self.done.set();self.closed=True

class FakeHub:
    def __init__(self,mode):
        self.mode=mode
        self.done=threading.Event()
        self.freeze=threading.Event()
        r,w=os.pipe()
        self.stdout=os.fdopen(r,"rb",buffering=0)
        self.out=os.fdopen(w,"wb",buffering=0)
        self.stdin=Pipe(self.done)
        self.thread=threading.Thread(target=self.feed,daemon=True)
        self.thread.start()

    def feed(self):
        dual=self.mode=="dual"
        cards=[chart(False),chart(True)]
        self.out.write(packet(dict(event="phase",phase="dual" if dual else "sleep")))
        boards={k:dict(port="TEST-"+str(i),temp_c=35.+i,at="2026-12-31T00:00:00-08:00",
            closed=True,low=False,camera_only=True) for i,k in enumerate(("top","wrist"))}
        if dual:self.out.write(packet(dict(event="boards",boards=boards)))
        n=1
        while not self.done.wait(.044):
            if self.freeze.is_set():continue
            stamp=time.perf_counter_ns()
            self.out.write(packet(sample(n,stamp,power=int(not dual))))
            if dual:self.out.write(packet(pair(n,stamp-15000000),*cards))
            n+=1
        self.out.write(packet(dict(event="released",stats={"ref":n},boards=boards)))
        self.out.close()
    def poll(self):return 0 if not self.thread.is_alive() else None
    def wait(self,timeout):self.thread.join(timeout);return 0
    def terminate(self):raise AssertionError("unexpected terminate")

def check():
    live=[]
    def start(mode):
        obj=FakeHub(mode);live.append(obj);return obj
    s=LocalServer(0);s.studio.observation=Observation(launcher=start)
    h=threading.Thread(target=s.serve_forever,daemon=True);h.start()
    checks=[]
    def passed(item,expected):
        if not expected:raise AssertionError(item)
        checks.append(item)
        print("PASS",item,flush=True)
    try:
        with sync_playwright() as pw:
            b=browser(pw)
            ctx=b.new_context(viewport=dict(width=1440,height=900),device_scale_factor=1,locale="zh-CN")
            pg=open_page(ctx,s.url);pg.set_default_timeout(18000)
            errs=[];pg.on("pageerror",lambda e:errs.append(str(e)))
            def button(c):return pg.get_by_role("button",name=c,exact=True)
            def shot(n):
                pg.wait_for_timeout(650)
                pg.screenshot(path=str(OUT/("observe-"+n+".png")),animations="disabled",timeout=36000)
            try:
                pg.locator("nav").get_by_text("观测",exact=True).click()
                shot("off")
                passed("No access at boot or opening tab",not live)
                pg.locator(".history-card button").click()
                pg.locator(".obs-table").wait_for()
                passed("Recorded joints",len(pg.locator(".obs-table tbody tr").all())==6 and not live)
                button("腕部视锥").click()
                shot("recording")
                button("播放记录").click()
                pg.wait_for_timeout(650)
                passed("History progresses",float(pg.locator(".record-chart input").input_value())>0)
                button("退出记录回放").click()
                button("连接六轴").click()
                pg.locator(".live-tag.sleep").wait_for()
                pg.locator(".obs-table").wait_for()
                shot("sleep")
                passed("Raw limit flags",pg.locator(".obs-table tbody .limit").count()==2 and pg.locator(".obs-table tbody .start").count()==4)
                passed("No simulated motion from sleep",pg.locator(".obs-foot>.secondary").is_disabled())
                button("双相机").click()
                pg.locator(".view-tile img").nth(1).wait_for(timeout=24000)
                passed("Dual images",pg.locator(".view-tile img").count()==2)
                button("平面参考").click()
                pg.locator(".plane-ref polygon").wait_for()
                button("姿态同步").click()
                pg.locator(".view-legend").get_by_text("图对插值",exact=True).wait_for()
                passed("Synchronized display",pg.locator(".cam-header .align-mode").get_attribute("aria-pressed")=="true")
                shot("generated")
                button("放大俯视").click()
                passed("Enlarge",pg.locator(".view-tile.zoomed").count()==1)
                button("还原画面").click()
                with Dummy(mode="observe",port=s.server_port,timeout=20) as reader:
                    reader.connect(cameras=True)
                    duo=reader.get_cameras()
                    timed=reader.get_cameras(synchronized=True)
                    passed("Paired pose via SDK",timed["pair"]["q"]==JOINTS)
                    passed("JPEG + SDK",all(Image.open(io.BytesIO(duo[k])).size==(640,480) for k in ["top","wrist"]))
                    passed("Raw SDK values",reader.get_joints()==JOINTS)
                    passed("Reference frame",abs(reader.get_pose(tool="tcp")["xyz"][2]-141.34318)<.001)
                    passed("Shared single stream",len(live)==2 and not live[-1].done.is_set())
                pg.set_viewport_size(dict(width=1110,height=700));shot("narrow")
                pg.set_viewport_size(dict(width=390,height=844));shot("phone")
                pg.set_viewport_size(dict(width=1440,height=900))
                live[-1].freeze.set()
                pg.locator(".live-tag.stale").wait_for()
                passed("Expired images removed",not pg.locator(".view-tile img").count())
                live[-1].freeze.clear()
                pg.locator(".view-tile img").nth(1).wait_for()
                button("断开").click()
                pg.locator(".live-tag.off").wait_for()
                passed("All sessions released",all(c.poll()==0 for c in live) and s.studio.observation.proc is None)
                pg.locator("nav").get_by_text("Python",exact=True).click()
                button("只读观测").click()
                body=pg.locator("textarea").input_value()
                passed("SDK defaults to REF reads", "get_state()" in body and "get_cameras" not in body)
                button("脚本中启用双相机").click()
                with pg.expect_download() as downloaded:
                    button("导出 Python 文件").click()
                script=OUT/"standalone_observe.py"
                downloaded.value.save_as(script)
                import subprocess
                result=subprocess.run([sys.executable,"-I","-S",str(script)],cwd=OUT,timeout=20,capture_output=True)
                passed("Standalone observation script",result.returncode==0 and b"ref_live" in result.stdout)
                passed("Export releases both cameras",s.studio.observation.proc is None and live[-1].poll()==0)
                passed("No console exceptions",not errs)
                (ROOT/"review/observe_ui_checks.json").write_text(json.dumps(
                    dict(checks=checks,images="synthetic only",errors=errs),indent=2),encoding="utf8")
            except Exception:
                shot("failure")
                raise
            finally:b.close()
    finally:s.shutdown();s.server_close()

if __name__=="__main__":check()
