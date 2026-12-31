"""横屏与桌面双窗口回归。使用现成的合成相机/伪 REF，不接任何 USB、串口或 ROS 服务。"""
from __future__ import annotations
import json
import os
import sys
import threading

from show_ui import ROOT, OUT, browser, sync_playwright
from check_observe_ui import FakeHub
from dummy_studio.observation import Observation
from dummy_studio.server import LocalServer

WEBKIT = "--webkit" in sys.argv
if WEBKIT and (ROOT/"build/mobile-browsers").exists():
    os.environ.setdefault("PLAYWRIGHT_BROWSERS_PATH",str(ROOT/"build/mobile-browsers"))
DIR = OUT / ("phone-webkit" if WEBKIT else "phone")
DIR.mkdir(parents=True, exist_ok=True)


def run():
    workers = []
    errors, checks = [], []
    def start(mode):
        worker = FakeHub(mode)
        workers.append(worker)
        return worker
    server = LocalServer(0)
    server.studio.observation = Observation(launcher=start)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    def passed(name, value=True):
        if not value:
            raise AssertionError(name)
        checks.append(name)
        print("PASS", name, flush=True)
    def capture(page, name, delay=280):
        page.wait_for_timeout(delay)
        page.screenshot(path=str(DIR/(name+".png")), animations="disabled", timeout=35000)
    def watch(page, which):
        page.set_default_timeout(17500)
        def error(e):
            errors.append(str(e))
            print("ERR",which,str(e)[:280],getattr(e,"stack","")[:600],flush=True)
        page.on("pageerror",error)
        page.on("console",lambda c:print(which,c.type,c.text[:220],flush=True) if c.type=="error" else None)
    def btn(page, title):
        return page.get_by_role("button",name=title,exact=True)
    def field(page, title):
        return page.get_by_role("spinbutton",name=title,exact=True)
    def expect_num(page,selector,value,delta=.03):
        page.wait_for_function("""([selector,v,d])=>{const e=document.querySelector(selector);
          return e&&Math.abs(parseFloat(e.value??e.textContent)-v)<d}""",arg=[selector,value,delta])
    def box(page):
        return page.evaluate("""()=>Object.fromEntries(['.band','.modes','.scene','.world','.rail','.axis-list','.vernier','.wheel','.grip-row','.transport','.watch-board','.teach-board'].map(k=>{
          let e=document.querySelector(k);if(!e)return [k,null];let r=e.getBoundingClientRect();
          return [k,[Math.round(r.width),Math.round(r.height),e.scrollWidth-e.clientWidth,e.scrollHeight-e.clientHeight]]}))""")
    with sync_playwright() as pw:
        b=browser(pw)
        client=pw.webkit.launch(headless=True) if WEBKIT else b
        desktop=b.new_context(viewport=dict(width=1440,height=900),device_scale_factor=1,locale="zh-CN")
        mobile=client.new_context(viewport=dict(width=844,height=390),device_scale_factor=1.5,is_mobile=True,has_touch=True,locale="zh-CN")
        pc=desktop.new_page()
        ph=mobile.new_page()
        watch(pc,"desktop")
        watch(ph,"phone")
        metrics={}
        try:
            pc.goto(server.url,wait_until="domcontentloaded")
            pc.locator('body[data-ready=yes]').wait_for(timeout=58000)
            pc.locator(".knot").first.wait_for()
            passed("desktop starts offline",not workers and not server.phone.room)
            btn(pc,"手机同步").click()
            pc.locator("#phone-network option[value='127.0.0.1']").wait_for(state="attached")
            pc.locator("#phone-network").select_option("127.0.0.1")
            with pc.expect_response(lambda r:r.url.endswith("/api/phone/start")) as response:
                btn(pc,"开启配对").click()
            pairing=response.value.json()
            pc.locator(".phone-qr svg").wait_for()
            address=pairing["url"]+"#"+pairing["invite"]
            if "--no-qr" not in sys.argv:
                import numpy as np,cv2
                raw=pc.locator(".phone-qr").screenshot()
                image=cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_GRAYSCALE)
                decoded=cv2.QRCodeDetector().detectAndDecode(cv2.resize(image,None,fx=3,fy=3,interpolation=cv2.INTER_NEAREST))[0]
                passed("QR decodes to invitation",decoded==address)
                address=decoded
            ph.goto(address, wait_until="domcontentloaded")
            ph.locator('body[data-ready=yes]').wait_for(timeout=52000)
            pc.locator(".phone-open.connected").wait_for()
            passed("paired with no URL secret",ph.url==pairing["url"] and not workers)
            ph.evaluate("document.fonts.ready")
            capture(ph,"landscape",650)
            capture(pc,"desktop")
            print("geometry",box(ph),flush=True)
            if "--shots" in sys.argv:
                for w,h in [(667,320),(740,360),(1024,600),(390,844),(844,390)]:
                    ph.set_viewport_size(dict(width=w,height=h))
                    capture(ph,"size-%dx%d"%(w,h))
                    print(w,h,box(ph),flush=True)
                for k in ["末端","示教","观测","关节"]:
                    btn(ph,k).tap()
                    capture(ph,"tab-"+k,500)
                btn(ph,"J1 精确输入").tap()
                capture(ph,"keypad")
                return
            btn(ph,"选择 J2").tap()
            btn(ph,"步长 0.1").tap()
            pc.locator('button[aria-label="步长 0.1 度"][aria-pressed=true]').wait_for()
            btn(ph,"J2 增加").tap()
            expect_num(pc,'[aria-label="J2 角度"]',-21.9)
            passed("touch jog and step to desktop")
            field(pc,"J4 角度").fill("7.5")
            field(pc,"J4 角度").press("Enter")
            expect_num(ph,'button[aria-label="选择 J4"] b',7.5)
            passed("desktop joint to handset")
            btn(ph,"选择 J1").tap()
            btn(ph,"步长 1").tap()
            ph.locator('[aria-label="步长 1"][aria-pressed=true]').wait_for()
            r=ph.get_by_role("slider",name="J1 微调刻度").bounding_box()
            x,y=r["x"]+r["width"]*.3,r["y"]+r["height"]*.5
            if WEBKIT:
                ph.mouse.move(x,y)
                ph.mouse.down()
                ph.mouse.move(x+110,y,steps=10)
                ph.mouse.up()
            else:
                cdp=mobile.new_cdp_session(ph)
                def touch(kind,n):
                    cdp.send("Input.dispatchTouchEvent",dict(type=kind,touchPoints=[] if kind in ("touchEnd","touchCancel") else [dict(x=n,y=y,id=1)]))
                touch("touchStart",x)
                for j in range(1,11):touch("touchMove",x+j*11)
                touch("touchEnd",0)
                cdp.detach()
            expect_num(pc,'[aria-label="J1 角度"]',10)
            passed("10 tick pointer ruler" if WEBKIT else "10 tick touchscreen ruler")
            ph.wait_for_timeout(350)
            btn(ph,"J1 精确输入").tap()
            ph.locator(".keypad").wait_for()
            btn(ph,"1").tap()
            btn(ph,"2").tap()
            btn(ph,".").tap()
            btn(ph,"5").tap()
            btn(ph,"确定").tap()
            expect_num(pc,'[aria-label="J1 角度"]',12.5)
            passed("numeric keypad")
            btn(ph,"张开夹爪").tap()
            expect_num(pc,'[aria-label="夹爪开口"]',55)
            passed("gripper")
            ph.wait_for_timeout(340)
            btn(ph,"记录点位").tap()
            pc.locator(".knot").nth(4).wait_for()
            btn(ph,"示教").tap()
            ph.locator(".points button").nth(4).wait_for()
            capture(ph,"teaching")
            passed("append waypoint to shared sequence",pc.locator(".item").count()==5)
            btn(ph,"重命名点位").tap()
            ph.get_by_label("点位名称",exact=True).fill("装配检查")
            btn(ph,"保存").tap()
            pc.locator(".item.selected .pick span",has_text="装配检查").wait_for()
            passed("rename mirrored to desktop")
            ph.get_by_label("关节速度上限",exact=True).select_option("12")
            expect_num(pc,'[aria-label="关节速度"]',12)
            ph.get_by_label("关节速度上限",exact=True).select_option("15")
            expect_num(pc,'[aria-label="关节速度"]',15)
            passed("shared joint speed")
            btn(ph,"上移点位").tap()
            ph.locator('[aria-label="转到 P04"][aria-current]').wait_for()
            passed("reorder waypoint",pc.locator(".item.selected b").first.inner_text()=="P04")
            btn(ph,"删除点位").tap()
            btn(ph,"确认删除").tap()
            ph.locator(".points button").nth(4).wait_for(state="detached")
            pc.locator(".knot").nth(3).wait_for()
            passed("delete with confirmation")
            btn(ph,"转到 P01").tap()
            ph.locator('button[aria-label="播放预演"]:enabled').wait_for()
            btn(ph,"播放预演").tap()
            pc.locator('button[aria-label="暂停"]').wait_for()
            ph.wait_for_timeout(550)
            btn(ph,"暂停预演").tap()
            pc.locator('button[aria-label="播放"]').wait_for()
            ph.wait_for_timeout(240)
            t=float(pc.locator(".track").get_attribute("aria-valuenow"))
            fraction=float(ph.locator('[aria-label="预演进度"]').input_value())
            passed("shared play and pause",t>0.1 and abs(fraction*12.375-t)<.04)
            btn(ph,"切换视角").tap()
            btn(ph,"末端轨迹").tap()
            ph.locator('button.grid-toggle[aria-pressed=true]').nth(1).wait_for()
            btn(ph,"关闭").tap()
            capture(ph,"trajectory")
            passed("shared TCP trajectory")
            btn(ph,"转到 P01").tap()
            btn(ph,"末端").tap()
            ph.locator(".manual.tcp").wait_for()
            old=float(field(pc,"目标位置X").input_value())
            btn(ph,"X 增加").tap()
            expect_num(pc,'[aria-label="目标位置X"]',old+1,.17)
            passed("desktop IK from handset")
            capture(ph,"tcp")
            btn(ph,"恢复所选点位").tap()
            pc.locator("nav").get_by_text("试验台",exact=True).click()
            pc.locator(".bench-verdict").wait_for()
            ph.locator(".trial-board").wait_for()
            btn(ph,"播放试验回放").tap()
            btn(pc,"暂停回放").wait_for()
            ph.wait_for_timeout(370)
            btn(ph,"暂停试验回放").tap()
            btn(pc,"播放回放").wait_for()
            capture(ph,"trial")
            passed("desktop trial replay without bench actuation",
                   ph.locator(".trial-board .readings>div").count()==7 and
                   ph.locator(".axis-list").count()==0)
            pc.locator("nav").get_by_text("调姿",exact=True).click()
            ph.locator(".axis-list").wait_for()
            btn(ph,"观测").tap()
            ph.locator(".watch-board").wait_for()
            passed("opening observation never claims USB",not workers)
            btn(ph,"查看六轴记录 · 193 帧").tap()
            pc.locator(".record-chart").wait_for()
            btn(ph,"播放记录").tap()
            ph.wait_for_timeout(360)
            btn(ph,"暂停记录").tap()
            capture(ph,"history")
            passed("shared history playback",float(pc.locator(".record-chart input").input_value())>0 and not workers)
            btn(ph,"退出回放").tap()
            btn(pc,"连接六轴").click()
            ph.locator(".readings").wait_for()
            passed("raw sleep snapshot on handset",ph.locator(".readings .alert").count()==2)
            btn(pc,"双相机").click()
            ph.locator(".camera-wall img").nth(1).wait_for(timeout=20000)
            capture(ph,"video")
            passed("paired synthetic JPEGs without a new observer",len(workers)==2 and len(server.studio.observation.clients)==1)
            btn(ph,"放大腕部").tap()
            passed("wrist full view",ph.locator(".camera-wall.enlarged").count()==1)
            ph.locator(".camera-wall button:visible").first.tap()
            btn(ph,"同步").tap()
            pc.locator(".align-mode[aria-pressed=true]").wait_for()
            ph.locator(".camera-wall img").nth(1).wait_for()
            passed("interpolated mode mirrors desktop")
            workers[-1].freeze.set()
            ph.locator(".readings").wait_for(state="detached")
            passed("stale joints and video removed",not ph.locator(".camera-wall img").count())
            workers[-1].freeze.clear()
            ph.locator(".camera-wall img").nth(1).wait_for()
            btn(pc,"断开").click()
            pc.locator(".live-tag.off").wait_for()
            ph.locator(".watch-empty").wait_for()
            passed("phone never keeps camera alive",not server.studio.observation.clients and all(x.done.is_set() for x in workers))
            btn(ph,"关节").tap()
            ph.locator(".axis-list").wait_for()
            ph.reload(wait_until="domcontentloaded")
            ph.locator('body[data-ready=yes]').wait_for(timeout=36000)
            passed("session restored on reload")
            field(pc,"J1 角度").fill("-4")
            field(pc,"J1 角度").press("Enter")
            expect_num(ph,'button[aria-label="选择 J1"] b',-4)
            passed("desktop state survives reconnection")
            btn(ph,"选择 J1").tap()
            btn(ph,"J1 增加").tap()
            expect_num(pc,'[aria-label="J1 角度"]',-3)
            btn(ph,"连接详情").tap()
            passed("control acknowledgement timing",ph.locator(".network").get_by_text("最近操作回执").inner_text().endswith("ms"))
            capture(ph,"connection")
            btn(ph,"关闭").tap()
            for w,h in [(568,320),(667,320),(740,360),(844,320),(932,430),(1024,600),(390,844),(844,390)]:
                ph.set_viewport_size(dict(width=w,height=h))
                capture(ph,"size-%dx%d"%(w,h),300)
                if w<h:
                    passed("portrait hint",ph.locator(".portrait").is_visible())
                else:
                    metrics[str(w)+"x"+str(h)]=geo=box(ph)
                    passed("no clipping at %dx%d"%(w,h),all(k is None or k[2]<=1 and k[3]<=1 for k in geo.values()))
            btn(pc,"手机同步").click()
            btn(pc,"结束同步").click()
            ph.locator(".gate").wait_for()
            passed("desktop revokes pairing",server.phone.room is None or server.phone.room.halt.is_set())
            passed("no uncaught browser errors",not errors)
            (DIR/"checks.json").write_text(json.dumps(dict(checks=checks,layout=metrics,errors=errors,
                input=("mobile WebKit" if WEBKIT else "mobile Chrome")+" / local desktop Chrome / synthetic camera pair"),indent=2,ensure_ascii=False),encoding="utf8")
        except Exception:
            print("PC",pc.locator("body").inner_text()[:480],flush=True)
            print("PHONE",ph.locator("body").inner_text()[:480],flush=True)
            capture(ph,"error")
            pc.screenshot(path=str(DIR/"pc-error.png"),mask=[pc.locator(".phone-invite")],timeout=25000)
            raise
        finally:
            if WEBKIT:client.close()
            b.close()
            server.shutdown()
            server.server_close()


if __name__=="__main__":
    run()
