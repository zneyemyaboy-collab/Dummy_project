"""独立本机浏览器，验证竖屏扫码、屏幕安全边距、迟到报文、断线恢复与双端编辑冲突。"""
from __future__ import annotations
import json
import threading
from show_ui import ROOT, OUT, browser, sync_playwright
from check_phone_ui import LocalServer

# 仅在测试进程模拟卡住的发送、响应迟到和网络断流。不改控制器实现。
SHIM = r"""(()=>{
 const Base=window.WebSocket;
 window.dropNow=()=>{};
 window.delayNext=0;
 window.notices=[];
 window.WebSocket=class extends Base{
   constructor(...args){
     super(...args);
     if(!this.url.endsWith('/control'))return;
     window.dropNow=()=>this.close(4001,'connection lost');
     this.addEventListener('message',e=>{
       const p=JSON.parse(e.data);
       if(p.type==='reject')notices.push(p.message);
     });
   }
   send(payload){
     if(this.url.endsWith('/control')&&window.delayNext&&JSON.parse(payload).type==='command'){
       const wait=window.delayNext;window.delayNext=0;
       setTimeout(()=>{if(this.readyState===1)super.send(payload)},wait);return;
     }
     return super.send(payload)
   }
 };
})()"""

OUT_DIR=OUT/"phone"
OUT_DIR.mkdir(exist_ok=True,parents=True)


def run():
    checked=[]
    errors=[]
    def ok(name,cond):
        if not cond:raise AssertionError(name)
        print("PASS",name,flush=True)
        checked.append(name)
    def btn(p,name):
        return p.get_by_role("button",name=name,exact=True)
    def axis(p):
        return float(p.locator('[aria-label="J1 角度"]').input_value())
    def capture(name):
        phone.screenshot(path=str(OUT_DIR/(name+".png")),timeout=30000)
    s=LocalServer(0)
    bg=threading.Thread(target=s.serve_forever,daemon=True);bg.start()
    try:
        with sync_playwright() as pw:
            b=browser(pw)
            p=b.new_page(viewport={"width":1400,"height":835},locale="zh-CN")
            ctx=b.new_context(viewport={"width":390,"height":844},has_touch=True,is_mobile=True,device_scale_factor=2,locale="zh-CN")
            phone=ctx.new_page()
            phone.add_init_script(SHIM)
            phone.on("pageerror",lambda e:errors.append(str(e)))
            p.on("pageerror",lambda e:errors.append(str(e)))
            try:
                p.goto(s.url,wait_until="domcontentloaded")
                p.locator("body[data-ready=yes]").wait_for(timeout=45000)
                p.locator(".knot").nth(3).wait_for()
                s.phone.handle("show",{})
                p.locator("#phone-network").select_option("127.0.0.1")
                p.locator(".phone-check input").first.uncheck()
                with p.expect_response(lambda r:r.url.endswith("/api/phone/start")) as response:
                    btn(p,"开启配对").click()
                initial=response.value.json()
                phone.goto(initial["url"]+"#"+initial["invite"],wait_until="domcontentloaded")
                phone.locator(".portrait").wait_for()
                ok("initial portrait pairing",phone.locator(".portrait").is_visible())
                phone.set_viewport_size({"width":844,"height":390})
                phone.locator("body[data-ready=yes]").wait_for(timeout=35000)
                phone.evaluate("""()=>{const s=document.documentElement.style;
                    s.setProperty('--left','47px');s.setProperty('--right','47px');s.setProperty('--bottom','21px')}""")
                phone.wait_for_timeout(380)
                ok("rotating after pairing renders canvas",phone.locator(".view canvas").evaluate("e=>e.width>300&&e.height>200"))
                capture("safe-area")
                ok("controls respect phone cutouts",phone.evaluate("""()=>[...document.querySelectorAll('.controller button,.controller input')].filter(e=>e.offsetWidth).every(e=>{
                    const a=e.getBoundingClientRect();return a.left>=47&&a.right<=innerWidth-47.0+1&&a.bottom<=innerHeight-21+1
                })"""))
                cdp=ctx.new_cdp_session(phone)
                rect=btn(phone,"J1 增加").bounding_box()
                cdp.send("Input.dispatchTouchEvent",dict(type="touchStart",touchPoints=[dict(id=1,
                    x=rect["x"]+rect["width"]/2,y=rect["y"]+rect["height"]/2)]))
                phone.wait_for_timeout(600)
                cdp.send("Input.dispatchTouchEvent",dict(type="touchCancel",touchPoints=[]))
                cdp.detach()
                phone.wait_for_timeout(320)
                a=axis(p)
                phone.wait_for_timeout(400)
                ok("hold repeats and pointercancel stops",a>=2 and a==axis(p))
                phone.evaluate("window.delayNext=760")
                btn(phone,"J1 增加").tap()
                phone.wait_for_function("()=>window.notices.some(n=>n.includes('过期'))")
                phone.wait_for_timeout(240)
                ok("stale update rejected and optimistic value reconciled",axis(p)==a and
                   float(phone.locator(".axis-list b").first.inner_text().strip("°"))==a)
                phone.evaluate("window.dropNow()")
                p.locator(".phone-open.waiting").wait_for(timeout=4000)
                ok("offline controls withdrawn",phone.locator(".axis-list").count()==0)
                field=p.locator('[aria-label="J1 角度"]')
                field.fill("18");field.press("Enter")
                p.locator(".phone-open.connected").wait_for()
                phone.locator('body[data-ready=yes]').wait_for(timeout=25000)
                phone.wait_for_function("""()=>parseFloat(document.querySelector('.axis-list b')?.textContent)===18""")
                ok("reconnect uses latest desktop pose",axis(p)==18)
                btn(phone,"恢复所选点位").tap()
                btn(phone,"示教").tap()
                phone.locator(".points button").nth(3).wait_for()
                btn(phone,"删除点位").tap()
                phone.evaluate("window.delayNext=385")
                btn(phone,"确认删除").tap()
                p.locator(".seq-list button.pick").nth(1).click()
                phone.wait_for_function("()=>window.notices.some(n=>n.includes('点位已变化')||n.includes('过期'))")
                ok("concurrent selection prevents wrong-point deletion",p.locator(".item").count()==4 and
                   p.locator(".item.selected b").first.inner_text()=="P02")
                btn(phone,"关节").tap()
                phone.locator(".axis-list").wait_for()
                btn(phone,"连接详情").tap()
                ok("camera opt-out visible",phone.locator(".network").get_by_text("未开启画面分享",exact=False).count()==1)
                btn(phone,"结束同步").tap()
                phone.locator(".gate").wait_for()
                p.locator(".phone-open.idle").wait_for()
                room=s.phone.room
                if room:room.thread.join(3)
                ok("phone leave ends service",not s.phone.handle("options",{})["busy"])
                coordinates={}
                for width in [1520,1370,1280,1202,1152,1100,1024,960,850]:
                    p.set_viewport_size(dict(width=width,height=754))
                    p.wait_for_timeout(125)
                    layout=p.evaluate("""()=>{
                      const list=['.brand-group','header nav','.header-actions'].map(k=>document.querySelector(k).getBoundingClientRect());
                      return [list[1].left-list[0].right,list[2].left-list[1].right,innerWidth-list[2].right]
                    }""")
                    coordinates[width]=layout
                    if min(layout)<-1:
                        p.screenshot(path=str(OUT_DIR/("header-%d.png"%width)))
                print(coordinates,flush=True)
                ok("desktop header 850 to 1520",min(min(v) for v in coordinates.values())>-1)
                ok("no hardware, ROS or script exceptions",not errors and s.studio.observation.proc is None and s.studio.planner.phase=="idle")
                (OUT_DIR/"resilience.json").write_text(json.dumps(dict(checks=checked,header_gaps=coordinates),indent=2),"utf8")
            except Exception:
                capture("resilience-error")
                print(phone.locator("body").inner_text()[:320],errors,flush=True)
                raise
            finally:
                b.close()
    finally:
        s.shutdown();s.server_close()


if __name__=="__main__":run()
