"""用两个隔离的浏览器页面统计真实控件发出消息到电脑回报新姿态的时间，不含屏幕绘制。"""
from __future__ import annotations
import json
import math
import os
import statistics
import sys
import threading

from show_ui import ROOT, OUT, browser, sync_playwright
sys.path.insert(0, str(ROOT))
from dummy_studio.server import LocalServer
from dummy_studio.phone import interfaces

HOOK = """()=>{
  const Base=WebSocket;
  window.samples=[];
  window.pings=[];
  window.rejected=0;
  window.waiting=new Map();
  window.acked=0;
  window.gaps=[];
  let lastFrame=0;
  const frame=t=>{if(lastFrame&&t>lastFrame)gaps.push(t-lastFrame);lastFrame=t;requestAnimationFrame(frame)};
  requestAnimationFrame(frame);
  window.WebSocket=class extends Base{
    constructor(...args){
      super(...args);
      if(!this.url.endsWith('/control'))return;
      this.addEventListener('message',e=>{
        const now=performance.now(),msg=JSON.parse(e.data);
        if(msg.type==='pong')pings.push(now-msg.sent);
        if(msg.type==='reject')++window.rejected;
        if(msg.type!=='state')return;
        const a=waiting.get(msg.ack);
        if(a&&a.val===msg.pt.q[0]){
          samples.push(now-a.t);
          waiting.delete(msg.ack);
          window.acked=msg.ack;
        }
      })
    }
    send(data){
      if(this.url.endsWith('/control')){
        const x=JSON.parse(data);
        if(x.type==='command'&&x.action==='axis')waiting.set(x.id,{t:performance.now(),val:x.value});
      }
      return super.send(data);
    }
  }
}"""

RUN = """async n=>{
 const wait=t=>new Promise(r=>setTimeout(r,t));
 const sample=async count=>{
   for(let i=0;i<count;i++){
     const start=performance.now(),len=samples.length;
     document.querySelector(i%2?'[aria-label="J1 减少"]':'[aria-label="J1 增加"]').click();
     while(samples.length===len&&performance.now()-start<850)await wait(1);
     if(samples.length===len)throw Error('no matching acknowledgement at '+i);
     await wait(Math.max(0,33-(performance.now()-start)));
   }
 };
 await sample(10);
 window.samples=[];window.pings=[];window.gaps=[];
 await sample(n);
 return {edits:samples,ping:pings,gaps,missing:waiting.size,rejected};
}"""

def stats(values):
    data = sorted(values)
    return dict(n=len(data), median=round(statistics.median(data),2),
                p95=round(data[math.ceil(.95*len(data))-1],2), worst=round(data[-1],2))


def measure():
    host = LocalServer(0)
    thread = threading.Thread(target=host.serve_forever, daemon=True)
    thread.start()
    lan = "--lan" in sys.argv
    webkit = "--webkit" in sys.argv
    if webkit and (ROOT/"build/mobile-browsers").exists():
        os.environ.setdefault("PLAYWRIGHT_BROWSERS_PATH",str(ROOT/"build/mobile-browsers"))
    try:
        with sync_playwright() as pw:
            b = browser(pw)
            client = pw.webkit.launch(headless=True) if webkit else b
            desk = b.new_page(viewport={"width":1440,"height":900},locale="zh-CN")
            phone = client.new_page(viewport={"width":844,"height":390}, device_scale_factor=2, has_touch=True,
                               is_mobile=True, locale="zh-CN")
            phone.add_init_script("("+HOOK+")()")
            desk.goto(host.url,wait_until="domcontentloaded")
            desk.locator('body[data-ready=yes]').wait_for(timeout=60000)
            desk.locator(".knot").first.wait_for()
            print("desktop ready",flush=True)
            desk.get_by_role("button",name="手机同步").click()
            desk.locator("#phone-network").select_option(interfaces()[0]["address"] if lan else "127.0.0.1")
            desk.locator(".phone-check input").first.uncheck()
            with desk.expect_response(lambda r:r.url.endswith("/api/phone/start")) as response:
                desk.get_by_role("button",name="开启配对").click()
            auth=response.value.json()
            phone.goto(auth["url"], wait_until="domcontentloaded")
            phone.get_by_label("配对码").fill(auth["pin"])
            phone.get_by_role("button",name="连接",exact=True).tap()
            phone.locator("body[data-ready=yes]").wait_for(timeout=45000)
            phone.locator(".view canvas").wait_for(state="visible",timeout=20000)
            phone.wait_for_timeout(900)
            print("phone ready, PIN accepted",flush=True)
            assert host.studio.observation.proc is None
            renderer=phone.evaluate("""()=>{
              const c=document.querySelector('.view canvas');
              if(!c)throw Error(document.body.innerText.slice(0,120));
              const gl=c.getContext('webgl2');
              return {renderer:gl?gl.getParameter(gl.RENDERER):'software',width:c.width,height:c.height}
            }""")
            print(renderer,flush=True)
            if "--diagnose" in sys.argv:
                phone.wait_for_timeout(2600)
                print("idle ping",phone.evaluate("window.pings"),flush=True)
                first=phone.evaluate(RUN,40)
                print("standard",stats(first["edits"]),stats(first["gaps"]),flush=True)
                phone.evaluate("""()=>{
                  const proto=WebGL2RenderingContext.prototype;
                  proto.drawElements=()=>{};proto.drawArrays=()=>{};
                }""")
                empty=phone.evaluate(RUN,40)
                print("skip geometry",stats(empty["edits"]),stats(empty["gaps"]),flush=True)
                return
            result = phone.evaluate(RUN,100)
            assert result["rejected"]==result["missing"]==0
            report=dict(environment=("One Windows PC / Chrome + mobile WebKit / no physical handset" if webkit else
                                     "One Windows PC / two Chrome contexts / no physical handset"),
                        transport="private interface self-test" if lan else "loopback",
                        measurement="Browser send to matching changed desktop state received, excluding paint",
                        render=renderer,control_ms=stats(result["edits"]),heartbeat_ms=stats(result["ping"]),
                        animation_frame_ms=stats(result["gaps"]),
                        missing=result["missing"],rejected=result["rejected"])
            print(json.dumps(report,indent=2),flush=True)
            output=OUT/("phone-webkit" if webkit else "phone")
            output.mkdir(exist_ok=True)
            (output/("timing_lan.json" if lan else "timing.json")).write_text(json.dumps(report,indent=2),"utf8")
            desk.locator(".phone-open").click()
            desk.get_by_text("结束同步",exact=True).click()
            phone.locator(".gate").wait_for()
            if webkit:client.close()
            b.close()
    finally:
        host.shutdown()
        host.server_close()

if __name__=="__main__":
    measure()
