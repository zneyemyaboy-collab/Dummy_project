"""在同一隔离浏览器实例中交叉测量时间轴的刷新间隔，不访问硬件或真实用户会话。"""
import sys,os,time,threading,statistics,json,math
from show_ui import ROOT,OUT,open_page,browser,sync_playwright
sys.path.insert(0,str(ROOT))
from dummy_studio.server import LocalServer

def measure(keys):
    s=LocalServer(0)
    th=threading.Thread(target=s.serve_forever,daemon=True);th.start()
    results=[]
    try:
        with sync_playwright() as pw:
            b=browser(pw)
            ctx=b.new_context(viewport=dict(width=1202,height=754),locale="zh-CN",device_scale_factor=1.25)
            try:
                for k in keys:
                    url=s.url+("?"+k if k else "")
                    page=open_page(ctx,url)
                    page.locator('.trace').wait_for()
                    page.wait_for_timeout(500)
                    size=page.evaluate("""()=>{const canvas=document.querySelector("canvas"),gl=canvas.getContext("webgl2");
                       const ext=gl.getExtension("WEBGL_debug_renderer_info");
                       return [canvas.width,canvas.height,ext?gl.getParameter(ext.UNMASKED_RENDERER_WEBGL):'WebGL2']}""")
                    page.locator(".play").click()
                    page.mouse.move(950,100)
                    sample=page.evaluate("""async()=>{
                      await new Promise(resolve=>setTimeout(resolve,625));
                      let stamps=[],old=null;
                      const el=document.querySelector('.track');
                      const mo=new MutationObserver(()=>{
                        const pos=el.getAttribute('aria-valuenow');
                        if(pos!==old){stamps.push(performance.now());old=pos}
                      });
                      mo.observe(el,{attributes:true,attributeFilter:['aria-valuenow']});
                      await new Promise(resolve=>setTimeout(resolve,4000));mo.disconnect();
                      return stamps
                    }""")
                    page.close()
                    vals=[b-a for a,b in zip(sample,sample[1:])]
                    assert len(vals)>5
                    row=dict(variant=k or "default",viewport=[1202,754],pixels=size[:2],renderer=size[2],samples=len(sample),
                        hz=round(1000/statistics.mean(vals),2),p50_ms=round(statistics.median(vals),2),p95_ms=round(sorted(vals)[math.ceil(.95*len(vals))-1],2),max_ms=round(max(vals),2))
                    results.append(row)
                    print(k,row["samples"],row["hz"],row["p50_ms"],row["p95_ms"],row["max_ms"],flush=True)
            finally:b.close()
    finally:s.shutdown();s.server_close()
    return results

if __name__=="__main__":
    report=measure(["","fineShadows=1","fineShadows=1",""] if "--study" in sys.argv else ["",""])
    dest="build/shadow-study.json" if "--study" in sys.argv else "review/frame-intervals.json"
    (ROOT/dest).write_text(json.dumps(dict(method="Chrome local simulation, 4 seconds per run, timeline updates",runs=report),indent=2),encoding="utf8")
