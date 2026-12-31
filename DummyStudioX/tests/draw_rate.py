"""在隔离的 Chrome 中度量重绘频率；整个测试只运行本地预演。"""
import json,os,sys,time,statistics,threading
from show_ui import ROOT,OUT,browser,open_page,sync_playwright
sys.path.insert(0,str(ROOT))
from dummy_studio.server import LocalServer

def run():
    server=LocalServer(0)
    thread=threading.Thread(target=server.serve_forever,daemon=True)
    thread.start()
    result={}
    with sync_playwright() as pw:
        b=browser(pw)
        ctx=b.new_context(viewport={"width":1200,"height":755},device_scale_factor=1.25)
        try:
            pg=open_page(ctx,server.url)
            pg.wait_for_timeout(600)
            pg.evaluate("""()=>{
              const c=document.querySelector('.viewport canvas'), gl=c.getContext('webgl2');
              const ledger=window.renderProbe={gl:!!gl, width:c.width,height:c.height, draws:[],ui:[],n:0,poly:0};
              if(gl){
                const ext=gl.getExtension('WEBGL_debug_renderer_info');
                ledger.renderer=ext?gl.getParameter(ext.UNMASKED_RENDERER_WEBGL):'WebGL2';
                const old=gl.drawElements.bind(gl);
                gl.drawElements=(...a)=>{if(gl.getParameter(gl.FRAMEBUFFER_BINDING)==null)ledger.draws.push(performance.now());ledger.n++;ledger.poly+=a[1]/3;return old(...a)}
              }
              const marks=new MutationObserver(()=>ledger.ui.push(performance.now()));
              marks.observe(document.querySelector('.track'),{attributes:true,attributeFilter:['aria-valuenow']})
            }""")
            for mode in ['full','light']:
                if mode=='light':
                    pg.get_by_role("button",name="视图图层").click()
                    pg.get_by_role("button",name="运动时简化网格").click()
                    pg.mouse.click(460,175)
                pg.locator(".play").click()
                pg.wait_for_timeout(900)
                pg.evaluate("()=>{let p=window.renderProbe;p.draws=[];p.ui=[];p.n=0;p.poly=0}")
                pg.wait_for_timeout(3500)
                data=pg.evaluate('()=>window.renderProbe')
                pg.locator(".play").click()
                for key in ['draws','ui']:
                    ts=data.pop(key)
                    if len(ts)<2:continue
                    times=[b-a for a,b in zip(ts,ts[1:])]
                    data[key]=dict(samples=len(ts),hz=round(1000/statistics.mean(times),1),median=round(statistics.median(times),1),
                        p95=round(sorted(times)[int(.95*len(times))],1))
                print(mode,data,flush=True)
                result[mode]=data
                pg.get_by_label("跳到点位 1").click()
                pg.wait_for_timeout(450)
            target=sys.argv[1] if len(sys.argv)>1 else 'measure'
            (ROOT/("build/"+target+".json")).write_text(json.dumps(result,indent=2),encoding='utf8')
        finally:b.close();server.shutdown();server.server_close()
if __name__=="__main__":run()
