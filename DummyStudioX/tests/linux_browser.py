"""在已部署工作区用隔离的 Firefox 配置验证界面，所有测试资源只在 127.0.0.1 提供。"""
from pathlib import Path
import json,sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
from deploy_ubuntu import guest

PROBE=r'''
let n=0, done=false;
const timer=setInterval(()=>{
  ++n;
  const ready=document.body.dataset.ready==='yes';
  const failed=document.body.innerText.includes('加载失败');
  if((ready && document.querySelector('.ticks em'))||failed||n>200){
    clearInterval(timer);
    setTimeout(async()=>{
      const canvas=document.querySelector('canvas');
      let nonempty=null;
      if(canvas?.dataset.mode==='software'){
        const c=canvas.getContext('2d'),img=c.getImageData(0,0,canvas.width,canvas.height);
        let k=0;
        for(let i=3;i<img.data.length;i+=64){if(img.data[i]>128)k++;}
        nonempty=k;
      }
      let joints=[...document.querySelectorAll('.joint input[role="spinbutton"]')].map(e=>e.value);
      const view={ready,failed,nonempty,render:canvas?.dataset.mode||'webgl',width:canvas?.width||0,
                  height:canvas?.height||0,joints,title:document.title,driver:navigator.userAgent,
                  theme:document.documentElement.dataset.theme,stepKeys:document.querySelectorAll(".jog").length,
                  trace:!!document.querySelector(".trace"),showAngle:!!document.querySelector(".tool-callout"),
                  timeline:document.querySelector('.timecode')?.textContent||'',
                  reason:document.querySelector('.stage-loading')?.textContent||''};
      const pause=ms=>new Promise(resolve=>setTimeout(resolve,ms));
      const nav=Array.from(document.querySelectorAll("nav button")).find(b=>b.textContent.includes("观测"));
      if(nav){
        nav.click();
        await pause(600);
        view.usb_disabled=Array.from(document.querySelectorAll(".ob-actions button")).filter(b=>b.disabled).length;
        const play=document.querySelector(".history-card button");
        if(play && !play.disabled){
          play.click();
          await pause(1300);
          view.recorded_axes=document.querySelectorAll(".obs-table tbody tr").length;
          view.last_record_index=document.querySelector(".record-chart input")?.max;
          view.record_label=document.querySelector(".live-tag")?.textContent;
        }
      }
      const text=(sel,n)=>Array.from(document.querySelectorAll(sel)).find(b=>b.textContent.trim()===n);
      async function waitFor(fn,n=90) {
        for(let i=0;i<n;i++){const result=fn();if(result)return result;await pause(160)}
        throw Error("界面等待超时 "+document.querySelector(".bench-error")?.textContent);
      }
      const press=async n=>(await waitFor(()=>{const el=text('.bench-panel button',n);return el&&!el.disabled&&el})).click();
      try{
        text("nav button","试验台").click();
        await waitFor(()=>document.querySelector(".bench-verdict"));
        const picker=document.querySelector('select[aria-label="轨迹来源"]');
        picker.value="moveit";picker.dispatchEvent(new Event("change",{bubbles:true}));
        await press("进入虚拟控制");
        await press("装载虚拟起点");await pause(200);
        await press("唤醒");await press("使能");await press("模拟执行");
        const result=await waitFor(()=>document.querySelector(".bench-receipt"));
        view.bench=result.textContent;
        await press("实验室");
        await press("平移");
        await pause(360);
        view.mujoco=document.querySelector(".bench-verdict")?.textContent;
        await press("顶视复核");
        await waitFor(()=>document.querySelector(".plane-lab"));
        view.markers=document.querySelectorAll('.plane-lab g').length;
        text("nav button","调姿").click();
        await pause(300);
      }catch(err){view.lab_error=String(err)}
      await fetch('/qa.done',{method:'POST',body:JSON.stringify(view)});
    },1800)
  }
},350);
'''
PY=r'''
import sys, os, tempfile, threading, time, json, shutil, signal, subprocess
from pathlib import Path
root=Path.home()/"DummyStudioX"
os.chdir(root)
sys.path.insert(0,str(root))
os.environ["OPENBLAS_NUM_THREADS"]="1"
from dummy_studio.server import Handler,LocalServer,STATIC
script=__SCRIPT__.encode()
gate=threading.Event()
report={}
class Probe(Handler):
    def do_GET(self):
        if self.path=="/":
            html=(STATIC/"index.html").read_bytes().replace(b"</body>",b'<script src="/qa.js"></script></body>')
            return self.respond(200,html,"text/html;charset=utf-8")
        if self.path=="/qa.js":
            return self.respond(200,script,"application/javascript")
        return super().do_GET()
    def do_POST(self):
        if self.path=="/qa.done" and self.same_host():
            report.update(json.loads(self.rfile.read(min(3000,int(self.headers.get("Content-Length","0"))))))
            self.respond(200,{"ok":True});gate.set()
            return
        return super().do_POST()
s=LocalServer(0)
def denied(*args,**kwargs):
    raise AssertionError("Only the isolated simulation is available here")
s.studio.observation._launch=denied
s.studio.planner.start=denied
s.RequestHandlerClass=Probe
th=threading.Thread(target=s.serve_forever,daemon=True)
th.start()
try:
    with tempfile.TemporaryDirectory(prefix="firefox-qa-",dir=root) as dest, tempfile.TemporaryFile() as log:
        cmd=[shutil.which("firefox"),"--no-remote","--profile",dest,"--headless","--width","1200","--height","760",s.url]
        process=subprocess.Popen(cmd,stdout=log,stderr=log,start_new_session=True,stdin=subprocess.DEVNULL)
        try:
            end=time.monotonic()+148
            while process.poll() is None and not gate.wait(.5) and time.monotonic()<end: pass
            if not gate.is_set():
                log.seek(0)
                print("Firefox did not finish",process.poll(),log.read()[-1100:].decode("utf-8","replace"),file=sys.stderr)
            else:
                print(json.dumps(report),flush=True)
        finally:
            if process.poll() is None:
                os.killpg(process.pid,signal.SIGTERM)
                try: process.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid,signal.SIGKILL);process.wait(timeout=8)
finally:
    s.shutdown()
    s.server_close()
assert report.get("ready") and len(report.get("joints",[]))==6 and report.get("width",0)>10
assert report.get("recorded_axes")==6 and report.get("last_record_index")=="192" and report.get("usb_disabled")==2
assert report.get("theme")=="night" and report.get("stepKeys")==14 and report.get("trace") and report.get("showAngle")
assert "执行通过" in report.get("bench","") and report.get("markers")==28 and "MuJoCo" in report.get("mujoco",""),report
'''
if __name__=="__main__":
    r=guest(PY.replace("__SCRIPT__",repr(PROBE)),timeout=180)
    result=json.loads(r.stdout)
    print(result)
    (ROOT/"review/ubuntu_gui.json").write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding="utf8")
