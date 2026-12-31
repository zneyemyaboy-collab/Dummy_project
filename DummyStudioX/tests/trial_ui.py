"""在一次性浏览器会话里验收离线试验台。显式禁止访问采集与 ROS，使用随机环回端口。"""
from __future__ import annotations
from show_ui import ROOT,OUT,browser,open_page,sync_playwright
from pathlib import Path
import os,sys,threading,json,math,time
sys.path.insert(0,str(ROOT))
from dummy_studio.server import LocalServer

def run(compact=False):
    service=LocalServer(0)
    devices=[];good=[];errors=[];dims={}
    def no(*args,**kwargs):
        devices.append(str(args)[:30])
        raise RuntimeError("No external resources in bench UI QA")
    service.studio.observation._launch=no
    service.studio.planner.start=no
    bg=threading.Thread(target=service.serve_forever,daemon=True);bg.start()
    def check(name,ok):
        if not ok:raise AssertionError(name)
        good.append(name);print("PASS",name,flush=True)
    try:
        with sync_playwright() as pw:
            b=browser(pw);ctx=b.new_context(viewport=dict(width=1500,height=900),locale="zh-CN",accept_downloads=True)
            pg=open_page(ctx,service.url)
            pg.set_default_timeout(18000)
            pg.on("pageerror",lambda e:errors.append(str(e)))
            def btn(n):return pg.get_by_role("button",name=n,exact=True)
            def nav(n):pg.locator("nav").get_by_text(n,exact=True).click()
            def choose(n,v):
                pg.get_by_label(n,exact=True).select_option(value=v)
            def shot(name,delay=470):
                pg.wait_for_timeout(delay)
                pg.screenshot(path=str(OUT/("trial-"+name+".png")),timeout=40000,animations="disabled")
            def phase(p):pg.locator('.bench-device em[data-state="'+p+'"]').wait_for()
            def size(name,w,h):
                pg.set_viewport_size({"width":w,"height":h});pg.wait_for_timeout(340)
                result=pg.evaluate("""() => {
                  const list={};
                  for (const sel of ['header','nav','.bench-chart','.bench-scroll','.bench-foot','.bench-transport','.bench-tabs','.bench-panel','.bench-curve','.bench-figures','.bench-power','.bench-mae']) {
                    const el=document.querySelector(sel);if(!el)continue;
                    list[sel]=[el.clientWidth,el.clientHeight,el.scrollWidth-el.clientWidth,el.scrollHeight-el.clientHeight]
                  }
                  const nodes=['.brand-group','nav','.header-actions'].map(q=>document.querySelector(q).getBoundingClientRect());
                  return {list,wide:document.documentElement.scrollWidth-window.innerWidth,
                    overlap:nodes.some((r,i)=>nodes.slice(0,i).some(n=>Math.min(r.right,n.right)-Math.max(r.left,n.left)>1&&Math.min(r.bottom,n.bottom)-Math.max(r.top,n.top)>1))};
                }""")
                dims[name]=result
                print(name,json.dumps(result),flush=True)
                shot(name,300)
            try:
                pg.locator('.trace').wait_for()
                original=pg.evaluate("localStorage.getItem('dummy.studio.x.project.v1')")
                pg.keyboard.press("w")
                pg.wait_for_timeout(570)
                nav("试验台");pg.locator(".bench-verdict").wait_for()
                check("default program is independently audited",pg.locator(".bench-verdict.block").count()==1)
                shot("audit")
                btn("一键自检").click()
                pg.locator(".gate-summary.verified").wait_for(timeout=33000)
                check("in-app diagnostics",pg.locator(".gate-sheet .valid").count()==10)
                shot("diagnostics")
                btn("回到试验台").click()
                btn("真机前复核").click()
                check("archived startup validation",pg.locator(".gate-sheet tbody tr").count()==6 and "141 / 141" in pg.locator(".gate-summary").inner_text())
                shot("gate")
                btn("回位故障测试").click()
                check("latched return faults",pg.locator(".gate-sheet .valid").count()==6)
                pg.keyboard.press("Escape")
                pg.locator(".gate-sheet").wait_for(state="hidden")
                pg.locator(".bench-list>div").first.locator("button").last.click()
                check("peak seek",float(pg.locator(".bench-plot").get_attribute("aria-valuenow"))>0)
                choose("轨迹来源","detour")
                pg.get_by_text("11 项未通过",exact=True).wait_for()
                check("obstacle replay J4 is reported","J4" in pg.locator(".bench-verdict").inner_text())
                shot("detour")
                choose("轨迹来源","fast")
                pg.locator(".bench-primary").filter(has_text="仅降速").click()
                btn("进入虚拟控制").wait_for()
                check("retime works",pg.locator(".bench-verdict.pass").count()==1)
                choose("轨迹来源","cycle")
                btn("进入虚拟控制").click()
                phase("sleep")
                check("cold buttons",not btn("模拟执行").is_enabled() and not btn("使能").is_enabled())
                btn("装载虚拟起点").click();btn("唤醒").click();phase("idle");btn("使能").click();phase("ready")
                btn("模拟执行").click();phase("running");pg.wait_for_timeout(1840);shot("running",80)
                phase("ready")
                check("confirmed success","执行通过" in pg.locator(".bench-receipt").inner_text())
                btn("误差").click();shot("success")
                with pg.expect_download() as out:btn("导出台架记录 JSON").click()
                payload=json.loads(Path(out.value.path()).read_text(encoding="utf-8-sig"))
                check("JSON trace",payload["data"]["receipt"]["confirmed"] and len(payload["data"]["trace"])>220)
                with pg.expect_download() as out:btn("导出样本 CSV").click()
                text=Path(out.value.path()).read_text(encoding="utf-8-sig")
                check("CSV target and feedback",len(text.splitlines())>220 and "comparison_J6_deg" in text.splitlines()[0])
                btn("上一采样").click()
                check("trace locks virtual start",not btn("模拟执行").is_enabled())
                btn("退出记录回放").click();btn("模拟执行").click();phase("running")
                pg.wait_for_timeout(380);btn("停止").click()
                pg.locator(".bench-receipt").filter(has_text="已取消").wait_for()
                check("stop ends run",True)
                btn("失能").click();btn("装载虚拟起点").click();btn("使能").click()
                choose("故障注入","freeze")
                btn("模拟执行").click();phase("fault")
                check("frozen feedback trips","反馈停滞" in pg.locator(".bench-receipt").inner_text())
                shot("freeze")
                btn("复位").click();phase("idle")
                check("reset leaves model disabled",not btn("模拟执行").is_enabled())
                btn("装载虚拟起点").click();btn("使能").click()
                btn("J2 负向点动").click();phase("ready")
                pg.locator(".bench-receipt.pass").wait_for()
                check("jog",True)
                btn("张开").click();pg.get_by_text("开口 55 mm",exact=True).wait_for()
                check("gap invalidates previous start",not btn("模拟执行").is_enabled())
                btn("标准").click();btn("返回台架起点").click();phase("ready")
                btn("虚拟急停").click();phase("locked")
                check("locked out",not btn("J2 负向点动").is_enabled())
                btn("复位").click();btn("休眠").click();phase("sleep")
                btn("实验室").click();pg.locator(".bench-force").wait_for()
                btn("平移").click()
                shot("physics")
                btn("抓取特写").click()
                shot("closeup",800)
                choose("实验组","2");btn("平移").click()
                pg.wait_for_timeout(500)
                check("preserve closeup across control cases",btn("整机视角").is_visible())
                choose("实验组","0");btn("平移").click()
                btn("整机视角").click()
                check("physics dual contact",all(float(v.split()[0])>2 for v in pg.locator(".bench-force em").all_text_contents()[:2]))
                choose("实验组","1");btn("平移").click()
                check("open control group","留在原位" in pg.locator(".bench-verdict").inner_text())
                choose("实验组","2");btn("平移").click()
                check("slip control group","滑落" in pg.locator(".bench-verdict").inner_text())
                if btn("重新仿真").count():
                    choose("接触方式","grip")
                    pg.get_by_label("方块质量").focus();pg.keyboard.press("ArrowRight")
                    btn("重新仿真").click()
                    pg.locator(".bench-verdict.pass").wait_for(timeout=40000)
                    check("dynamic re-simulation","36 g" in pg.locator(".bench-group").first.inner_text())
                choose("实验组","0");btn("平移").click()
                if not compact:
                    for w,h in [(1202,754),(1280,720),(1010,695),(914,685),(780,680),(390,840),(1536,960)]:
                        size("physics-"+str(w),w,h)
                    btn("切换亮色").click();shot("day");btn("切换深色").click()
                btn("顶视复核").click();pg.locator(".plane-lab svg[aria-label]").wait_for()
                pg.locator(".bench-strip button").last.click()
                check("AprilTag validation","08" in pg.locator(".plane-title").inner_text())
                shot("plane")
                btn("分段回收").click();pg.locator(".bench-recovery").last.click()
                check("staged replay",float(pg.locator(".bench-plot").get_attribute("aria-valuenow"))>1.)
                shot("recovery")
                btn("ACT 对比").click();pg.locator(".bench-mae").wait_for()
                choose("验证片段","6")
                if pg.get_by_label("预测方式").count():choose("预测方式","direct")
                btn("播放回放").click();pg.wait_for_timeout(2400);btn("暂停回放").click()
                check("policy comparison",float(pg.locator(".bench-plot").get_attribute("aria-valuenow"))>0)
                shot("policy")
                btn("轨迹预检").click()
                choose("轨迹来源","moveit")
                btn("进入虚拟控制").click();btn("装载虚拟起点").click();btn("唤醒").click();btn("使能").click()
                choose("故障注入","none");btn("模拟执行").click()
                pg.locator(".bench-receipt.pass").wait_for()
                check("MoveIt offline small motion",True)
                nav("调姿")
                pg.locator(".trace").wait_for()
                pg.wait_for_timeout(350)
                check("isolation",not service.studio.bench.clients and not devices)
                check("original view restored","腕部特写" in pg.locator(".view-name").inner_text())
                check("project remained unchanged",original==pg.evaluate("localStorage.getItem('dummy.studio.x.project.v1')"))
                check("no JS errors",not errors)
                for k,d in dims.items():
                    check("layout "+k,not d["overlap"] and d["wide"]<=1 and max(v[2] for v in d["list"].values())<=1)
            except BaseException:
                print("FAIL",pg.locator("body").inner_text()[:1000],errors,flush=True)
                shot("failure");raise
            finally:
                (OUT/"trial-ui.json").write_text(json.dumps(dict(checks=good,errors=errors,dims=dims),ensure_ascii=False,indent=2),encoding="utf-8")
                ctx.close();b.close()
    finally:
        service.shutdown();service.server_close()
    print("complete",len(good),flush=True)
if __name__=="__main__":run("--compact" in sys.argv)
