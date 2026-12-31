"""仅使用独立窗口与回环服务验证菜单接线、零自动启动以及现场规划存档的可移植性。"""
from __future__ import annotations
from show_ui import ROOT,OUT,browser,open_page,sync_playwright
import json,sys,threading
sys.path.insert(0,str(ROOT))
from dummy_studio.server import LocalServer

def run():
    server=LocalServer(0)
    worker=threading.Thread(target=server.serve_forever,daemon=True)
    calls=[];errors=[];evidence={}
    def denied(*a,**kw):raise AssertionError("physical or external access is not part of this test")
    server.studio.observation._launch=denied
    planner=server.studio.planner
    def simulated_response(*,attach=None):
        calls.append(attach)
        if attach is not True:raise AssertionError("automatic startup was attempted")
        planner.phase="ready";planner.attach_only=True
        planner.note="已连接现有 Ubuntu。断开只会停止本次规划进程，不会关闭虚拟机。"
        return planner.status()
    planner.start=simulated_response
    worker.start()
    try:
        with sync_playwright() as pw:
            b=browser(pw)
            try:
                ctx=b.new_context(viewport=dict(width=1290,height=810),locale="zh-CN")
                pg=open_page(ctx,server.url)
                pg.set_default_timeout(22000)
                pg.on("pageerror",lambda e:errors.append(str(e)))
                def btn(n):return pg.get_by_role("button",name=n,exact=True)
                def nav(n):pg.locator("nav").get_by_text(n,exact=True).click()
                def panel():pg.locator(".ros-switch").click()
                pg.locator(".trace").wait_for()
                panel()
                assert btn("启动 MoveIt 2").is_enabled() and btn("连接已启动的 Ubuntu").is_enabled()
                pg.wait_for_timeout(480)
                pg.screenshot(path=str(ROOT/"review/规划连接.png"))
                pg.keyboard.press("Escape")
                project=ROOT/"examples/MoveIt六轴小行程.json"
                pg.locator("input[type=file]").set_input_files(str(project))
                pg.get_by_text("已导入 "+project.name,exact=True).wait_for()
                nav("试验台")
                btn("进入虚拟控制").wait_for()
                assert not calls
                assert "8" in pg.locator(".bench-figures").inner_text()
                btn("进入虚拟控制").click()
                for name in ["装载虚拟起点","唤醒","使能","模拟执行"]:btn(name).click()
                pg.locator(".bench-receipt.pass").wait_for()
                record=pg.locator(".bench-receipt").inner_text()
                assert "41 帧" in record and "已确认" in record
                assert not calls
                evidence.update(archive="offline import and virtual replay",receipt=record)
                btn("失能").click();btn("休眠").click()
                nav("调姿")
                panel();btn("连接已启动的 Ubuntu").click()
                pg.locator(".ros-switch.live").wait_for()
                panel()
                btn("断开规划服务").wait_for()
                assert "仅 SSH" in pg.locator(".ros-panel").inner_text() and calls==[True]
                btn("断开规划服务").click()
                pg.locator(".ros-switch.live").wait_for(state="detached")
                assert planner.status()["phase"]=="idle" and not planner.attach_only
                assert not server.studio.observation.proc and not errors
                evidence.update(transport="UI mock only, see portable_ros.json for real SSH",attach_calls=len(calls),auto_started=False,errors=errors)
                print(json.dumps(evidence,ensure_ascii=False),flush=True)
                (ROOT/"review/attach_ui.json").write_text(json.dumps(evidence,ensure_ascii=False,indent=2),encoding="utf8")
            except Exception:
                pg.screenshot(path=str(OUT/"attach-ui-fail.png"))
                raise
            finally:b.close()
    finally:
        server.shutdown();server.server_close();worker.join(timeout=2)

if __name__=="__main__":run()
