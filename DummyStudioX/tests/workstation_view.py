"""读取隔离的仿真页面截图和排版数据。只读离线站点，禁止访问设备入口。"""
from pathlib import Path
import os,sys,threading,time,json
from show_ui import browser,open_page,sync_playwright,ROOT,OUT
sys.path.insert(0,str(ROOT))
from dummy_studio.server import LocalServer

def do_screens():
    service=LocalServer(0)
    worker=threading.Thread(target=service.serve_forever,daemon=True)
    worker.start()
    service.studio.observation._launch=lambda *_: (_ for _ in ()).throw(AssertionError("offline QA only"))
    report={}
    with sync_playwright() as pw:
        b=browser(pw)
        try:
            ctx=b.new_context(viewport=dict(width=1440,height=900),device_scale_factor=1,locale="zh-CN")
            pg=open_page(ctx,service.url)
            pg.set_default_timeout(20000)
            def btn(label):return pg.get_by_role("button",name=label,exact=True)
            def nav(c):pg.locator("nav").get_by_text(c,exact=True).click()
            def shot(n,delay=570):
                pg.wait_for_timeout(delay)
                pg.screenshot(path=str(OUT/("console-"+n+".png")),animations="disabled",timeout=32000)
                layout=pg.evaluate("""()=>{
                  const data={};
                  for (const n of ['header','nav','.timeline','.inscroll','.inspector','.stepper','.joint-dial','.track','.cam-header','.active .num','.ob-actions','.surface','.tools','.ros-switch']){
                     const e=document.querySelector(n);if(!e)continue;
                     const r=e.getBoundingClientRect();data[n]=[...[r.x,r.y,r.width,r.height].map(Math.round),e.scrollWidth-e.clientWidth,e.scrollHeight-e.clientHeight];
                  }
                  return data
                }""")
                report[n]=layout
                print(n,layout.get('.inscroll'),layout.get('.joint-dial'),flush=True)
            for sz in ['1440x900','1202x754','1280x720','970x640','800x700','390x844','1920x1080']:
                w,h=map(int,sz.split('x'))
                pg.set_viewport_size(dict(width=w,height=h))
                shot(sz,820)
            pg.set_viewport_size(dict(width=1390,height=850))
            btn('J2').click();pg.mouse.move(770,100)
            shot("dial")
            pg.keyboard.press("Escape")
            btn("末端").click()
            shot("tcp")
            btn("关节").click()
            btn("切换曲线").click();btn("六轴角度").click()
            pg.locator('.track').hover(position={"x":435,"y":52})
            shot("chart")
            pg.mouse.move(720,128)
            for tab,name in [('示教','teach'),('场景','scene'),('Python','py'),('观测','observe')]:
                nav(tab)
                if tab=="场景":btn("方块").click()
                shot(name)
            pg.locator(".history-card button").click()
            btn("腕部视锥").click()
            shot("history")
            btn("退出记录回放").click()
            nav("调姿")
            btn("切换亮色").click()
            shot("light")
            btn("切换深色").click()
            btn("操作指南").click();shot("guide")
            btn("关闭").click()
            pg.reload();pg.locator('body[data-ready=yes]').wait_for()
            pg.locator(".project").click()
            btn("离线回放绕障").click()
            pg.locator(".play[aria-label=暂停]").wait_for();pg.locator(".play").click()
            pg.locator(".track").click(position={"x":432,"y":33})
            shot("detour",3900)
            assert service.studio.observation.proc is None
            (ROOT/"build/workstation-layout.json").write_text(json.dumps(report,indent=2),encoding="utf-8")
        finally:
            b.close();service.shutdown();service.server_close()

if __name__=="__main__":
    do_screens()
