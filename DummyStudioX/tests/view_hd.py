"""从相机初始视角、肩部和手腕近距离复核三维显示质量。"""
import sys,os,time,threading,json
from pathlib import Path
from show_ui import browser, open_page, shot, ROOT, OUT, sync_playwright
sys.path.insert(0,str(ROOT))
from dummy_studio.server import LocalServer
def run():
    s=LocalServer(0)
    th=threading.Thread(target=s.serve_forever,daemon=True)
    th.start()
    try:
        with sync_playwright() as pw:
            b=browser(pw)
            ctx=b.new_context(viewport={"width":1440,"height":900},device_scale_factor=1,locale="zh-CN")
            now=time.monotonic()
            pg=open_page(ctx,s.url)
            pg.wait_for_timeout(1200)
            print("ready",time.monotonic()-now,flush=True)
            pg.screenshot(path=str(OUT/"hd-main.png"),timeout=45000)
            if "--quick" in sys.argv:
                b.close()
                return
            pg.mouse.move(541,397)
            pg.mouse.wheel(0,-1380)
            pg.wait_for_timeout(1000)
            pg.locator(".surface").screenshot(path=str(OUT/"hd-detail.png"))
            pg.mouse.move(630,430);pg.mouse.down(button="right")
            pg.mouse.move(395,450,steps=3);pg.mouse.up(button="right")
            pg.wait_for_timeout(900)
            pg.locator(".surface").screenshot(path=str(OUT/"hd-wrist.png"))
            pg.mouse.move(410,420);pg.mouse.down()
            pg.mouse.move(124,393,steps=4);pg.mouse.up()
            pg.wait_for_timeout(850)
            pg.locator(".surface").screenshot(path=str(OUT/"hd-reverse.png"))
            b.close()
    finally:
        s.shutdown();s.server_close()
if __name__=="__main__":run()
