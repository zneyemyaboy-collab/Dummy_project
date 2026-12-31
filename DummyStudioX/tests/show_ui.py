"""用独立 Chromium 配置检查本地视窗，不访问已有浏览器标签。"""
import argparse,json,time,os,sys
from pathlib import Path
from playwright.sync_api import sync_playwright

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/"review/work"
OUT.mkdir(exist_ok=True,parents=True)

def browser(pw):
    return pw.chromium.launch(channel="chrome",headless=True, args=[
        "--disable-background-networking","--no-first-run","--disable-extensions","--disable-sync",
        "--enable-unsafe-swiftshader","--disable-dev-shm-usage", "--no-default-browser-check"
    ])

def inspect(page):
    return page.evaluate("""() => Object.fromEntries(['.surface','.viewport','.inspector','.inscroll','.timeline','.track','nav','.action-foot'].map(n=>{
        const e=document.querySelector(n); if (!e) return [n,null];
        const r=e.getBoundingClientRect();return [n,[...['x','y','width','height'].map(k=>Math.round(r[k])),e.scrollWidth-e.clientWidth,e.scrollHeight-e.clientHeight]]
    }))""")

def open_page(ctx,url):
    page=ctx.new_page()
    page.set_default_timeout(28000)
    page.on("pageerror",lambda e:print("BROWSER ERROR",str(e)[:640],e.stack[:600],flush=True))
    page.on("console",lambda c:print(c.type,c.text[:260],flush=True) if c.type in ("warning","error") else None)
    page.goto(url,wait_until="domcontentloaded")
    try:
        page.locator('body[data-ready="yes"]').wait_for()
    except Exception:
        print(page.locator("body").inner_text()[:800],flush=True)
        page.screenshot(path=str(OUT/"failure.png"))
        raise
    page.evaluate("document.fonts.ready")
    return page

def shot(page,tag,delay=650):
    page.wait_for_timeout(delay)
    print(tag,inspect(page),flush=True)
    page.screenshot(path=str(OUT/(tag+".png")),timeout=35000,animations="disabled")

def main():
    args=argparse.ArgumentParser()
    args.add_argument("--port",type=int,default=18792)
    args.add_argument("--sizes",nargs="*",default=["1440x900","1280x720"])
    args.add_argument("--all",action='store_true')
    params=args.parse_args()
    w,h=map(int,params.sizes[0].split('x'))
    with sync_playwright() as pw:
        b=browser(pw)
        ctx=b.new_context(viewport={"width":w,"height":h},device_scale_factor=1,locale="zh-CN")
        page=open_page(ctx,f"http://127.0.0.1:{params.port}/")
        print("ready",page.locator("body").inner_text()[:280],flush=True)
        for i,size in enumerate(params.sizes):
            w,h=map(int,size.split("x"))
            if i:page.set_viewport_size(dict(width=w,height=h))
            shot(page,"desk-"+size,900)
        if params.all:
            page.set_viewport_size(dict(width=1390,height=850))
            page.get_by_role("button",name="末端",exact=True).click()
            shot(page,"tcp")
            page.get_by_role("button",name="选择关节 · 1").click()
            page.get_by_role("button",name="显示末端轨迹 · T").click()
            for label,tag in [("示教","teach"),("场景","scene"),("Python","python")]:
                page.locator("nav").get_by_text(label,exact=True).click()
                if tag=="scene":page.get_by_role("button",name="方块",exact=True).click()
                shot(page,tag)
        ctx.close();b.close()
if __name__=="__main__":
    main()
