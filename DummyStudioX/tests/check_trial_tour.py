"""在临时用户配置中检查离线导览的本地视频、章节定位和小屏换行。"""
import json
from show_ui import ROOT,OUT,sync_playwright,browser

def run():
    review=ROOT/"review"
    meta=json.loads((review/"trial_video.json").read_text(encoding="utf8"))
    issues=[];requests=[]
    with sync_playwright() as pw:
        b=browser(pw)
        try:
            ctx=b.new_context(viewport={"width":1430,"height":945},locale="zh-CN")
            pg=ctx.new_page()
            pg.on("pageerror",lambda e:issues.append(str(e)))
            pg.on("request",lambda r:requests.append(r.url) if r.url.startswith(("https:","http:")) else None)
            pg.on("requestfailed",lambda r:issues.append(r.failure) if r.failure and "ABORT" not in r.failure else None)
            pg.goto((review/"试验台导览.html").as_uri())
            pg.wait_for_function("Number.isFinite(document.querySelector('video').duration)",timeout=27000)
            pg.evaluate("document.fonts.ready")
            assert pg.locator('#chapters button').count()==6
            assert pg.locator(".pictures img").count()==6
            assert abs(pg.locator("video").evaluate("v=>v.duration")-meta["duration_s"])<.2
            pg.wait_for_function("document.querySelector('video').readyState>=3")
            pg.wait_for_timeout(650)
            pg.screenshot(path=str(review/"导览预览.png"),full_page=True,timeout=25000)
            for i in [2,4,1,0,5,3]:
                pg.locator("#chapters button").nth(i).click()
                pg.wait_for_function("n=>Math.abs(document.querySelector('video').currentTime-n)<2 && document.querySelector('video').readyState>=2",arg=meta["chapters"][i]["start"])
                pg.locator("video").evaluate("v=>v.pause()")
                assert pg.locator('#chapters button').nth(i).get_attribute("aria-current")=="true"
            for w in (390,760,1100,1440):
                pg.set_viewport_size({"width":w,"height":835})
                pg.wait_for_timeout(260)
                assert pg.evaluate("document.documentElement.scrollWidth<=innerWidth+1")
                pg.locator(".pictures").scroll_into_view_if_needed()
                pg.wait_for_function("Array.from(document.images).every(i=>i.complete&&i.naturalWidth>0)")
                if w==390:pg.screenshot(path=str(OUT/"tour-390.png"),full_page=True)
            assert not issues and not requests,(issues,requests)
            print("6 chapters, 6 illustrations, 4 widths, local only",flush=True)
        finally:b.close()
if __name__=="__main__":run()
