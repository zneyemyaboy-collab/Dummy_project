"""使用 Chromium 平台字形信息核对已渲染的中英文、读数、表单和 Logo。"""
import json
import sys
import threading
from show_ui import ROOT, OUT, browser, sync_playwright

sys.path.insert(0,str(ROOT))
from dummy_studio.server import LocalServer

DIR=OUT/"phone"
DIR.mkdir(parents=True,exist_ok=True)
CHECK=r"""()=>{
 const nodes=[...document.querySelectorAll("body *")].filter(e=>e.getClientRects().length&&
  ([...e.childNodes].some(c=>c.nodeType===3&&/[0-9A-Za-z]/.test(c.textContent))||
   e.matches('input:not([type=range]),select,textarea')&&/[0-9A-Za-z]/.test(e.value)));
 const mistakes=nodes.filter(e=>{
   const family=getComputedStyle(e).fontFamily.split(',')[0].replace(/["']/g,'').trim();
   return family!==(e.closest('.brand,.wordmark')?'Manrope':'Times New Roman')
 }).map(e=>[e.tagName,e.className?.toString().slice(0,32),getComputedStyle(e).fontFamily]);
 return {count:nodes.length,mistakes};
}"""


def platform(page, selectors):
    page.evaluate("document.fonts.ready")
    page.wait_for_timeout(190)
    c=page.context.new_cdp_session(page)
    c.send("DOM.enable");c.send("CSS.enable")
    root=c.send("DOM.getDocument",{"depth":-1,"pierce":True})["root"]
    info={}
    def deep(node):
        yield node
        for key in ("shadowRoots","children"):
            for child in node.get(key,[]):yield from deep(child)
    for sel in selectors:
        node=c.send("DOM.querySelector",{"nodeId":root["nodeId"],"selector":sel})["nodeId"]
        assert node,sel
        fonts=c.send("CSS.getPlatformFontsForNode",{"nodeId":node})["fonts"]
        if not fonts:
            obj=next(x for x in deep(root) if x["nodeId"]==node)
            for child in deep(obj):
                if child.get("nodeType")==1 and child.get("nodeId"):
                    fonts+=c.send("CSS.getPlatformFontsForNode",{"nodeId":child["nodeId"]})["fonts"]
        info[sel]=sorted(set(f["familyName"] for f in fonts if f.get("glyphCount")))
    c.detach()
    return info


def run():
    srv=LocalServer(0)
    thread=threading.Thread(target=srv.serve_forever,daemon=True);thread.start()
    findings={}
    try:
        with sync_playwright() as pw:
            b=browser(pw)
            pc=b.new_page(viewport={"width":1440,"height":900},device_scale_factor=1,locale="zh-CN")
            ph=b.new_page(viewport={"width":844,"height":390},device_scale_factor=2.25,is_mobile=True,has_touch=True,locale="zh-CN")
            desktop_sels=[".brand strong",".brand strong i",".jname",".coordinate strong",
                          ".ros-switch",".timecode",".project span","nav button:nth-child(6)",
                          '[aria-label="J2 角度"]',".joint .num span",".inspector h2"]
            phone_sels=[".wordmark b",".wordmark b i",".axis-list button span",".axis-list b",
                        ".angle-value",".tape .major span",".timeline b",".coordinates b",
                        ".grip-row button b",".link-meter b",".modes button"]
            def check(name,page,selectors=None):
                x=page.evaluate(CHECK)
                if selectors:
                    x["platform"]=platform(page,selectors)
                print(name,json.dumps(x,ensure_ascii=False),flush=True)
                findings[name]=x
                assert x["count"]>0 and not x["mistakes"],(name,x)
            try:
                pc.goto(srv.url,wait_until="domcontentloaded")
                pc.locator('body[data-ready=yes]').wait_for(timeout=42000)
                pc.locator(".knot").first.wait_for()
                check("desktop",pc,desktop_sels)
                pc.locator(".phone-open").click()
                pc.locator("#phone-network").select_option("127.0.0.1")
                with pc.expect_response(lambda r:r.url.endswith("/api/phone/start")) as res:
                    pc.get_by_role("button",name="开启配对").click()
                data=res.value.json()
                pc.locator(".phone-qr").wait_for()
                check("pairing",pc,[".phone-pin",".phone-ways code"])
                ph.goto(data["url"]+"#"+data["invite"],wait_until="domcontentloaded")
                ph.locator("body[data-ready=yes]").wait_for(timeout=40000)
                check("handset",ph,phone_sels)
                ph.screenshot(path=str(DIR/"phone-roman.png"),animations="disabled")
                pc.screenshot(path=str(DIR/"pc-roman.png"),animations="disabled")
                for name in ["末端","示教","观测","关节"]:
                    ph.get_by_role("button",name=name,exact=True).tap()
                    ph.wait_for_timeout(350)
                    check("phone "+name,ph)
                    check("desktop "+name,pc)
                pc.locator("nav").get_by_text("Python",exact=True).click()
                pc.locator(".syntax-line code").first.wait_for()
                check("Python",pc,[".syntax-line code"])
                pc.locator("nav").get_by_text("试验台",exact=True).click()
                pc.locator(".bench-verdict").wait_for()
                ph.locator(".trial-board").wait_for()
                check("bench",pc,[".bench-transport time b"])
                check("mobile bench",ph,[".readings b"])
                pc.locator("nav").get_by_text("调姿",exact=True).click()
                ph.locator(".axis-list").wait_for()
                pc.get_by_role("button",name="切换亮色",exact=True).click()
                check("light",pc)
                # 模拟浏览器没有本机 Times 的情形，核对开源后备字体是否可从同一局域网服务加载。
                ph.add_style_tag(content=":root{--font:Tinos,DSX,serif}")
                fonts=platform(ph,[".axis-list b",".wordmark b"])
                findings["no_platform_times"]=fonts
                print("fallback",fonts,flush=True)
                assert "Tinos" in fonts[".axis-list b"]
                for title in ("desktop","handset","Python","bench","mobile bench","pairing"):
                    for k,names in findings[title]["platform"].items():
                        if k in (".inspector h2",".modes button"):
                            assert any("DSX" in font for font in names),(k,names)
                        elif k.startswith((".brand",".wordmark")):
                            assert any("Manrope" in font or "DSX Phone Latin" in font for font in names),(k,names)
                        else:
                            assert "Times New Roman" in names,(k,names)
                (DIR/"fonts.json").write_text(json.dumps(findings,ensure_ascii=False,indent=2),encoding="utf8")
            finally:
                b.close()
    finally:
        srv.shutdown();srv.server_close()

if __name__=="__main__":run()
