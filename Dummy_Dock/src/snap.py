from source import *
from playwright.sync_api import sync_playwright
import sys,time
def snap():
    with sync_playwright() as p:
        b=p.chromium.launch(executable_path=r'C:\Program Files\Google\Chrome\Application\chrome.exe',headless=True,args=['--disable-background-networking','--enable-unsafe-swiftshader','--use-angle=swiftshader','--no-first-run'])
        page=b.new_page(viewport={'width':1420,'height':896},device_scale_factor=1)
        errors=[]
        page.on('pageerror',lambda e:errors.append(str(e)[:330]))
        page.on('console',lambda m: print(m.type,m.text[:160]) if m.type in ['error','warning'] else None)
        page.on('request',lambda r:errors.append('remote: '+r.url[:130]) if r.url.startswith('http') else None)
        path=(OUT/'Dummy-Dock-D1.html').as_uri()
        page.goto(path,wait_until='domcontentloaded',timeout=60000)
        try:page.wait_for_function("!!window.DONE || !document.getElementById('img').hidden",timeout=55000)
        except Exception as e:print('timeout',errors);raise
        print('boot',page.evaluate("window.DONE"),errors)
        page.screenshot(path=str(WORK/'view0.png'))
        if len(sys.argv)>1 and sys.argv[1]=='single':
            b.close();return
        page.set_default_timeout(30000)
        for i in range(1,5):
            page.evaluate("window.DONE=false")
            page.locator('#tabs button').nth(i).click()
            page.wait_for_function('!!window.DONE')
            page.screenshot(path=str(WORK/('view%d.png'%i)))
        page.locator('#tabs button').nth(1).click()
        page.locator('#showarm').click()
        page.locator('#explode').fill('60')
        page.locator('#side').click();page.locator('#reset').click()
        page.locator('#tabs button').nth(0).click()
        page.set_viewport_size({'width':390,'height':844})
        page.wait_for_timeout(400)
        page.screenshot(path=str(WORK/'mobile.png'))
        print('mobile body width',page.evaluate('document.body.scrollWidth'),'errors',errors)
        b.close()
if __name__=='__main__':snap()
