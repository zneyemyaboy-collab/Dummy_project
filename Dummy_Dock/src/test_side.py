from source import *
from playwright.sync_api import sync_playwright
from math import cos,sin,radians
import re
with sync_playwright() as ps:
    b=ps.chromium.launch(executable_path=r'C:\Program Files\Google\Chrome\Application\chrome.exe',headless=True,args=['--disable-background-networking','--no-first-run'])
    p=b.new_page(viewport={'width':1320,'height':860})
    bad=[]
    p.on('pageerror', lambda x:bad.append(str(x)[:300]))
    p.on('request',lambda r:bad.append(r.url[:50]) if r.url.startswith('http') else None)
    p.goto((OUT/'D1-side-check.html').as_uri())
    p.wait_for_function("document.getElementById('alpha').innerText.includes('16.00')")
    check=lambda:[p.locator('#'+s).inner_text() for s in ['alpha','beta','j2','j3']]
    print('demo',check());assert check()==['16.00°','15.00°','-74.00°','179.00°']
    p.screenshot(path=str(WORK/'angle-test.png'))
    p.locator('#undo').click();assert check()[3]=='—'
    p.locator('#clean').click();assert check()[0]=='—'
    p.locator('#upload').set_input_files(str(WORK/'side.png'))
    p.wait_for_function("document.getElementById('name').innerText==='side.png'")
    p.wait_for_timeout(300)
    c=p.locator('#photo').bounding_box()
    def mark(x,y):
        scale=min(c['width']/1580,c['height']/1050)
        p.mouse.click(c['x']+c['width']*.5+(x-790)*scale,c['y']+c['height']*.5+(y-525)*scale)
    for x,y,d,ang in [(389,912,702,1.5),(310,412,710,13.62),(330,212,680,13.83)]:
        mark(x,y);mark(x+d*cos(radians(ang)),y+d*sin(radians(ang)))
    ans=check();print('manual GH',ans, 'bad',bad)
    assert abs(float(ans[2][:-1])+77.88)<.18 and abs(float(ans[3][:-1])-180.21)<.18 and not bad
    p.locator('#demo').click()
    p.set_viewport_size({'width':390,'height':840})
    p.wait_for_timeout(400);print('phone width',p.evaluate("document.body.scrollWidth"))
    assert p.evaluate("document.body.scrollWidth")<=390
    b.close()
