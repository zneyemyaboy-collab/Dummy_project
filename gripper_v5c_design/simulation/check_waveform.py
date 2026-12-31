from pathlib import Path
import json,io,hashlib
from playwright.sync_api import sync_playwright
from PIL import Image
from make_models import ROOT,RESULTS
def test():
    work=ROOT.parent/'work/power_check'
    errors=[];net=[];cases=0
    with sync_playwright()as z:
        b=z.chromium.launch(channel='chrome',headless=True,args=['--disable-background-networking','--no-first-run'])
        try:
            page=b.new_page(viewport={'width':1320,'height':925},accept_downloads=True)
            page.on('pageerror',lambda e:errors.append(str(e)[:234]))
            page.on('request',lambda req:net.append(req.url)if req.url.startswith(('http:','https:')) else None)
            page.goto((ROOT/'28D-交互波形.html').as_uri(),wait_until='load')
            page.wait_for_function("document.querySelector('#readout').textContent.includes('VM')")
            page.screenshot(path=str(work/'scope.png'),full_page=True)
            def img(tag):
                bb=Image.open(work/(tag+'.png'));bb.thumbnail((960,900));bb.save(work/(tag+'-sm.png'))
            img('scope')
            assert page.evaluate("document.documentElement.scrollWidth<=innerWidth")
            with page.expect_download()as event:page.click('#export')
            f=event.value
            assert hashlib.sha256(Path(f.path()).read_bytes()).digest()==hashlib.sha256((RESULTS/'traces/regen_small.csv').read_bytes()).digest()
            old=page.inner_text('#readout');page.locator('#cursor').fill('1500');assert page.inner_text('#readout')!=old
            page.click('#reset');z0=page.evaluate('range[1]-range[0]')
            rect=page.locator('#plot0').bounding_box();page.mouse.move(rect['x']+260,rect['y']+80);page.mouse.down()
            page.mouse.move(rect['x']+760,rect['y']+80,steps=5);page.mouse.up()
            assert page.evaluate('range[1]-range[0]')<z0
            page.click('#c1');assert '板内 VM'not in page.inner_text('#readout')
            page.click('#c1')
            for model in ['J6_Bus','Phase_A','Buck_5V']:
                page.locator(f'button[data-m="{model}"]').click()
                page.wait_for_function('m=>rec.model===m',arg=model)
                for k in page.locator('#test option').evaluate_all('xs=>xs.map(x=>x.value)'):
                    page.select_option('#test',k)
                    page.wait_for_function('k=>rec.id===k && document.querySelector("#state").innerText.includes(rec.model)',arg=k,timeout=5000)
                    assert page.evaluate('cols[0].length===rec.points && Math.abs(cols[0].at(-1)-rec.span_s)<1.e-9')
                    assert 'NaN'not in page.inner_text('#readout')
                    cases+=1
                if model=='Phase_A':
                    page.set_viewport_size(dict(width=390,height=844));page.select_option('#test','phase_18')
                    page.wait_for_function("rec.id==='phase_18'")
                    page.screenshot(path=str(work/'scope-mobile.png'),full_page=True);img('scope-mobile')
                    assert page.evaluate('document.documentElement.scrollWidth<=innerWidth')
                    page.set_viewport_size(dict(width=1320,height=925))
            assert not errors and not net and cases==52,(errors,net,cases)
            d=dict(cases=cases,offline=True,external_requests=net,errors=errors,drag_zoom=True,cursor=True,download_hash_matches=True,mobile_width=390)
            print(d);(RESULTS/'viewer.json').write_text(json.dumps(d,indent=2),'utf8')
        finally:b.close()
if __name__=='__main__':test()
