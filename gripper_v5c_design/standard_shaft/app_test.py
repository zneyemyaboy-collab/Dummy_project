"""Offline app unit test. Ephemeral renderer only. No connection to any live browser or website."""
from pathlib import Path
import os,sys,json,io
from playwright.sync_api import sync_playwright
from PIL import Image
import numpy as np
r=Path(__file__).resolve().parent;w=r.parent/'work/standard_shaft';o=r/'output'
s=(o/'B-标准轴双导轨-3D.html').read_text('utf8')
def render():
 errors=[];calls=[];a={}
 with sync_playwright()as t:
    opts={'args':['--disable-background-networking','--no-first-run','--enable-unsafe-swiftshader'],'headless':True}
    if not Path(t.chromium.executable_path).exists():opts['channel']='chrome'
    b=t.chromium.launch(**opts)
    try:
        p=b.new_page(viewport={'width':1280,'height':817},offline=True)
        p.on('pageerror',lambda e:errors.append(str(e)[:270]))
        p.on('console',lambda m:print('JS',m.type,m.text[:190],flush=True)if m.type in ['error','warning']else None)
        p.on('request',lambda req:calls.append(req.url) if req.url.startswith('http')else None)
        p.set_default_timeout(35000)
        p.set_content(s,wait_until='load')
        p.wait_for_selector('body[data-ready]')
        a['mode']=p.get_attribute('body','data-ready');a['parts']=p.get_attribute('body','data-parts')
        print('mode',a,errors[:3],flush=True)
        assert a['mode']=='webgl' and a['parts']=='337'
        def shot(k):
            p.evaluate("()=>new Promise(resolve=>requestAnimationFrame(()=>requestAnimationFrame(()=>resolve(true))))")
            data=p.screenshot()
            im=Image.open(io.BytesIO(data));im.thumbnail((874,725));im.save(w/f'app-{k}.png')
            return np.array(im.convert('RGB').resize((128,82)),dtype='float')
        def diff(a,b):return float(np.sum(np.abs(a-b)>10))
        first=shot('guide');p.mouse.move(485,275);p.mouse.down();p.mouse.move(660,410,steps=5);p.mouse.up()
        a['drag']=diff(first,shot('drag'));assert a['drag']>500
        p.click('#reset');p.click('[data-pose=top]');p.click('[data-gap="0"]');closed=shot('closed')
        assert p.inner_text('#margin')=='0.50 mm'
        p.click('[data-gap="66"]');a['stroke']=diff(closed,shot('open'));assert a['stroke']>150
        p.click('[data-gap="2"]');assert p.inner_text('#margin')=='1.50 mm'
        p.click('[data-gap="33"]');assert p.inner_text('#margin')=='17.00 mm'
        p.click('[data-pose=layers]');shot('layers')
        p.click('#trial');assert '0.76' in p.inner_text('#result') or '0.76' in p.inner_text('#result').replace('0.762','0.76')
        p.fill('#v_flat','4.5');assert '不能按' in p.inner_text('#result')
        p.fill('#v_carriage','19');assert '布置需修改' in p.inner_text('#result')
        p.click('#close');p.click('[data-pose=hand]');shot('hand')
        p.click('[data-pose=all]');shot('all')
        p.click('#optics');assert p.locator('#panel img').count()==3
        p.click('#close')
        p.set_viewport_size({'width':390,'height':844});p.click('[data-pose=guide]');shot('mobile')
        a['mobile']=p.evaluate('document.documentElement.scrollWidth<=innerWidth');assert a['mobile']
        p.close()
        f=b.new_page(viewport={'width':375,'height':812},offline=True)
        f.set_content(s.replace("if(!window.DecompressionStream||","if(true||"),wait_until='load')
        f.wait_for_selector('body[data-ready=static]')
        f.click('[data-pose=top]');f.click('[data-gap="66"]')
        a['static']=f.locator('#still').evaluate('el=>el.complete&&el.naturalWidth>0')
        assert a['static'] and not calls and not errors,(errors,calls)
        f.close()
    finally:b.close()
 a.update(errors=errors,external_requests=calls)
 (w/'app.json').write_text(json.dumps(a,indent=2),'utf8');print(a,flush=True)
if __name__=='__main__':render()
