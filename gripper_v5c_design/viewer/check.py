"""Test two generated offline files. No USB or robot access."""
from pathlib import Path
from playwright.sync_api import sync_playwright
import numpy as np,io,json
from PIL import Image
r=Path(__file__).resolve().parents[1];w=r/'work'
err=[];report={}
def run(b,lite):
 p=b.new_page(viewport={'width':1360,'height':830});p.set_default_timeout(70000)
 p.route("http://**/*",lambda route:route.abort());p.route("https://**/*",lambda route:route.abort())
 p.on('pageerror', lambda q:err.append(str(q)[:170]))
 p.on('console',lambda m:err.append(m.text[:184]) if m.type=='error' else None)
 n='B-CAN-手机环视.html'if lite else 'B-CAN-整机3D.html'
 p.goto((r/'output'/n).as_uri(),wait_until='load',timeout=99000)
 p.wait_for_selector('body[data-ready]');p.wait_for_selector('#busy[hidden]',state='attached')
 mode=p.get_attribute('body','data-ready')
 print(n,mode,err,flush=True)
 assert mode==('frames'if lite else 'webgl')
 m=report[mode]={'parts':p.get_attribute('body','data-parts')}
 def shot(name):
  p.evaluate('()=>new Promise(done=>requestAnimationFrame(()=>requestAnimationFrame(()=>done(true))))')
  q=p.screenshot();(w/f'{mode}-{name}.png').write_bytes(q)
  a=np.asarray(Image.open(io.BytesIO(q)).resize((136,85))).astype('f')
  return a
 def diff(a,b):return int((np.abs(a-b)>26).sum())
 a=shot('all')
 if not lite:
  m['visible']=p.get_attribute('body','data-active-parts')
  assert int(m['visible'])==337
  assert 'Top.step' in p.locator('#step').get_attribute('href')
 p.mouse.move(480,300);p.mouse.down();p.mouse.move(730,320,steps=4);p.mouse.up()
 m['drag']=diff(a,shot('rotated'));assert m['drag']>300
 p.locator('#reset').click();p.locator('#under').click()
 m['down']=diff(a,shot('under'));assert m['down']>100
 p.locator('#cam').click();m['remove']=diff(a,shot('bare'));assert m['remove']>70
 p.locator('#cam').click();p.locator('#above').click()
 p.locator('#detailsTip').click();assert p.locator('dialog').is_visible();p.locator('#close').click()
 p.locator('#wire').click();assert p.locator('dialog').is_visible()
 assert p.locator('dialog img').evaluate('e=>e.naturalWidth')>0;p.locator('#close').click()
 p.locator('#fov').click();assert p.locator('dialog img').count()==3;p.locator('#close').click()
 p.locator('#peek').click()
 if not lite:
  shot('tail')
  assert p.locator('#gap').is_disabled()
  p.locator('button[data-pose=hand]').click()
  f=shot('tips')
  assert p.locator('#length').inner_text()=='147.25'
  p.locator('#short').click();m['compare']=diff(f,shot('old'))
  assert m['compare']>60 and p.locator('#length').inner_text()=='141.25'
  p.locator('#sharp').click()
  p.locator('button[data-gap="66"]').click();o=shot('open')
  p.locator('button[data-gap="0"]').click();m['stroke']=diff(o,shot('closed'));assert m['stroke']>150
  p.locator('button[data-gap="33"]').click();p.locator('button[data-pose=wrist]').click();shot('wrist')
  p.locator('button[data-pose=all]').click()
 else:p.locator('#close').click()
 p.set_viewport_size(dict(width=390,height=844));p.locator('#reset').click();shot('mobile')
 m['mobile']=p.evaluate("document.documentElement.scrollWidth<=innerWidth&&document.querySelector('aside').getBoundingClientRect().bottom<=innerHeight+1")
 print(m,flush=True);assert m['mobile']
 p.close()
with sync_playwright()as z:
 b=z.chromium.launch(channel='chrome',headless=True,args=['--enable-unsafe-swiftshader','--disable-background-networking','--no-first-run'])
 try:run(b,False);run(b,True)
 finally:
  b.close();report['errors']=err;(r/'reports/viewer.json').write_text(json.dumps(report,indent=1),encoding='utf8')
 assert not err,err
