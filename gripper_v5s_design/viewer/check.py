"""Exercise these offline files only in a temporary browser profile. No device/remote I/O."""
from pathlib import Path
import json,sys
from playwright.sync_api import sync_playwright
from PIL import Image,ImageChops
import io,numpy as np
root=Path(__file__).resolve().parents[1]
work=root/'work'
result={};errors=[]
def test(browser,lite=False,full=True):
 path='Dummy-V2-手机环视.html' if lite else 'Dummy-V2-3D.html'
 page=browser.new_page(viewport={'width':1360,'height':816},accept_downloads=False)
 page.set_default_timeout(70000)
 page.on('pageerror',lambda e:errors.append(str(e)[:260]))
 page.on('console',lambda m:errors.append(m.text[:170]) if m.type=='error' else None)
 page.route('https://**/*',lambda r:r.abort())
 page.route('http://**/*',lambda r:r.abort())
 page.goto((root/'output'/path).as_uri(),wait_until='load',timeout=100000)
 page.wait_for_selector('body[data-ready]',timeout=96000)
 page.wait_for_selector('#busy[hidden]',state='attached',timeout=80000)
 kind=page.get_attribute('body','data-ready');print('loaded',path,kind,errors,flush=True)
 rx=result[kind]={'parts':page.get_attribute('body','data-parts'),'screens':[]}
 def snap(n,keep=True):
  page.evaluate('() => new Promise(r=>requestAnimationFrame(()=>requestAnimationFrame(()=>r(true))))')
  b=page.screenshot()
  if keep:(work/(n+'.png')).write_bytes(b)
  im=Image.open(io.BytesIO(b)).convert('RGB')
  small=im.resize((136,90))
  rx['screens'].append([n,im.size,page.locator('#length').inner_text(),int((np.array(small)[:,:,0]<125).sum())]);print(rx['screens'][-1],flush=True)
  return np.asarray(small).astype(float)
 def changed(a,b):return int((np.abs(a-b)>24).sum())
 a=snap('spinphone' if lite else 'spin0')
 if not lite and kind!='webgl':raise RuntimeError(errors)
 if full:
  if not lite:
   page.locator('#above').click()
   up=snap('spinAbove');rx['orientation']=changed(a,up);assert rx['orientation']>60
   page.locator('#under').click()
  page.mouse.move(350,263);page.mouse.down();page.mouse.move(585,335,steps=3);page.mouse.up()
  b=snap('spin1'+kind)
  rx['drag']=changed(a,b)
  page.get_by_role('button',name='放大').click()
  page.locator('.pick[data-type=A]').click()
  page.locator('#cam').click()
  if not lite:
   page.locator('button[data-pose=hand]').click()
   page.locator('button[data-gap="66"]').click()
   c=snap('spinA')
   page.locator('button[data-gap="0"]').click()
   d=snap('spinClosed',False)
   rx['gap_pixels']=changed(c,d)
   page.locator('button[data-pose=wrist]').click()
   page.locator('button[data-gap="33"]').click()
   page.locator('#cam').click()
   snap('spinWrist')
  page.locator('#fov').click();assert page.locator('dialog').is_visible();page.locator('#close').click()
  page.locator('#info').click();assert page.locator('dialog').is_visible();page.locator('#close').click()
  page.set_viewport_size({'width':392,'height':820})
  page.locator('button[data-type=B]').click()
  if not lite:page.locator('button[data-pose=all]').click()
  page.locator('#reset').click()
  snap('spinSmall'+kind)
  rx['mobile_ok']=page.evaluate("document.documentElement.scrollWidth<=window.innerWidth && document.querySelector('aside').getBoundingClientRect().bottom<=innerHeight+1")
  print('changes',rx.get('drag'),rx.get('gap_pixels'),rx.get('mobile_ok'),flush=True)
 page.close()
with sync_playwright() as p:
 b=p.chromium.launch(channel='chrome',headless=True,args=['--enable-unsafe-swiftshader','--disable-background-networking','--no-first-run'])
 try:
  test(b,False,'quick' not in sys.argv)
  if 'quick' not in sys.argv:test(b,True)
 finally:
  b.close()
  result['errors']=errors
  (root/'reports/viewer-test.json').write_text(json.dumps(result,indent=2),encoding='utf8')
 assert not errors,errors
