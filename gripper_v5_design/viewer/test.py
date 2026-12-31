"""Test the local viewer only; no network, user profile or physical I/O."""
from pathlib import Path
from playwright.sync_api import sync_playwright
import json
r=Path(__file__).resolve().parents[1]
errors=[];cases=[]
with sync_playwright() as p:
 b=p.chromium.launch(channel='chrome',headless=True,args=['--enable-unsafe-swiftshader','--disable-background-networking'])
 page=b.new_page(viewport={'width':1460,'height':868})
 page.route('https://**/*',lambda route:route.abort())
 page.on('pageerror',lambda e:errors.append(str(e)))
 page.goto((r/'output/GV5.html').as_uri())
 page.wait_for_selector('body[data-ready]',timeout=60000)
 print('status',page.get_attribute('body','data-ready'),errors[:2],flush=True)
 assert page.get_attribute('body','data-ready')=='webgl'
 for k in ['body','servo','board','sensor','mount','explode']:
  page.locator('[data-id='+k+']').click()
  page.wait_for_timeout(220)
  page.screenshot(path=str(r/f'work/{k}.png'))
  for mm in [0,66,33]:
   page.locator('[data-g="'+str(mm)+'"]').click()
   assert float(page.locator('#g').inner_text())==mm
   cases.append([k,mm,page.locator('#rec').inner_text()])
  assert page.evaluate("document.documentElement.scrollWidth<=window.innerWidth")
 page.locator('[data-id=body]').click()
 page.locator('#front').click()
 page.mouse.move(465,385);page.mouse.down();page.mouse.move(520,482,steps=5);page.mouse.up()
 page.mouse.wheel(0, -220);page.locator('#fit').click()
 page.locator('#browse').click()
 assert page.locator('dialog').is_visible()
 assert page.locator('dialog a').count()>=17
 page.locator('dialog button').click()
 page.set_viewport_size(dict(width=390,height=844));page.wait_for_timeout(400)
 page.screenshot(path=str(r/'work/mobile.png'),full_page=True)
 assert page.evaluate("document.documentElement.scrollWidth<=window.innerWidth")
 page.locator('#browse').click();assert page.locator('dialog').is_visible()
 page.locator('dialog button').click()
 page.goto((r/'output/GV5-log.html').as_uri())
 assert page.locator('#charts').is_hidden()
 page.locator('#csv').set_input_files(str(r/'output/calibration/servo-fit.csv'))
 page.wait_for_function("document.querySelector('#error').textContent.length > 0")
 assert page.locator('#charts').is_hidden()
 import csv,sys,io
 sys.path.insert(0,str(r/'tools'))
 import log_review
 for calibrated in [False,True]:
  rows=['host_ns,reply,age_ms,seq,ticket,flags,state,fault,last_op,mt_ticks,gap_mm,mean_ma,peak_abs_ma,servo_mv,current_adc,imon_ma,raw6_mv,pwm_us']
  for i in range(101):
   seq=(250+i+(1 if i>=50 else 0))%256
   gap=str(5+i/2) if calibrated else ''
   rows.append(f'{i*20000000},read,6,{seq},{i+1},{7 if calibrated else 3},off,none,0,{5000+i*45},{gap},{i*3},400,5980,2048,170,6000,0')
  temp=r/'work'/'synthetic-ui-test-only.csv'
  temp.write_text(chr(10).join(rows),encoding='utf-8-sig')
  note=log_review.summary(temp)
  assert note['missed_at_least']==1 and bool(note['calibrated_gap_mm'])==calibrated
  page.locator('#csv').set_input_files([])
  page.locator('#csv').set_input_files(str(temp))
  page.wait_for_selector('#charts',state='visible')
  page.wait_for_timeout(180)
  assert '101 帧' in page.locator('#summary').inner_text() and '间断 1' in page.locator('#summary').inner_text()
  assert ('没有已标定' in page.locator('#summary').inner_text()) != calibrated
  page.locator('#fine').fill('70')
  assert '210 mA' in page.locator('#cursor').inner_text()
  assert page.evaluate("document.documentElement.scrollWidth<=window.innerWidth")
  if calibrated:page.screenshot(path=str(r/'work/synthetic-log-test.png'),full_page=True)
 b.close()
(r/'reports/viewer.json').write_text(json.dumps(dict(cases=cases,errors=errors),indent=2),encoding='utf8')
assert not errors,errors
