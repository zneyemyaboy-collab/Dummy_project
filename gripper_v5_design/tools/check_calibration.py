"""Synthetic ONLY. Prove that malformed CSV input and unreviewed drafts fail closed."""
from pathlib import Path
from copy import deepcopy
import json,math,tempfile,sys
import calibrate as c
def trial():
 src=c.base/'output/calibration'
 s=c.read(src/'servo-fit.csv');i=c.read(src/'current-fit.csv')
 assert len(s)==42 and len(i)==15 and all(not x['encoder_ticks'] for x in s)
 fails=[]
 def bad(name,fn):
  try:fn()
  except (ValueError,FileExistsError,KeyError):fails.append(name)
  else:raise AssertionError(name)
 def f(a=s,b=i):return c.fit(a,b,'SYNTHETIC TEST',1200)
 bad('blank form',f)
 for row in i:
  current=[0,200,400,700,1000][int(row['point'])]
  row.update(reference_mA=current,adc_average=2048+current*.621,vdda_mV=3300)
 for row in s:
  gap=[1,7.5,18,33,48,58.5,65][int(row['station'])]
  theta=math.asin((gap-33)/40)
  row.update(opening_mm=gap,encoder_ticks=8192+round(theta*16384/(2*math.pi)),pulse_us=round(1500+theta*540))
 d=f();assert not d['accepted'] and d['counts_per_A']==621 and d['zero_count']==2048
 with tempfile.TemporaryDirectory(dir=c.base/'work') as t:
  file=Path(t)/'example.json'
  file.write_text(json.dumps(d))
  bad('approval missing',lambda:c.build.config(file,True))
  d.update(origin='SIM',accepted=True);file.write_text(json.dumps(d))
  bad('simulation marker',lambda:c.build.config(file,True))
  d.update(origin='BENCH_MEASURED');file.write_text(json.dumps(d))
  assert 'constexpr' in c.build.config(file,True)
  # no synthetic configuration is emitted, and no image is built
 for key,v in [('encoder_ticks',65535),('pulse_us',400),('opening_mm','nan'),('opening_mm',20),('repeat',2)]:
  a=deepcopy(s);a[0][key]=v
  bad(key+' invalid '+str(v),lambda:f(a))
 a=deepcopy(s)
 for row in a:
  if row['station']=='3':row.update(encoder_ticks=9876)
 bad('non-monotonic encoder',lambda:f(a))
 a=deepcopy(s)
 for row in a:row['encoder_ticks']=16384-row['encoder_ticks']
 assert not f(a)['accepted']
 for key,v in [('vdda_mV',3000),('adc_average',2800),('reference_mA',100)]:
  a=deepcopy(i);a[0][key]=v;bad(key+' invalid',lambda:f(s,a))
 bad('too few positions',lambda:f(s[:30]))
 bad('too few amps',lambda:f(s,i[:6]))
 bad('current above limit',lambda:c.fit(s,i,'test',2000))
 bad('overwrite existing record',lambda:c.generate(src))
 errors=[]
 for x,y in zip(d['knots'],d['knots'][1:]):
  for u in range(x[0],y[0]+1):
   a=8192+round(math.asin((u/100-33)/40)*16384/(2*math.pi))
   pred=x[0]+(y[0]-x[0])*(a-x[1])/(y[1]-x[1])
   errors.append(abs(pred-u)/100)
 data={'scope':'synthetic calibration tests only; NOT measured accuracy','rejections':fails,
  'synthetic_points_mm':[a[0]/100 for a in d['knots']],'ideal_kinematic_interpolation_max_mm':round(max(errors),4),
  'servo_records':len(s),'current_records':len(i)}
 (c.base/'reports/calibration-tests.json').write_text(json.dumps(data,indent=2),encoding='utf8')
 print(data)
if __name__=='__main__':trial()
