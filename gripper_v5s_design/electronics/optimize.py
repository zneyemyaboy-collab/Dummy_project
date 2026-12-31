"""Deterministic trace order search, retaining all mandatory tracks and keep-outs."""
from route import *
from inspect_route import render
import sys,random,time,os,json
def search(start):
 b=controller();assert not layout(b);main(b);assert not dry(b)[0]
 prefix=['PG','I_SENSE','SW_EN','CMD_EN','LED_N','VS_ADC','RAW_ADC','IA_ADC','IA_OUT','SWCLK','SWDIO','BUS_TX','BUS_RX','DIR','CAN_TX','CAN_RX','FLT_N','EN_READ','NRST','CANL','CANH','AVDD','ILIM','UV','OV','SOFT','PGTH',R,S]
 order=list(dict.fromkeys(prefix+[n for n in b.nets() if n not in (V,G)]))
 seed=start
 best=9999
 t=time.monotonic()
 for it in range(8):
  b=controller();main(b);r=Engine(b);r.cache={}
  r.plane(G);r.plane(V)
  for j,n in enumerate(order):r.signal(n)
  errors,mind=dry(b)
  print('round',it,round(time.monotonic()-t,1),'lines',len(b.route),'vias',len(b.vias),'missing',r.bad,'spacing',errors[:4],flush=True)
  score=len(r.bad)+len(errors)*1.2
  if score<best:
   best=score
   for l in (0,1):render(b,BASE/'work'/f'candidate{l}.png',k=24,layer=l)
   (BASE/'work'/'candidate.json').write_text(json.dumps(dict(order=order,bad=r.bad,traces=b.route,vias=b.vias)),encoding='utf8')
  if not r.bad and not errors:
   b.save()
   (BASE/'electronics'/'route-order.json').write_text(json.dumps(order,indent=1),encoding='utf8')
   return
  if len(r.bad)==1 and r.bad[0][0]==order[0]:break
  base=list(dict.fromkeys([a for a,_ in r.bad if a not in (G,V)]))
  rng=random.Random(seed+it)
  if it>1:rng.shuffle(base)
  if it%2:base+=[n for n in order[:8]if n not in base];rng.shuffle(base)
  order=list(dict.fromkeys(base+order))
 raise RuntimeError('Inspect candidate trace fan-outs')
if __name__=='__main__':search(3)
