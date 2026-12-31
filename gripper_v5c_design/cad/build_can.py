"""Build a B CAN review from the original unmodified Dummy V2 assembly.
All lengths in mm. MKS packages and cable stubs are fit envelopes.
"""
from camera import *
from publish import assembly,stepcheck,stl,components,publish,tools
from install import physicalcheck,install
from survey import read,stem
def build():
 p=B.items(33,False)
 report={}
 for g in (33,0,16,49,66):
  q=B.items(g,False)
  h,c=collisions(q,lambda i,j:g==33 or B.motion(i)!=B.motion(j))
  report[str(g)]={'contacts':c,'hits':h}
  print(g,'body',c,h,flush=True)
  assert not h
 cache('B')
 pm=kit('B')
 for a in [44.,40.,54.]:
  q=setup('B',33,a)
  def cond(i,j):
   if not (i.startswith('K') or j.startswith('K')):return False
   return a==44 or (i in carrier())!=(j in carrier())
  h,c=collisions(q,cond)
  print('camera',a,c,h,flush=True)
  report['cam'+str(a)]={'contacts':c,'hits':h}
  assert not h
 assert all('S62' not in n and 'HS-35' not in n and 'RS485' not in n for n in setup('B'))
 print('assembly validated',flush=True)
 write('mechanism.json',report)
 mesh('KB',pm)
 write('KB-parts.json',{n:dict(mm3=s.Volume(),center=s.Center().toTuple(),bounds=bounds(s),moving_angle=n in carrier())for n,(s,c)in pm.items()})
 physicalcheck()
 components('B')
 f=OUT/'camera';f.mkdir(exist_ok=True)
 checks={}
 for n,s,d in [('K01-Saddle',cradle(),f),('K02-B-Yoke',shoe('B'),f),('00-Pilot56',spacer(),OUT/'common')]:
  t=checks[n]=stepcheck(s,d/(n+'.step'));t['mesh']=stl(s,d/(n+'.stl'));assert not t['mesh']['bad_directed_edges']and t['step_readback']
 for n,s in tools().items():
  if n.startswith(('00','01','03','05')):checks[n]=stl(s,OUT/'fit'/(n+'.stl'))
 checks['kit']=assembly(pm,f/'K230-B-44deg.step','Camera-28D')
 checks['hand']=assembly(setup('B'),OUT/'B'/'GV5C-B-K230.step','GV5C-B-44deg')
 pack={n:t for n,t in model('B').items() if n.startswith(('B02','B01','REF-28D','BC-','HW-Tie','REF-2830'))}
 checks['unit']=assembly(pack,OUT/'B'/'CAN28D-tail.step','NEMA11-CAN-tail')
 write('kit.json',checks)
 publish('B')
 install('B')
if __name__=='__main__':build()
