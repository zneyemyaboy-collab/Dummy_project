"""S62 controller carrier for the stationary J5 rear cover. Local u/v/h marked in the drawing.
u = Z_tool+190.60, v = 14-Y_tool and h = X_tool+30.0. All in millimetres.
The four M3 x 25 screws in the source arm are replaced during assembly of this option.
"""
from model import *
from publish import stepcheck,stl,assembly
from survey import read,stem
from fit_arm import gap_between
spec=json.loads((OUT/'pcb/S62/design.json').read_text('utf8'))
SEATS=[(u,v)for u in (27,53)for v in (1,27)]
HT=-2.3
FIX=[131,132,133,134]
DNP={'A':('R5','JP1','R40','R38','U7','C28','D5'),'B':('R5','JP1','R40','U8','C29','R32','R33','R41')}
def worldmap(a):
 return old.xform(a,[[0,0,1,-30.],[0,-1,0,14.],[1,0,0,-190.60]])
@lru_cache(None)
def pcb():
 pts=[tuple(v) for v in spec['outline']]
 b=cq.Workplane('XY').polyline(pts).close().extrude(-1.6).val()
 for c in spec['parts']:
  for p in c['pads']:
   if p['drill']>0:b=cut(b,cyl(p['drill']/2,-1.8,.1,p['x'],p['y']))
 return b
@lru_cache(None)
def tray():
 # Pocket is open towards the motor, components facing inboard.
 b=box(-2.0,64.,-3.3,31.3,-4.70,2.28,3.8)
 b=cut(b,box(-.27,62.27,-.25,28.25,-3.25,3.,1.57))
 # Cut away heavy side webs, preserving the four bosses.
 for y in (-2.72,30.72):
  b=cut(b,slot(12.6,y,-5.,2.65,19.4,3.0,0),slot(40.,y,-5.,2.65,16.30,3.,0))
 for x,y in SEATS:
  b=fuse(b,cyl(4.20,-4.70,-1.60,x,y))
  b=cut(b,cyl(1.69,-5.,4.,x,y),cyl(3.00,-5.,HT,x,y),cyl(3.04,-1.60,2.5,x,y))
  # A shoulder supports only the edge of the notch.
  b=cut(b,cyl(4.65,.0,2.4,x,y))
 # Cable notches toward fixed pigtails, without an upright connector in the wrist clearance.
 b=cut(b,box(-3.,.10,.95,8.75,-1.38,3.,.25),box(61.91,65.,20.35,27.93,-1.38,3.,.23))
 for u in [6.,10.,14.,18.,22.,26.,30.,34.,38.,42.,46.,50.,54.,58.]:
  length=9.2 if u in (26.,54.) else 15.5
  b=cut(b,slot(u,14,-5.,1.48,length,-3.12,79))
 return b
def shoulder(x,y):
 a=fuse(cyl(2.75,-1.6,7.7,x,y),cyl(4.02,.04,1.06,x,y))
 return cut(a,cyl(1.64,-2.,8.1,x,y))
def board(k):
 q={'S62-PCB':(pcb(),(.05,.23,.215))}
 for u in spec['parts']:
  if u['ref'] in DNP[k]:continue
  x,y,w,h,t=u['body']
  if u['pkg'] in ('TP','SWD5'):
   for a in u['pads']:
    q['EC-'+u['ref']+'-'+a['num']]=(cyl(.515,0,.035,a['x'],a['y']),copper)
   continue
  color=graphite if u['ref'].startswith(('U','R','D')) else copper if u['ref'].startswith('C') else silver
  if u['pkg']=='ALU5':s=cyl(w/2,0,t,x,y)
  else:s=box(x-w/2,x+w/2,y-h/2,y+h/2,0,t,min(.32,w*.21,h*.21))
  q['EC-'+u['ref']]=(s,color)
 return q
@lru_cache(None)
def mount(k='B'):
 q=board(k);q['S01-Vented-tray']=(tray(),graphite)
 for j,(x,y) in enumerate(SEATS):
  q[f'S02-Shoulder-{j}']=(shoulder(x,y),silver)
  q[f'HS-35-{j}']=(screw(x,y,HT,-1,35,1.22,2.75,2.21),iron)
 return q
@lru_cache(None)
def posed(k):return {n:(worldmap(s),c) for n,(s,c) in mount(k).items()}
def check(k,m):
 h,c=collisions(m,lambda a,b:not (a.startswith('EC-') and b.startswith('EC-')))
 boxes={n:bounds(s) for n,(s,c)in m.items()}
 names=stem();ct=0
 for id,(name,bb)in names.items():
  if int(id) in FIX:continue
  hit=[n for n,b in boxes.items()if gap_between(bb,b)<-.001]
  if not hit:continue
  s=read(id)
  for n in hit:
   v=overlap(s,m[n][0]);ct+=1
   if v>.001:h.append([id,n,round(v,5)]);print('existing',h[-1],flush=True)
 print('carrier',k,'pairs',c,ct,'hits',h,flush=True)
 return {'check':k,'pairs':c,'arm_pairs':ct,'hits':h,'replaced':FIX}
def main():
 import render
 t=tray()
 print('tray',t.isValid(),len(t.Solids()),bounds(t),flush=True)
 k='B'
 m=posed(k);q=check(k,m)
 write('carrier-trial.json',q)
 a=mount(k)
 render.render(list(a.values()),str(ROOT/'work/S62.png'),views=['+z','iso','-z'],size=(514,390),custom_views={'iso':((-.2,-.75,1.3),(0,1,0))},edges=False,zoom=1.08)
if __name__=='__main__':main()
