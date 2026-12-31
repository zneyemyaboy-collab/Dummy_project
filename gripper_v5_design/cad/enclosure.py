"""Own component envelopes generated from the same coordinate records as the PCB.
No undisclosed vendor solid models or fabricated harness geometry.
"""
from gv5 import *
sys.path.insert(0,str(ROOT/'electronics'))
import design
from collections import defaultdict
def color(r,u):
 if u.pkg=='SIP12':return (.07,.29,.28)
 if u.pkg=='RAD65':return (.17,.2,.26)
 if u.pkg=='RGE24':return (.13,.13,.18)
 if u.ref.startswith('C'):return (.78,.62,.35)
 if u.ref.startswith('U'):return (.12,.13,.14)
 if u.ref=='J2' or u.ref.startswith('JP'):return (.09,.1,.11)
 if u.ref.startswith('J'):return (.92,.91,.83)
 if u.ref.startswith(('D','R')):return (.19,.21,.24)
 if u.ref.startswith('L'):return (.18,.69,.38)
 if u.ref.startswith('TP'):return pin
 return steel
def map_a(s):
 # PCB XY top view coordinates, -Z normal? transform u->x, v->-z, height->-y.
 return s.rotate((0,0,0),(1,0,0),-90).mirror('XZ').translate((-38,BRD_Y-1.6,38))
def a_box(x,y,x1,y1,h=0,H=.1):
 return box(x-38,x1-38,BRD_Y-1.6-H,BRD_Y-1.6-h,38-y1,38-y)
def topbox(board,x,y,w,t,h,z0=0):
 if board=='A':return a_box(x-w/2,y-t/2,x+w/2,y+t/2,z0,h)
 return box(8-x-w/2,8-x+w/2,8-y-t/2,8-y+t/2,68.5-h,68.5-z0)
@lru_cache(None)
def population():
 p={}
 for b in [design.controller(),design.pickup()]:
  for r,u in b.parts.items():
   if u.pkg.startswith('M') or 'DNP' in u.val:continue
   x,y,w,t,h=u.body
   s=topbox(b.tag,x,y,w,t,h)
   if u.pkg=='RAD65':s=axis_y(w/2,BRD_Y-1.6-h,BRD_Y-1.6,x-38,38-y)
   if u.pkg in ('ZH6','PH6'):
    s=cut(s,topbox(b.tag,x,y,w-1.2,t-1.15,h+.5,1.3))
   p[f'EC-{b.tag}-{r}']=(s,color(r,u))
   if u.pkg in ('ZH6','PH6'):
    pins=[topbox(b.tag,a.x,a.y,.52,.55,h-.55,1.3) for a in u.pads]
    p[f'EC-{b.tag}-{r}-pins']=(cq.Compound.makeCompound(pins),pin)
 return p
def cable_sweep():
 # Entry space outside each shell for removable plug. Not a cable swept-volume model.
 return {'INPUT':a_box(.75,11.1,12.4,19.1,6.2,24),'SERVO':a_box(64.6,13.9,73.8,19.8,9.05,24),
 'SPI':a_box(30.4,.2,45.6,6.5,6.55,24),
 'TAIL':box(-3.1,3.1,-32.0,-28.0,40.25,68.0),
 'WIRING':box(11.5,41,-3,3,9.3,15.0)}
def mapcheck():
 for b in [design.controller(),design.pickup()]:
  for k,u in b.parts.items():
   if k.startswith('H') or u.pkg=='WIRE6':
    for a in u.pads:
     s=axis_y(a.drill/2-.005,-21.2,-19.49,a.x-38,38-a.y) if b.tag=='A' else cyl(a.drill/2-.005,68,70,8-a.x,8-a.y)
     assert overlap(main_pcb() if b.tag=='A' else sensor(),s)<1.e-6,k
def check_enclosure():
 mapcheck()
 p=components(33)
 report={}
 for k,w in cable_sweep().items():
  hits={}
  for n,(s,col) in p.items():
   if n.startswith('EC-') and k=='TAIL' and n=='EC-B-J1':continue
   v=overlap(w,s)
   if v>.001:hits[n]=round(v,4)
  report[k]=hits
 print('Harness corridors (not installed cables)',report,flush=True)
 (ROOT/'reports'/'access-plugs.json').write_text(json.dumps(report,indent=2))
 assert not any(report.values())
if __name__=='__main__':
 check_enclosure()
 from sweep import run
 run(True)
