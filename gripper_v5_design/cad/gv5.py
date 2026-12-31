"""GV5 direct drive parallel hand. CAD datum is back face of flange at z=0.
Local x is opening, y thickness. Physical drawings govern actual component limits.
"""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent/'base'))
from reuse import *
from into_arm import tf
ZL=4.5
SPAN=66.0
RAILZ=71+ZL
Z_TCP=120.
Z_TIP=141.7
MOUNT=12.5
BORE=5.04
BRD_Y=-19.5
W=76; H=34
PCB_HOLES=four(31,9)
PIN_C=(0,0,0)
steel=(.43,.51,.56)
pcb=(.06,.35,.30)
pin=(.82,.63,.26)
cyan=(.125,.58,.60)
soft=(.23,.30,.34)
def axis_x(r,x,X,y,z):
 return cq.Solid.makeCylinder(r,X-x,cq.Vector(x,y,z),cq.Vector(1,0,0))
def axis_y(r,y,Y,x,z):
 return cq.Solid.makeCylinder(r,Y-y,cq.Vector(x,y,z),cq.Vector(0,1,0))
def yz_case(w,h,low,high,r,xc=0,zc=21):
 return box(xc-w/2,xc+w/2,zc-h/2,zc+h/2,-high,-low,r).rotate((0,0,0),(1,0,0),90)
@lru_cache(None)
def j6parts():
 from into_arm import tf
 mat=old.invert(tf())
 return tuple(old.xform(old.load_brep(str(old.BASE/(n+'.brep'))),mat) for n in ['motor','housing'])
@lru_cache(None)
def hub():
 # Slit on the +y side. M3 pinch and one M3 flat point, axis normal to the D flat.
 a=fuse(box(-29.6,29.6,-16.45,16.45,1,4,4),cyl(10.4,-11,1))
 a=cut(a,cyl(BORE/2,-12,5),cone(2.92,2.52,-11,-10.6),box(-.5,.5,0,18,-12,5),
       axis_x(1.25,-12,0,6.5,-5.7),axis_x(1.7,0,12,6.5,-5.7),axis_x(2.95,3.8,12,6.5,-5.7),
       axis_x(1.25,0,12,0,-5.7),*insert_holes(four(25,12.85),1.7,-1,5))
 for k in (-1,1):
  a=cut(a,box(*sorted([11.4*k,26.7*k]),-8,8,-1,5,3.5),slot(k*14,12.8,-1,3.65,13,5,0))
 return cut(a,slot(0,-13.1,-1,3.6,34,5,0))
@lru_cache(None)
def case():
 from cage import skeleton
 a=skeleton()
 # PCB mounting bosses offset from the heatset inserts on front and rear.
 for x,dz in PCB_HOLES:
  z=21+dz
  a=fuse(a,axis_y(3.25,BRD_Y,-11.1,x,z))
  a=cut(a,axis_y(1.60,BRD_Y-1,-13.95,x,z))
 return a
@lru_cache(None)
def collar():
 a=tray()
 for k in (-1,1):
  # Extend pillars by the magnet stack and re-cut full blind insert holes.
  a=fuse(a,box(*sorted([26.4*k,41.5*k]),-4,4,64.9,65+ZL,1.4),
           box(*sorted([19*k,32*k]),-4,4,64.9,65+ZL,1.1))
  for u in (22.5,37.5):
   a=cut(a,cyl(1.6,58.5,66+ZL,k*u))
 # Relief bores between the insert columns, out of the active roller envelope.
  a=cut(a,axis_y(3.6,-6,6,k*31,62),axis_y(3.0,-6,6,k*34.5,51))
 for k in (-1,1):
  a=cut(a,slot(0,15.38*k,39,5.65,28,46,0))
 for x in (-36.65,36.65):
  for y in (-9.95,9.95):a=cut(a,cyl(3.15,39,46,x,y))
 a=cut(a,box(13,23.3,-9.45,9.45,39,46,3.5))
 return a
@lru_cache(None)
def beam():
 # include central support, four pilot holes for M1.6 plastics screws
 return shift(bridge(),0,0,ZL)
@lru_cache(None)
def slide():
 # Right finger half, centred on slide. Left is identical rotated 180 degrees.
 f=box(-12,10,-10,14.2,83.5,87.7,1.4)
 f=fuse(f,box(-14,-6.5,-9.4,9.4,83.5,99.8,1))
 arm=box(-38,4,4.7,26.9,55.6,61,3.55)
 arm=cut(arm,slot(-31,15.75,55,8.25,18.1,62),
         box(-23,-10,8,23.6,55,62,3.7))
 f=fuse(f,arm,box(-10,4,9.6,26.9,61,85,2.5))
 f=cut(f,box(-7,.9,14,28,64,80.5,1.7))
 for x,y in four(4,6):
  f=cut(f,cyl(1.15,83,89,x,y),cone(1.15,2.25,86.6,87.7,x,y))
 for y in [-5.2,5.2]:
  for z in [91.2,97]:
   f=cut(f,axis_x(1.60,-11.65,-6,y,z))
 return cut(f,poly_y([(-12,77.5),(-12,85.5),(5,85.5),(5,71.5)],18,10))
@lru_cache(None)
def blade():
 # Joint bears on top of the slide, four M2 screws on its side.
 b=fuse(box(-14,-6.5,-9.4,9.4,99.8,Z_TIP,1.2),box(-6.5,-2.5,-9.4,9.4,88.5,105.3,.75),
   box(-8,-4,-8.65,8.65,99.8,105.3),
   poly_y([(-6.6,99.8),(-6.6,124),(7.8,91),(7.8,88.6),(-2.6,88.6),(-2.6,99.8)],-1.5,3))
 b=cut(b,poly_y([(-6.49,106),(-6.49,115.4),(-2.1,106)],-2,4),
    box(-14.7,-13,-8.15,8.15,99.85,140.15),
    poly_y([(-5,133),(-5,143),(-10.8,143)],-11,22))
 for y in [-5.2,5.2]:
  for z in [91.2,97]:b=cut(b,axis_x(1.12,-6.6,-2.3,y,z))
 return b
@lru_cache(None)
def shoe():
 return box(-14.5,-13,-8,8,100,140)
@lru_cache(None)
def cap():
 # Through-bolted nonmagnetic (POM or hard anodized 6061) magnet cup.
 a=fuse(cyl(3.1,52,55),cyl(3.8,55,61.6),cyl(6.3,61.6,65.35))
 return cut(a,cyl(1.64,51,62.9),cone(1.64,3.15,61.14,62.65),
  cyl(5.05,62.65,66))
@lru_cache(None)
def sensor():
 # 1.0 mm daughterboard. Copper component face is -Z.
 s=fuse(box(-8,8,-8,8,68.5,69.5,1.2),box(-3.6,3.6,-32.5,-7,68.5,69.5,1))
 return cut(s,*insert_holes(four(6,6),.95,68,70),
      *[cyl(.39,68,70,x,y) for x in (-2,0,2) for y in (-30.75,-28.75)])
@lru_cache(None)
def main_pcb():
 return cut(yz_case(W,H,BRD_Y-1.6,BRD_Y,2),*[axis_y(1.18,-22,-19,x,z+21) for x,z in PCB_HOLES])
@lru_cache(None)
def lid():
 # Shared M2 fasteners pass through the plastic pillars and main PCB.
 a=cut(yz_case(80,37.4,-36.7,-18.9,3),yz_case(76.9,34.9,-35.1,-18.4,2.1))
 for x,dz in PCB_HOLES:
  z=21+dz
  a=fuse(a,axis_y(2.70,-35.2,-21.1,x,z))
  a=cut(a,axis_y(1.18,-37,-20,x,z))
 # individual harness windows; removable cover for SWD and probes
 for x,X,z,Z in [(-38,-25,14.4,27.4),(23.8,37,15.5,26.5),(-8.4,8.4,30.65,41)]:
  a=cut(a,box(x,X,-38,-31,z,Z,0.75))
 # cable channels in wall top & right
 a=cut(a,box(-8.4,8.4,-35.2,-23,37,41,.8),box(37.8,41,-34,-22,14.5,26.5,.9))
 for x in [-22,-17.6,-13.2,-8.8,-4.4,0,4.4,8.8,13.2,17.6,22]:
  for z in (11.5,24.6):
   a=cut(a,axis_y(1.05,-38,-34,x,z-3),axis_y(1.05,-38,-34,x,z+3),
         box(x-1.05,x+1.05,-38,-34,z-3,z+3))
 for x in (-18,18):
  a=cut(a,box(x-9,x+9,-33,-25,37.8,41,1.4),box(x-9,x+9,-33,-25,0,4.2,1.4))
 return a
@lru_cache(None)
def static():
 p={'01-DirectHub':(hub(),alloy),'02-ServoCage':(case(),dark),'03-Collar':(collar(),ruby),
    '04-RailBridge':(beam(),onyx),'09-ControllerLid':(lid(),dark),
    'PCB-A':(main_pcb(),pcb),'PCB-B':(sensor(),pcb),
    'REF-Servo':(servo(),dark),'REF-Rail':(shift(rail(),0,0,ZL),alloy)}
 p['HW-Pinch']=(fuse(axis_x(1.22,-6.2,3.8,6.5,-5.7),axis_x(2.75,3.8,6.8,6.5,-5.7)),steel)
 p['HW-Dflat']=(axis_x(1.22,2,10,0,-5.7),steel)
 for j,(x,z) in enumerate(PCB_HOLES):
  p[f'HW-Case-{j+1}']=(fuse(axis_y(.97,-36.7,-14.7,x,21+z),axis_y(1.95,-38.7,-36.7,x,21+z)),alloy)
 for j,(x,y) in enumerate(four(6,6)):
  p[f'HW-Sensor-{j+1}']=(screw(x,y,68.5,-1,5,.77,1.55,1.45),steel)
 return p
@lru_cache(None)
def rotating():
 p={'05-Rocker':(rocker(),copper),'REF-Disc':(disc(),alloy),
    '06-Cup':(cap(),alloy),'REF-Magnet':(cyl(5,62.70,65.2),steel),
    'HW-Centre':(screw(0,0,62.65,1,18,1.21,2.96,1.75,True),dark)}
 for i,y in enumerate((20,-20)):
  p['REF-Roller-'+str(i)]=(shift(roller(),0,y),alloy)
  p['REF-Washer-'+str(i)]=(shift(boss(),0,y),copper)
  p['HW-Roller-'+str(i)]=(screw(0,y,59,1,7,1.22,2.65,2),steel)
 for i,(x,y) in enumerate(ring(7,(0,90,180,270))):
  p['HW-Disc-'+str(i)]=(screw(x,y,55,1,6,1.21,2.98,1.5,True),steel)
 return p
@lru_cache(None)
def sliding():
 p={'07-Carriage':(slide(),onyx),'08-Finger':(blade(),dark),'10-Pad':(shoe(),soft),
    'REF-Block':(shift(block(),0,0,ZL),steel)}
 for i,(x,y) in enumerate(four(4,6)):p[f'HW-Slider-{i+1}']=(screw(x,y,87.7,1,6,.78,2,1.1,True),alloy)
 for i,(y,z) in enumerate([(y,z) for y in (-5.2,5.2) for z in (91.2,97)]):
  p[f'HW-Tip-{i+1}']=(fuse(axis_x(.96,-10.5,-2.5,y,z),axis_x(1.9,-2.5,-.5,y,z)),alloy)
 return p
@lru_cache(None)
def fixed():
 p=static().copy()
 for n,(s,col) in hardware(33).items():
  if n.startswith(('HW-Tray','HW-Servo')):p[n]=(s,col)
  if n.startswith('HW-Rear'):p[n]=(shift(s,0,0,1),col)
  if n.startswith('HW-Rail'):p[n]=(shift(s,0,0,ZL),col)
 return p
def components(gap,board=True):
 c,theta,yy=kin(gap)
 p=fixed().copy()
 for n,(s,col) in rotating().items():p[n]=(rot(s,theta),col)
 for suf in ('R','L'):
  for n,(s,col) in sliding().items():
   u=shift(s,c)
   p[n+'-'+suf]=(u if suf=='R' else rot(u),col)
 if board:
  from enclosure import population
  p.update(population())
 return p
def partmap():
 return {n:(s,col) for n,(s,col) in {**fixed(),**rotating(),**sliding()}.items() if n[:2].isdigit()}
if __name__=='__main__':
 p=components(33,False)
 for n,(s,col) in p.items():
  if n[:2].isdigit():print(n,round(s.Volume(),2),s.isValid(),len(s.Solids()),bounds(s),flush=True)
 p['arm-motor']=(j6parts()[0],steel);p['arm-body']=(j6parts()[1],dark)
 print('interference',check(p),flush=True)
