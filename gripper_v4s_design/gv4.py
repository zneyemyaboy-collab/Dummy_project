"""GV4 / lightweight parallel jaw module. Nominal CAD review, NOT fabrication release.
Run with ../gripper_v3_design/.venv-cad/Scripts/python.exe. Units mm / deg.
z=0 is Mini8 output plane, +z towards pads. x opening, y lateral.
"""
from pathlib import Path
from itertools import combinations
import math,json,time,sys
import numpy as np
import cadquery as cq
from interface_check import old,overlap,actual,bounds
from functools import lru_cache
ROOT=Path(__file__).resolve().parent
OUT=ROOT/'review'
OUT.mkdir(exist_ok=True)
SPACER=5.6
R=20.0
TUBE=8.25
C0=14.5
MID=31.0
# All below are hypotheses until checked on the actual servo.
SERVO_X=-10.30
EAR_DX=49.5
EAR_DY=10
FWD=7.
SPLINE_Z=49.
# Fixed colors for STEP and preview
ruby=(.76,.08,.09); onyx=(.13,.16,.19); alloy=(.68,.74,.8);dark=(.24,.29,.33)
copper=(.91,.52,.19); blue=(.17,.48,.68); ivory=(.86,.89,.91); green=(.15,.49,.41)
def box(x,X,y,Y,z,Z,r=0):
 w=old.box(x,X,y,Y,z,Z)
 return (w.edges('|Z').fillet(r) if r else w).val()
def cyl(r,z,Z,x=0,y=0):return old.cyl(r,z,Z,x,y).val()
def cone(r,R,z,Z,x=0,y=0):return old.cone(r,R,z,Z,x,y).val()
def fuse(*p):return p[0].fuse(*p[1:]).clean()
def cut(a,*tools):return a.cut(*tools).clean()
def rot(a,d=180):return a.rotate((0,0,0),(0,0,1),d)
def shift(a,x,y=0,z=0):return a.translate((x,y,z))
def four(x,y):return [(i*x,j*y) for i in (-1,1) for j in (-1,1)]
def ring(r,angles):return [old.polar(r,a) for a in angles]
def slot(x,y,z,w,length,top,angle=90):
 return cq.Workplane('XY').slot2D(length,w,angle).extrude(top-z).translate((x,y,z)).val()
def insert_holes(loc,rad,z,Z):return [cyl(rad,z,Z,x,y) for x,y in loc]
def poly_y(coords,y,h):return cq.Workplane('XZ').polyline(coords).close().extrude(-h).translate((0,y,0)).val()
def servo_pts():return [(SERVO_X+x,y) for x,y in four(EAR_DX/2,EAR_DY/2)]
@lru_cache(None)
def spacer():
 # Double datum ring. 26.0 male into J6 26.10 bore. Female 26.04 for Mini8 26.00 pilot.
 z=-27.5-SPACER
 b=box(-16.6,16.6,-16.6,16.6,z,-27.5,2.2)
 b=fuse(b,cyl(13,z-1.65,z))
 b=cut(b,cyl(10.75,z-2,-26),cyl(13.02,-29.25,-27))
 return cut(b,*insert_holes(ring(18.75,(-45,135)),1.8,z-1,-27))
@lru_cache(None)
@lru_cache(None)
def flange():
 b=fuse(box(-32.0,32.0,-16.45,16.45,0,4,6),cyl(4.47,-2.4,0))
 tools=[cyl(1.5,-3,5)]
 for x,y in ring(6.5,(90,210,330)):
  tools += [cyl(1.65,-.1,4.1,x,y),cone(1.65,3.2,2.45,4,x,y)]
 for x,y in four(25,12.85):tools.append(cyl(1.7,-.1,4.1,x,y))
 for i in (-1,1):
  tools.append(box(*sorted([11.5*i,26*i]),-8.25,8.25,-1,5,3.25))
  tools.append(slot(0,12.6*i,-1,3.75,31,5,0))
 return cut(b,*tools)
@lru_cache(None)
def servo():
 # simple envelope centered at the output spline. Bare body + ears, wire excluded
 b=box(SERVO_X-20.35,SERVO_X+20.35,-9.85,9.85,FWD,44.4,1.2)
 b=fuse(b,box(SERVO_X-27.2,SERVO_X+27.2,-9.85,9.85,34,36.6,.8),cyl(6,44.4,46),cyl(2.95,46,SPLINE_Z))
 return cut(b,*insert_holes(servo_pts(),2,33,38))
@lru_cache(None)
def disc():
 a=fuse(cyl(10,49,52),cyl(5.2,46.3,49))
 return cut(a,cyl(3,46,49.1),cyl(1.65,48,53),*insert_holes(ring(7,(0,90,180,270)),1.25,48,53))
@lru_cache(None)
def rocker():
 a=fuse(cyl(11.2,52,55),slot(0,0,52,10,50,55))
 tools=[cyl(3.3,51,56)]
 for x,y in ring(7,(0,90,180,270)):
  tools += [cyl(1.65,51,56,x,y),cone(1.65,3.1,53.55,55,x,y)]
 return cut(a,*tools,cyl(1.25,51,56,0,R),cyl(1.25,51,56,0,-R))
@lru_cache(None)
def cradle():
 # Taper to the output plate. An asymmetric pocket follows the real offset servo body.
 raw=poly_y([(-32,4),(32,4),(41.5,31),(41.5,40),(-41.5,40),(-41.5,31)],-16.5,33)
 fil=[e for e in raw.Edges() if 27<e.Length()<30 and abs(e.Center().y)>16]
 b=raw.fillet(4.0,fil)
 # Keep the lower flange material around the mounting screws.
 tools=[box(-31.15,10.85,-10.4,10.4,3,41,1.1),box(-38.25,17.9,-10.45,10.45,34,41,1)]
 # Right of servo: structural web, full-through softened arch
 opening=poly_y([(19.6,9),(27.4,9),(34.6,29.4),(19.6,29.4)],-18,36)
 b=cut(b,opening.fillet(2,[e for e in opening.Edges() if e.Length()>35]))
 tools+=insert_holes(servo_pts(),2.05,27.6,35)
 tools+=insert_holes(four(25,12.85),2.05,3,9.5)
 tools+=insert_holes(four(30,13.1),2.05,33.6,41)
 # Cable exit along +x under servo mounting ears.
 tools+=[box(10.5,40,-3.5,3.5,8.4,16)]
 # Recessed side panels with two shallow swept vents on each broad side
 for k in (-1,1):
  void=poly_y([(-27,10),(11.7,10),(11.7,33),(-34,33)],-1,2)
  void=void.fillet(2.4,[e for e in void.Edges() if abs(e.Length()-2)<.01])
  tools.append(shift(void,0,k*16.4))
 for z in (18.0,23.8):
  tools.append(cq.Workplane('XZ').slot2D(28,2.5,10).extrude(41).translate((-10,20.5,z)).val())

 return cut(b,*tools)
@lru_cache(None)
def tray():
 # Low collar instead of a perimeter box. Twin posts pass between follower arms.
 b=box(-41.5,41.5,-16.5,16.5,40,45,4)
 b=fuse(b,cyl(27.2,40,45),cut(cyl(27.2,45,55),cyl(25.65,44,56)))
 b=cut(b,box(-31.15,11,-10.5,10.5,39,45.01,1.1),*insert_holes(four(30,13.1),1.7,39,46))
 for k in [-1,1]:
  b=fuse(b,box(*sorted([26.4*k,41.5*k]),-4,4,45,65,1.4))
  b=fuse(b,box(*sorted([19*k,32*k]),-4,4,55.6,65,1.1))
  b=cut(b,cyl(1.6,58.5,66,22.5*k),cyl(1.6,58.5,66,37.5*k),
    slot(0,20.5*k,39,4.5,21,46,0))
 return b
@lru_cache(None)
def bridge():
 # Four long M2 bolts pass through the rail and terminate in the supports.
 b=box(-62.9,62.9,-5.85,5.85,65,71,2.2)
 for k in [-1,1]:
  b=fuse(b,box(*sorted([60.25*k,62.9*k]),-5.75,5.75,71,76.6,1))

 b=fuse(b,box(-9,9,-8.8,8.8,65,71,2))
 return cut(b,*insert_holes(four(6,6),.85,64,69.4),
            *insert_holes([(p,0) for p in old.P.RAIL_HOLES_X if abs(p) not in (22.5,37.5)],1.6,65.8,72),
            *insert_holes([(x,0) for x in (-37.5,-22.5,22.5,37.5)],1.15,64,72))
@lru_cache(None)
def carriage():
 # One interchangeable finger and slotted follower. Mirror by rotation about z.
 f=box(-12,10,-10,14.2,79,83.2,1.4)
 f=fuse(f,box(-14,-6.5,-9.4,9.4,79,137.2,1.2))
 # Outside stiffening ribs stop clear of the M2 screw heads
 for y in (-2.0,):
  f=fuse(f,poly_y([(-6.6,83.1),(8,83.1),(8,86),(-6.6,119)],y,4))
 f=cut(f,poly_y([(-6.49,86.2),(4.35,86.2),(-6.49,110.2)],-3,6))
 f=cut(f,poly_y([(-5,130),(-5,138),(-10.5,138)],-11,22))
 arm=box(-38,4,4.7,26.9,55.6,61,3.55)
 arm=cut(arm,slot(-31,15.75,55,8.25,18.1,62))
 # Cut mass relief OUTSIDE the travel slot
 arm=cut(arm,box(-23,-10,8,23.6,55,62,3.7))
 f=fuse(f,arm,box(-10,4,9.6,26.9,61,80.5,2.5))
 # blind relief opening on the outside of the upright
 f=cut(f,box(-7,.9,14,28,64,76,1.7))
 for x,y in four(4,6):
  f=cut(f,cyl(1.15,78,84,x,y),cone(1.15,2.25,82.1,83.2,x,y))
 # pad pocket: 1.5 thick -> 0.5 proud
 return cut(f,box(-14.7,-13,-8.15,8.15,94.85,135.15),
    poly_y([(-12,73),(-12,81),(5,81),(5,67)],18,10))
@lru_cache(None)
def pad():
 return box(-14.5,-13,-8,8,95,135)
@lru_cache(None)
def rail(): return shift(old.rail().val(),0,0,71-old.P.Z_RAIL0)
@lru_cache(None)
def block(): return shift(old.block(0).val(),0,0,71-old.P.Z_RAIL0)
@lru_cache(None)
def roller():return cut(cyl(4,56,59),cyl(1.5,55,60))
@lru_cache(None)
def boss():return cut(cyl(2.1,55,56),cyl(1.55,54,57))
def kin(gap):
 if gap<0 or gap>66:raise ValueError(gap)
 c=C0+gap*.5
 a=math.asin((c-MID)/R)
 return c,-math.degrees(a),R*math.cos(a)
def items(gap):
 c,theta,y=kin(gap)
 p={'01-IndexSpacer':(spacer(),alloy),'02-OutputPlate':(flange(),onyx),
    '03-ServoShell':(cradle(),dark),'04-Guard':(tray(),ruby),
    '05-RailBridge':(bridge(),onyx),'06-Rocker':(rot(rocker(),theta),copper),
    'REF-Servo':(servo(),dark),'REF-25T':(rot(disc(),theta),alloy),
    'REF-Rail':(rail(),alloy)}
 for dx,end in [(1,'R'),(-1,'L')]:
  for key,obj,col,pos in [('07-Jaw',carriage(),onyx,c),('08-Pad',pad(),(.43,.47,.48),c),
                           ('REF-Block',block(),alloy,c),('REF-Roller',roller(),alloy,c-MID),
                           ('REF-Washer',boss(),alloy,c-MID)]:
   t=shift(obj,pos, y if pos!=c else 0)
   p[key+'-'+end]=(t if dx==1 else rot(t),col)
 return p
def export(parts,path):
 asm=cq.Assembly(name='GV4S_Design_Review')
 for name,(s,clr) in parts.items(): asm.add(s,name=name,color=cq.Color(*clr))
 asm.save(str(path))
def check(p,skip=False):
 hits=[]
 b={n:s.BoundingBox() for n,(s,_) in p.items()}
 for i,j in combinations(p,2):
  if skip and not any(x.startswith(('07','08','06','REF-Block','REF-Roll','REF-Wash','REF-25T')) for x in (i,j)): continue
  if min(min(getattr(b[i],k+'max'),getattr(b[j],k+'max'))-max(getattr(b[i],k+'min'),getattr(b[j],k+'min')) for k in 'xyz')<1e-5: continue
  v=overlap(p[i][0],p[j][0])
  if v>1e-5:hits.append((i,j,round(v,5)))
 return hits
def extras():
 # Optional feedback reserved envelope. No stock breakout is implied.
 return {'OPT-Magnet':(cyl(3,58,60.5),green),
 'OPT-Cap':(cyl(3.65,55,58),onyx),
 'OPT-PCB':(cut(box(-8,8,-8,8,63.4,65,.7),*insert_holes(four(6,6),1.08,63,66)),green),
 'OPT-AS5600':(box(-2.5,2.5,-3.1,3.1,61.7,63.4),onyx)}
def validate():
 p=items(33)
 for n,(s,col) in p.items():
  assert len(s.Solids())==1 and s.isValid(),(n,len(s.Solids()),s.isValid())
  print(n,round(s.Volume(),2))
 for g in [0,25,33,66]:
  p=items(g)
  print(g,check(p))
if __name__=='__main__': validate()
