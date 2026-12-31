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
def flange():
 # Four screws come from the rear outside the 30.5 gearbox body.
 b=fuse(box(-37,37,-19,19,0,4,4),cyl(4.47,-2.4,0))
 tools=[cyl(1.5,-3,5)]
 for x,y in ring(6.5,(90,210,330)):
  tools += [cyl(1.65,-.1,4.1,x,y),cone(1.65,3.2,2.45,4,x,y)]
 for x,y in four(32,14):tools.append(cyl(1.7,-.1,4.1,x,y))
 for i in [-1,1]:
  tools.append(box(*sorted([12*i,27*i]),-9,9,-1,5,3))
  tools.append(slot(0,14*i,-1,4.6,34,5,0))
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
 # Lower red servo enclosure, z4..40. Open top, cable and ventilation apertures.
 b=box(-45,45,-19,19,4,40,4)
 b=cut(b,box(-39.2,39.2,-11,11,3,41,1.4),
       box(-40,40,-16,16,10,41,1.5))
 # Seating rails for 2 servo ears. Close body fit; independent M3 insert pilots.
 b=fuse(b,box(-39,-31.2,-12,12,4,34,1),box(10.8,18.1,-12,12,4,34,1))
 tools=insert_holes(servo_pts(),2.05,27,35)
 tools+=insert_holes(four(32,14),2.05,3,9.4)
 # Ensure material around four top inserts
 b=fuse(b,*[cyl(4.0,30,40,x,y) for x,y in four(40,14)])
 tools+=insert_holes(four(40,14),2.05,33,41)
 # Cable exits on servo output side through a through-groove up to open face
 tools += [box(10.6,46,-3.45,3.45,8.5,16.5),box(20,46,-9,9,18.5,34.5,1),box(-46,-38.9,-8.5,8.5,12,30,1)]
 for x in (-26,-13,0,13,26):
  tools.append(cq.Workplane('XZ').slot2D(17,5,70).extrude(43).translate((x,21.5,23)).val())
 return cut(b,*tools)
@lru_cache(None)
def tray():
 # End pillars carry a separate rail bridge. Long walls wrap the rocker linkage.
 b=box(-65,65,-30,30,40,44,4)
 b=cut(b,box(-31.1,11.1,-10.6,10.6,39,45,1),*insert_holes(four(40,14),1.7,39,45))
 for x in (-1,1):
  b=cut(b,*[slot(x*41,y*22,39,7,20,45,0) for y in (-1,1)])
  b=cut(b,slot(0,x*21.5,39,7,54,45,0))
 rim=cut(box(-65,65,-30,30,44,65,4),box(-54,54,-27.7,27.7,43,66,1))
 b=fuse(b,rim)
 tools=insert_holes(four(59.5,16),2.05,58.8,65.5)
 for s in (-1,1):
  tools+=[slot(s*59.5,0,39,5.0,19,66)]
 # Lightweight rear end pockets; keep closed end walls and posts under screws
 for i in (-1,1):
  for j in (-1,1):
   tools += [box(*sorted((55.8*i,63.2*i)),*sorted((20*j,27*j)),39,63,1.2)]
 return cut(b,*tools)
@lru_cache(None)
def bridge():
 b=box(-65,65,-6,6,65,71,1)
 for s in (-1,1):
  b=fuse(b,box(*sorted([54*s,65*s]),-24,24,65,71,2),
         box(*sorted([60.4*s,65*s]),-8,8,71,77,1))
 # Seat for optional 16 mm custom magnetic angle board with 12x12 hole square
 b=fuse(b,box(-9,9,-8.8,8.8,65,71,1.5))
 return cut(b,*insert_holes(four(6,6),.85,64,69.4),*insert_holes(four(59.5,16),1.7,64,72),
            *insert_holes([(p,0) for p in old.P.RAIL_HOLES_X],1.6,65.8,72))
@lru_cache(None)
def carriage():
 # One interchangeable finger and slotted follower. Mirror by rotation about z.
 f=box(-12,10,-10,14.2,79,83.2,1.4)
 f=fuse(f,box(-14,-6.5,-10,10,79,137.2,.8))
 # Outside stiffening ribs stop clear of the M2 screw heads
 for y in (-2.0,):
  f=fuse(f,poly_y([(-6.6,83.1),(8,83.1),(-6.6,111)],y,4))
 arm=box(-38,4,4.7,26.9,55.6,61,1.5)
 arm=cut(arm,slot(-31,15.75,55,8.25,18.1,62))
 # Cut mass relief OUTSIDE the travel slot
 arm=cut(arm,box(-23,-11,9.7,22,55,62,2))
 f=fuse(f,arm,box(-10,4,9.6,26.9,61,80.5,1.4))
 # blind relief opening on the outside of the upright
 f=cut(f,box(-7,.9,14,28,64,76,1.1))
 for x,y in four(4,6):
  f=cut(f,cyl(1.15,78,84,x,y),cone(1.15,2.25,82.1,83.2,x,y))
 # pad pocket: 1.5 thick -> 0.5 proud
 return cut(f,box(-14.7,-13,-8.15,8.15,94.85,135.15))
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
    '03-ServoShell':(cradle(),ruby),'04-Guard':(tray(),onyx),
    '05-RailBridge':(bridge(),ruby),'06-Rocker':(rot(rocker(),theta),copper),
    'REF-Servo':(servo(),dark),'REF-25T':(rot(disc(),theta),alloy),
    'REF-Rail':(rail(),alloy)}
 for dx,end in [(1,'R'),(-1,'L')]:
  for key,obj,col,pos in [('07-Jaw',carriage(),dark,c),('08-Pad',pad(),green,c),
                           ('REF-Block',block(),alloy,c),('REF-Roller',roller(),alloy,c-MID),
                           ('REF-Washer',boss(),alloy,c-MID)]:
   t=shift(obj,pos, y if pos!=c else 0)
   p[key+'-'+end]=(t if dx==1 else rot(t),col)
 return p
def export(parts,path):
 asm=cq.Assembly(name='GV4_Design_Review')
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
