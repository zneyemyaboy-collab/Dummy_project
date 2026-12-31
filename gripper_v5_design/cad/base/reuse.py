"""Reused GV4S geometry. Dimensions in mm. No reduction fitted to J6 in GV5."""
from pathlib import Path
import numpy as np
import math, json, sys, cadquery as cq
from functools import lru_cache
from itertools import combinations
import legacy as old
ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'output'
def xyz(t): return tuple(round(v,4) for v in t)
def bounds(s):
 b=s.BoundingBox()
 return xyz([b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax])
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
def overlap(a,b):
 v=0.
 for p in a.Solids():
  r=p.BoundingBox()
  for q in b.Solids():
   t=q.BoundingBox()
   if min(min(getattr(r,i+'max'),getattr(t,i+'max'))-max(getattr(r,i+'min'),getattr(t,i+'min')) for i in 'xyz')<1e-5: continue
   op=BRepAlgoAPI_Common(p.wrapped,q.wrapped)
   if not op.IsDone(): raise ValueError('boolean failed')
   v+=sum(abs(i.Volume()) for i in cq.Shape.cast(op.Shape()).Solids())
 return v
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
def servo():
 # simple envelope centered at the output spline. Bare body + ears, wire excluded
 b=box(SERVO_X-20.35,SERVO_X+20.35,-9.85,9.85,FWD,44.4,1.2)
 b=fuse(b,box(SERVO_X-27.2,SERVO_X+27.2,-9.85,9.85,34,36.6,.8),cyl(6,44.4,46),cyl(2.95,46,SPLINE_Z))
 # Nominal M3 x 4.5 threaded shaft. Check thread form and depth before making 06.
 return cut(b,cyl(1.25,44.5,50),*insert_holes(servo_pts(),2,33,38))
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
def check(p,skip=False):
 hits=[]
 b={n:s.BoundingBox() for n,(s,_) in p.items()}
 for i,j in combinations(p,2):
  if skip and not any(x.startswith(('07','08','06','REF-Block','REF-Roll','REF-Wash','REF-25T')) for x in (i,j)): continue
  if min(min(getattr(b[i],k+'max'),getattr(b[j],k+'max'))-max(getattr(b[i],k+'min'),getattr(b[j],k+'min')) for k in 'xyz')<1e-5: continue
  v=overlap(p[i][0],p[j][0])
  if v>1e-5:hits.append((i,j,round(v,5)))
 return hits
def screw(x,y,z,t,L,r1,r2,h,cs=False,reverse=False):
 # z seating plane, t +1 above or -1 below; cs refs are top flush surfaces
 z0=z-(h if cs else 0.)
 sh=cyl(r1,z0-(L-h if cs else L),z0)
 hd=cone(r1,r2,z0,z0+h) if cs else cyl(r2,z0,z0+h)
 sc=fuse(sh,hd)
 if t<0:sc=sc.rotate((0,0,z),(1,0,z),180)
 return shift(sc,x,y)
def hardware(gap):
 c,angle,y=kin(gap)
 d={}
 def group(name,sites,z,t,L,r1=1.48,r2=2.75,h=3,cs=False):
  for ix,(x,Y) in enumerate(sites):
   d['HW-'+name+'-'+str(ix+1)]=(screw(x,Y,z,t,L,r1,r2,h,cs),dark if not cs else alloy)
 group('Mount',ring(6.5,(90,210,330)),4,1,10,1.21,3,1.5,True)
 group('Rear',four(25,12.85),0,-1,8)
 group('Servo',servo_pts(),36.6,1,8)
 group('Tray',four(30,13.1),45,1,10)
 group('Disc',ring(7,[angle+i for i in (0,90,180,270)]),55,1,6,1.21,2.98,1.5,True)
 group('Rollers',[(c-MID,y),(MID-c,-y)],59,1,7,1.22,2.65,2)
 for x in old.P.RAIL_HOLES_X:group('Rail'+str(x),[(x,0)],73.5,1,14 if abs(x) in (22.5,37.5) else 6,.98,1.86,1.95)
 for sign,n in [(1,'R'),(-1,'L')]:
  group('Slider'+n,[(sign*c+x,Y) for x,Y in four(4,6)],83.2,1,6,.78,2,1.1,True)
 return d
