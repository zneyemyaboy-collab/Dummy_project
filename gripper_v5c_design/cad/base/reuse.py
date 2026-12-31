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
TUBE=6.22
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
 a=fuse(cyl(11.2,52,55),slot(0,0,52,8,48,55))
 tools=[cyl(3.3,51,56)]
 for x,y in ring(7,(0,90,180,270)):
  tools += [cyl(1.65,51,56,x,y),cone(1.65,3.1,53.55,55,x,y)]
 return cut(a,*tools,cyl(1.25,51,56,0,R),cyl(1.25,51,56,0,-R))
@lru_cache(None)
def block(): return shift(old.block(0).val(),0,0,71-old.P.Z_RAIL0)
def screw(x,y,z,t,L,r1,r2,h,cs=False,reverse=False):
 # z seating plane, t +1 above or -1 below; cs refs are top flush surfaces
 z0=z-(h if cs else 0.)
 sh=cyl(r1,z0-(L-h if cs else L),z0)
 hd=cone(r1,r2,z0,z0+h) if cs else cyl(r2,z0,z0+h)
 sc=fuse(sh,hd)
 if t<0:sc=sc.rotate((0,0,z),(1,0,z),180)
 return shift(sc,x,y)
