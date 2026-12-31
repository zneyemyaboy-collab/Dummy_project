"""A / Feather 66. Paired sector gears with outboard parallelograms.
The blade positions are driven from bar length, not by mesh interpolation.
Right is +X viewed from -Y. Z0 is the Mini8 output. CAD is a fit design.
"""
from interface import *
from teeth import A_R as R,A_Z as Z,A_L as L,A_C as C,A_OX as DX,A_OZ as DZ,A_sector
RA=R+DX
ZA=Z+DZ
TIP=38.0
TCP=23.5
FR=14.50
FT=3.0
CT=14.0
TIE=16.8
TIEZ=6.80
HORN=ring(6,(0,90,180,270))
MOTOR_PTS=[(R+x,Z+z) for x in (-22.5,7.5) for z in (-8,8)]
def state(g):
 assert -1.2<=g<=67.2
 x=C+g*.5
 a=math.asin((x-R)/L)
 return x,Z+L*math.cos(a),math.degrees(a)
def cs_y(x,z,y,t,l,r,R,h):
 return facing(screw(x,z,-y,-t,l,r,R,h,True))
def head_y(x,z,y,t,l,r,R,h):
 return facing(screw(x,z,-y,-t,l,r,R,h,False))
@lru_cache(None)
def motor():
 # Frame from the ROBOTIS XL,XC-330 step. z3.5 -> y=-11.5, z6.5 -> y=-14.5.
 arr=[[0,1,0,R],[0,0,-1,-8.],[-1,0,0,Z]]
 raw=cq.importers.importStep(str(old.BASE/'xc330.stp')).val()
 solids=[old.xform(s,arr) for s in raw.Solids()]
 assert len(solids)==15
 p={}
 for i,s in enumerate(solids):
  ident='REF-XC330-'+('%02d'%i)
  col=graphite if i<=2 else (iron if i in (3,10) else (ivory if i in (13,14) else black))
  p[ident]=(s,col)
 return p
@lru_cache(None)
def flange():
 # Low bridge: separate flat side plates bolt onto the two bottom ribs.
 b=box(-21.6,21.6,-11.5,11.5,0,4,4.2)
 b=fuse(b,cyl(11.52,0,4),box(-21.6,21.6,-10.5,10.5,1.2,4,2.3))
 for q in (-1,1):
  b=fuse(b,box(q*TIE-4.2,q*TIE+4.2,-11.5,11.5,1.7,9.3,1.15))
  b=cut(b,axis_y(1.025,-13,13,q*TIE,TIEZ),
    cyl(2.20,-1,10,q*TIE,0))
 b=output_mount(b)
 return cut(b,slot(0,0,1.0,2.3,5,5,0))
def sideplate(front):
 # Cut the center of the carrier away in non-load-bearing areas.
 y,Y=(-14,-11.5) if front else (11.5,14)
 s=xzbox(-23,23,4.0,31.25,y,Y,3.2)
 for q in (-1,1):
  s=fuse(s,xzbox(*sorted([q*18.2,q*29.15]),12.1,29.6,y,Y,3.8),axis_y(3.55,y,Y,q*RA,ZA))
 s=cut(s,axis_y(8.30,y-1,Y+1,R,Z),axis_y(1.25,y-1,Y+1,-R,Z),xzslot(-1.0,20,y-1,Y+1,6.6,15.4,90))
 for q in (-1,1):
  s=cut(s,axis_y(1.23,y-1,Y+1,q*RA,ZA),axis_y(1.38,y-1,Y+1,q*TIE,TIEZ))
  if not front:
   s=cut(s,cone_y(1.38,2.65,12.73,14,q*TIE,TIEZ))
 for x,z in MOTOR_PTS:
  s=cut(s,axis_y(1.05,y-.5,Y+.5,x,z))
  s=cut(s,cone_y(2.08,1.05,-14.,-12.97,x,z) if front else cone_y(1.05,2.08,12.97,14,x,z))
 if front:s=cut(s,axis_y(.81,-15,-11,-R+10.72,Z))
 return s
def pin_y(x,z,y,t,l=3.,w=.5):
 # Ground shoulder, stock flanged journal OD 3 mm. Plain bearing length equals bar thickness.
 a=fuse(axis_y(1.5,0,w+l+.12,0,0),axis_y(2.18,0,w,0,0))
 a=cut(a,axis_y(1.01,-1,w+l+.3,0,0))
 return shift(a if t==1 else mirror_y(a),x,y,z)
def reararm(right):
 b=fuse(axis_y(8.55,FR,FR+FT,0,0),xzslot(0,L/2,FR,FR+FT,7.3,L+7.3))
 return armcut(b,right,FR,FR+FT)
def armcut(s,right,y,Y):
 cuts=[axis_y(1.53,y-.5,Y+.5,0,L),xzslot(0,26.3,y-.5,Y+.5,3.1,26.4)]
 if right:
  cuts += [axis_y(3.15,y-.5,Y+.5,0,0)]+[axis_y(1.08,y-.5,Y+.5,x,z) for x,z in HORN]
 else:
  cuts +=[axis_y(1.53,y-.5,Y+.5,0,0)]
  for ang in (45,135,225,315):
   x,z=old.polar(5.05,ang)
   cuts.append(axis_y(1.80,y-.5,Y+.5,x,z))
 return cut(s,*cuts)
def arc_slot(x,z,r,a,A,w,y,Y):
 def p(d,R):return (x+R*math.cos(math.radians(d)),z+R*math.sin(math.radians(d)))
 q=(cq.Workplane('XZ').moveTo(*p(a,r-w)).threePointArc(p((a+A)/2,r-w),p(A,r-w)).lineTo(*p(A,r+w)).threePointArc(p((a+A)/2,r+w),p(a,r+w)).close().extrude(y-Y).translate((0,y,0)).val())
 return fuse(q,*[axis_y(w,y,Y,*p(i,r)) for i in (a,A)])
def geararm(right):
 y,Y=-FR-FT,-FR
 # Solid sector plus integral lever. 18-degree angular excess at endpoints.
 b=poly_y(A_sector(right),y,FT)
 b=fuse(b,axis_y(8.55,y,Y,0,0),xzslot(0,L/2,y,Y,7.3,L+7.3))
 if not right:
  lo=state(67.1)[2]
  hi=state(-.7)[2]
  b=cut(b,arc_slot(0,0,10.72,-lo,-hi,1.14,y-1,Y+1))
 return armcut(b,right,y,Y)
@lru_cache(None)
def link():
 a=xzslot(0,L/2,FR,FR+FT,5.5,L+5.5)
 for z in (0,L):
  a=fuse(a,axis_y(3.18,FR,FR+FT,0,z))
  a=cut(a,axis_y(1.53,FR-1,FR+FT+1,0,z))
 return cut(a,xzslot(0,L/2,FR-1,FR+FT+1,2.2,32.5))
def cap():
 # A lightweight guard over the gear mesh is not safety interlocking.
 y,Y=-20.7,-19.15
 p=(cq.Workplane('XZ').moveTo(-TIE,4.05).lineTo(TIE,4.05)
 .threePointArc((19.55,TIEZ),(18.7,8.8)).lineTo(11.25,15.9)
 .threePointArc((9.3,19.7),(9.0,24.1)).lineTo(9.,27.6)
 .threePointArc((8.0,30.0),(5.8,30.8)).lineTo(-5.8,30.8)
 .threePointArc((-8.0,30.0),(-9.0,27.6)).lineTo(-9.0,24.1)
 .threePointArc((-9.3,19.7),(-11.25,15.9)).lineTo(-18.7,8.8)
 .threePointArc((-19.55,TIEZ),(-TIE,4.05)).close().extrude(y-Y).translate((0,y,0)).val())
 for q in (-1,1):
  p=fuse(p,axis_y(2.38,Y,-14,q*TIE,TIEZ))
  p=cut(p,axis_y(1.35,y-1,-13,q*TIE,TIEZ),cone_y(2.52,1.35,y,y+1.17,q*TIE,TIEZ))
 for z,l in [(9.8,16.),(12.35,12.0),(14.9,8.)]:p=cut(p,xzslot(0,z,y-1,Y+1,1.08,l,0))
 return cut(p,xzslot(0,24.2,y-.1,y+.52,2.5,8,0))

def finger():
 # Master blade: cheek carriers are relieved from both sides. Pad and tip surfaces face X=0.
 a=(cq.Workplane('XZ').moveTo(1.25,-.75).threePointArc((2.65,-3.30),(6.08,-3.17))
    .lineTo(17.10,1.05).threePointArc((19.42,4.5),(18.29,7.1))
    .threePointArc((9.68,18.55),(7.25,36.3)).threePointArc((6.72,37.5),(5.55,TIP))
    .lineTo(1.25,TIP).close().extrude(-28.4).translate((0,-14.2,0)).val())
 # Thin outer profile, round the two edges toward a 15 mm replaceable pad.
 mask=(cq.Workplane('YZ').polyline([(-14.2,-6),(14.2,-6),(14.2,8.5),(8.,16.4),(8.,39.),(-8.,39.),(-8.,16.4),(-14.2,8.5)]).close().extrude(24).val())
 a=a.intersect(mask).clean()
 for x,z in ((C,0),(C+DX,DZ)):
  a=cut(a,axis_y(1.57,-15,15,x,z))
 # Centre clearance between aluminum/PA ears. Material kept at insert shoulders.
 a=cut(a,xzbox(.2,21.,-5.6,7.,-8,8,1.2),xzslot(9.4,12.9,-16,16,3.75,9.4,118.))
 a=cut(a,xzslot(5.10,26.,-16,16,1.72,13.50,86.))
 return a
def pad():
 a=box(0,1.25,-7.55,7.55,9.5,37.5,.36)
 for z in np.arange(11,37.4,2.):a=cut(a,axis_y(.34,-8,8,-.035,float(z)))
 return a
def prop(x,z):
 a=axis_y(3.44,-11.5,11.5,x,z)
 if x>0:a=cut(a,box(20.,24.2,-12,12,18,31))
 return cut(a,axis_y(.825,-12,12,x,z))
@lru_cache(None)
def station():
 p={
 'A01-Shoe':(flange(),iron),'A02-Cheek-front':(sideplate(True),graphite),'A03-Cheek-back':(sideplate(False),graphite),
 'A04-Guard':(cap(),graphite),'A05-Inlay':(xzslot(0,24.2,-20.72,-20.18,2.45,7.95,0),scarlet),
 'A06-Axle':(prop(-R,Z),iron),
 'A07-Post-R':(prop(RA,ZA),iron),'A06-Post-L':(prop(-RA,ZA),iron),
 'HW-Limit':(fuse(axis_y(1.,-17.25,-14,-R+10.72,Z),axis_y(.79,-14,-11.85,-R+10.72,Z)),silver)}
 for s in (1,-1):
  p[f'HW-Tie-F{s}']=(cs_y(s*TIE,TIEZ,-20.7,-1,16,1.015,2.4,1.26),black)
  p[f'HW-Tie-B{s}']=(cs_y(s*TIE,TIEZ,14,1,10,1.015,2.4,1.26),black)
 for t in (-1,1):
  for j,(x,z) in enumerate(MOTOR_PTS):
   p[f'HW-Motor{t}_{j}']=(cs_y(x,z,t*14,t,5,.79,1.9,1.05),black)
  for j,(x,z) in enumerate([(-R,Z),(RA,ZA),(-RA,ZA)]):
   p[f'JR-Fixed{t}_{j}']=(pin_y(x,z,14*t,t),silver)
   p[f'HW-Fixed{t}_{j}']=(head_y(x,z,17.62*t,t,10,.808,2.,1.25),iron)
 return p
@lru_cache(None)
def bars(right):
 p={}
 p['A08-Drive' if right else 'A09-Mate']=(geararm(right),iron if right else graphite)
 p['A10-Back' if right else 'A11-Back']=(reararm(right),iron)
 if right:
  for t in (-1,1):
   for j,(x,z) in enumerate(HORN):
    p[f'HW-Horn{t}_{j}']=(head_y(x,z,t*17.5,t,5.50,.783,1.78,1.1),black)
 return p
@lru_cache(None)
def grip():
 p={'A13-Blade':(finger(),graphite),'A14-Pad':(pad(),rubber)}
 for t in (-1,1):
  for j,(x,z) in enumerate([(C,0),(C+DX,DZ)]):
   p[f'JR-Blade{t}_{j}']=(pin_y(x,z,t*14.2,t,w=.3),silver)
   p[f'HW-Blade{t}_{j}']=(head_y(x,z,17.62*t,t,8,.788,2.,1.2),black)
   a=axis_y(1.55,9.2,14.2,x,z)
   p[f'IN-Blade{t}_{j}']=(cut(a,axis_y(.81,9.,14.6,x,z)) if t>0 else mirror_y(cut(a,axis_y(.81,9.,14.6,x,z))),copper)
 return p
def items(g=33,wrist=True):
 x,z,d=state(g)
 p=common() if wrist else {}
 p.update(station())
 for n,(s,c) in motor().items():
  m=int(n.split('-')[-1])
  if m in (3,10):s=swing(s,R,Z,d)
  p[n]=(s,c)
 for k,tag in ((1,'-R'),(-1,'-L')):
  for n,(s,c) in bars(k>0).items():p[n+tag]=(swing(shift(s,R*k,0,Z),R*k,Z,k*d),c)
  for t in (-1,1):
   a=link() if t>0 else mirror_y(link())
   p['A12-Rod'+str(t)+tag]=(swing(shift(a,RA*k,0,ZA),RA*k,ZA,k*d),silver)
  for n,(s,c) in grip().items():
   b=shift(s,g/2,0,z)
   p[n+tag]=(b if k>0 else sym(b),c)
 return p
def motion(n):
 if n.startswith(('A08','A09','A10','A11','HW-Horn','REF-XC330-03','REF-XC330-10')):return 'gear-L' if n.endswith('-L') else 'gear-R'
 if n.startswith('A12'):return 'rod'+n[-2:]
 if n.startswith(('A13','A14','HW-Blade','JR-Blade','IN-Blade')):return 'jaw'+n[-2:]
 return 'base'
def inspect():
 import render
 p=items()
 for n,(s,c) in p.items():
  if not s.isValid() or (not n.startswith('REF') and len(s.Solids())!=1):print('BAD',n,s.isValid(),len(s.Solids()))
 print('A',len(p),dimensions(p),state(0),state(33),state(66),flush=True)
 render.render(list(p.values()),str(ROOT/'work'/'A1.png'),views=['-y','iso','+x'],size=(500,610),zoom=1.06,edges=False)
 for g in [33,0,66]:
  d=items(g,wrist=False)
  print('check',g,flush=True)
  def cond(i,j):
   if i.startswith('REF') and j.startswith('REF'):return False
   return g==33 or (motion(i)!=motion(j))
  h,c=collisions(d,cond)
  print('checked',c,'hits',len(h),flush=True)
if __name__=='__main__':inspect()
