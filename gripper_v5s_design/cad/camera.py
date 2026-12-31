"""CanMV K230 LP4 V3.0 detachable wrist kit for A and B.
Camera frame +Z looks towards the grip, +X along opening. Frame dimensions in mm.
The PCB datum and hole centers are taken from the manufacturer's V3.0 EPRO.
Lenses, connector heights and heatsink clearance are envelope assumptions.
"""
from model import *
import math
meta=json.loads((ROOT/'reports/k230.json').read_text('utf8'))
LX,LY=meta['lens_xy']
LENS=np.array([0.,-80.,13.])
NOMINAL=47.
ANGLE={"A":47.,"B":44.}
PV,PW=35.,14.8
DIST=13.0
CAMSITES=[(x-LX,y-LY)for _,x,y,d in meta['holes'] if d<3.]
def rotmat(a):
 c,s=math.cos(math.radians(a)),math.sin(math.radians(a))
 return np.array([[1.,0,0],[0,c,s],[0,-s,c]])
PIV=LENS+rotmat(NOMINAL)@np.array([0.,PV,PW])
Q=LENS+rotmat(NOMINAL)@np.array([0.,PV-DIST,PW])
def optical(a=NOMINAL):return PIV-rotmat(a)@np.array([0.,PV,PW])
def xcam(a=NOMINAL):return np.column_stack((rotmat(a),optical(a)))
def fromcam(s,a=NOMINAL):
 return shift(s.rotate((0,0,0),(1,0,0),-a),*optical(a))
def xcblock(x,X,v,V,w,W,r):
 return box(v,V,w,W,x,X,r).rotate((0,0,0),(1,1,1),120.)
def camera_board():
 p={}
 b=box(-LX,85-LX,-LY,56-LY,-7.6,-6,3.5)
 holes=[(x-LX,y-LY,d) for _,x,y,d in meta['holes']]
 b=cut(b,*[cyl(d/2,-8,-5,x,y) for x,y,d in holes])
 # Ethernet shell opening per layer 11, simplified tangent relief at the two inner corners.
 b=cut(b,box(-44.,-LX+2.85,23.75-LY,40.25-LY,-8.,-5.7),box(-44.,-LX+12.5,25-LY,39-LY,-8.,-5.7),
       *[cyl(1.1,-8.,-5.7,11.4-LX,32-LY+t*7.0) for t in (-1,1)])
 p['K-REF-PCB']=(b,(.086,.117,.125))
 for i,(x,y,d) in enumerate(holes):
  p[f'K-REF-Ring{i}']=(cut(cyl(2.86 if d>3 else 2.05,-6.,-5.92,x,y),cyl(d/2,-6.1,-5.81,x,y)),copper)
 def add(n,x,y,w,h,z,Z,c):
  p['K-REF-'+n]=(box(x-LX-w/2,x-LX+w/2,y-LY-h/2,y-LY+h/2,z,Z,min(.46,min(w,h)/4)),c)
 add('Sensor',LX,LY,7.96,7.90,-6.,-3.6,black)
 p['K-REF-Barrel']=(cyl(3.56,-3.6,-.15),graphite)
 p['K-REF-Optic']=(cyl(2.71,-.15,.0),(.055,.30,.40))
 add('Flex',LX,11.85,6.25,7.6,-6.,-5.68,copper)
 add('CSI',LX,17.4,14.5,3.25,-6.,-3.98,iron)
 for n,x in (('FPC1',57.5),('FPC2',27.5)):add(n,x,5,14.8,3.15,-6.,-4.2,iron)
 add('HDMI',6.78,15.,16.34,14.28,-6.,.14,steel)
 add('LAN',7.6,32.,18.8,15.5,-6.,6.55,silver)
 add('EXT',52.50,52.5,50.84,5.05,-6.,2.55,black)
 add('SOC',57.74,28.,13.9,13.9,-6.,-4.45,iron)
 add('DDR',39.96,28.,14.6,9.85,-6.,-4.75,iron)
 add('SD',74.5,28.,17.2,14.,-9.65,-7.6,iron)
 add('LCD',9.5,15.,4.9,12.5,-9.15,-7.6,black)
 for n,x,y in [('DEV',80.5,12.),('HOST',80.5,44.)]:
  add(n,x+.60,y,9.8,9.0,-6.,-2.58,silver)
  add('Socket'+n,86.05,y,.08,7.3,-5.54,-3.08,black)
 for n,x,y in [('SW1',81.28,36.7),('SW2',72.5,2.5),('SW3',12.5,2.5)]:add(n,x,y,3.9,2.9,-6.,-4.12,steel)
 return p
def crescent(x,X):
 # Slot centered on the hinge. 13 mm radius with +/- 7 degree setting range.
 y=PV;z=PW;r=DIST
 def p(a,dr):return y-(r+dr)*math.cos(math.radians(a)),z+(r+dr)*math.sin(math.radians(a))
 b=cq.Workplane('YZ').moveTo(*p(-7,-1.44)).threePointArc(p(0,-1.44),p(7,-1.44)).lineTo(*p(7,1.44)).threePointArc(p(0,1.44),p(-7,1.44)).close().extrude(X-x).translate((x,0,0)).val()
 return fuse(b,*[axis_x(1.44,x,X,*p(a,0)) for a in (-7,7)])
def cradle():
 # Component side. Ring seats nominally +0.08 mm above PCB. Narrow straps clear cooling zone.
 bottom=6.08;top=8.68
 xs=sorted(set(x for x,v in CAMSITES))
 v,V=min(y for x,y in CAMSITES),max(y for x,y in CAMSITES)
 b=box(xs[0]-2.46,xs[1]+2.46,35.15,40.15,bottom,top,1.3)
 for x in xs:b=fuse(b,box(x-2.65,x+2.65,v-2.7,V+2.7,bottom,top,2.55))
 for t in (-1,1):
  x,X=sorted([14.15*t,17.65*t])
  ear=xcblock(x,X,17.25,39.25,7.5,19.78,2.7)
  ear=cut(ear,axis_x(1.385,x-.1,X+.1,PV,PW),crescent(x-.1,X+.1))
  xx,XX=sorted([t*14.15, (xs[0] if t<0 else xs[1])+t*2.25])
  b=fuse(b,box(xx,XX,17.25,39.25,bottom,top,1.55),ear)
 # Relief for the top-mounted LAN shield on U20: 1.25 mm lateral keep-out.
 return cut(b,*insert_holes(CAMSITES,1.15,5.,10.),slot(0,37.65,5.,2.32,19.6,10.,0),
            box(-31.,-24.32,18.25,37.45,4.,11.,.82))
def arm_wall(k):
 # Lobes share the pivot pattern. Different base on A and B.
 level=6.80 if k=='A' else 2.
 ey=-23.40 if k=='A' else -22.82
 v=[(ey,level),(Q[1],Q[2]),(PIV[1],PIV[2])]
 def disk(p):return axis_x(3.19,10.40,13.9,*p)
 def strip(p,q):
  du,dv=q[0]-p[0],q[1]-p[1];a=math.degrees(math.atan2(dv,du))
  return B.xslot((p[0]+q[0])/2,(p[1]+q[1])/2,10.40,13.9,6.38,math.hypot(du,dv)+6.38,a)
 a=fuse(strip(v[0],v[1]),strip(v[1],v[2]),strip(v[2],v[0]),cq.Workplane('YZ').polyline(v).close().extrude(3.5).translate((10.4,0,0)).val())
 # Relief at the foot and a lightening aperture.
 a=cut(a,axis_x(1.03,10.,14.1,*v[1]),axis_x(1.03,10.,14.1,*v[2]),
     B.xslot(-41.2,3.55 if k=='A' else 1.85,10.,14.1,3.25,9.25,9 if k=='A' else -5))
 return cut(a,box(9.,15.,-20.7 if k=='A' else -20.55,-16.,-5.,14.))
def shoe(k):
 a=arm_wall(k)
 if k=='A':
  b=xzbox(-19.57,19.57,4.04,9.62,-25.2,-20.7,2.65)
  for t in (-1,1):
   b=cut(b,axis_y(1.36,-25.5,-20.5,t*A.TIE,A.TIEZ),cone_y(2.53,1.36,-25.2,-24.03,t*A.TIE,A.TIEZ))
 else:
  b=box(-14.2,14.2,-25.2,B.FLAT,-.60,4.60,.94)
  for x in (-B.CAM_X,B.CAM_X):
   b=cut(b,axis_y(1.085,-25.4,-15.62,x,2.0),cone_y(1.975,1.075,-25.2,-24.30,x,2.0))
  b=cut(b,box(-3.2,3.2,-23.7,-17.50,-.8,4.85,1.40))
 return fuse(b,a,sym(a))

def spacerpost(x,y):
 return cut(cyl(2.10,-5.92,6.08,x,y),cyl(1.10,-6.1,6.25,x,y))
def nut(x,y):
 a=cq.Workplane('XY').polygon(6,4./math.cos(math.pi/6)).extrude(1.65).translate((x,y,-9.25)).val()
 return cut(a,cyl(.823,-9.4,-7.5,x,y))
@lru_cache(None)
def carrier():
 p=camera_board()
 p['K01-Saddle']=(cradle(),graphite)
 for j,(x,y) in enumerate(CAMSITES):
  p[f'K-Post{j}']=(spacerpost(x,y),iron)
  p[f'K-Nut{j}']=(nut(x,y),silver)
  p[f'K-BoardScrew{j}']=(screw(x,y,8.68,1,18.,.805,1.92,1.30),steel)
 return p
@lru_cache(None)
def feet(k):
 p={f'K02-{k}-Yoke':(shoe(k),iron)}
 for t in (-1,1):
  if k=='A':
   p[f'K-Tie-{t}']=(A.cs_y(t*A.TIE,A.TIEZ,-25.2,-1,20.,1.015,2.41,1.24),black)
  else:
   p[f'K-Tie-{t}']=(A.cs_y(t*B.CAM_X,2.,-25.2,-1,14.,.812,1.85,.98),black)
  for j,u in enumerate((PIV,Q)):
   _,y,z=u
   p[f'K-Shoulder-{t}-{j}']=(B.xscrew(t*18.12,y,z,t,8,1.008,2.23,1.53,False),scarlet if j else black)
   for v,(x,X) in enumerate(((13.90,14.15),(17.65,18.12))):
    b=cut(axis_x(2.69,x,X,y,z),axis_x(1.345,x-.1,X+.1,y,z))
    p[f'K-Washer-{t}-{j}-{v}']=(b if t>0 else sym(b),silver)
 return p
def removed(k):
 if k=='A':return ['HW-Tie-F1','HW-Tie-F-1']
 return []
def kit(k,a=None):
 if a is None:a=ANGLE[k]
 p=feet(k).copy()
 for n,(s,c) in carrier().items():p[n]=(fromcam(s,a),c)
 return p
def setup(k,g=33,a=None):
 p=model(k,g)
 for n in removed(k):del p[n]
 p.update(kit(k,a))
 return p
def audit():
 import render
 for k in 'AB':
  p=setup(k)
  for n,(s,c) in kit(k).items():
   if not s.isValid() or len(s.Solids())!=1:print('BAD',k,n,s.isValid(),len(s.Solids()),flush=True)
  print(k,'camera',dimensions(p),optical(),PIV,Q,flush=True)
  render.render(list(p.values()),str(ROOT/'work'/('cam'+k+'.png')),views=['+x','iso','iso3'],size=(500,535),zoom=1.05,edges=False)
  for a in (ANGLE[k],40,54):
   p=setup(k,33,a)
   def cond(i,j):
    if not (i.startswith('K') or j.startswith('K')):return False
    if a==ANGLE[k]:return True
    return (i in carrier())!=(j in carrier())
   h,c=collisions(p,cond)
   print('checked',k,a,c,len(h),flush=True)
if __name__=='__main__':audit()
