"""B-CAN / Linear 28. Video-inspired fore-aft NEMA11, twin racks & one 5 mm rail.
The drive cassette is a fit envelope for the 2830 MT, not a supplier drawing.
Dimensions must be checked against the ordered motor, shaft, driver and plugs.
"""
from interface import *
from teeth import B_R as R,B_LEN,B_BACK, B_pinion, B_rack
Y=0.
RY=0.
MOTOR_REAR=19.60
MOTOR=49.60
FACE=52.95
GEAR0=57.40
GEAR1=63.80
LOW=64.45
DECK=67.95
BASE=73.95
TOP=77.65
TIP=TOP+36.50
FINE_TCP=TOP+33.95
TCP=TOP+19.0
OFFSET=9.5
RAIL=108.
RHOLES=tuple(range(-45,46,15))
POST=[(-5.7,13.68),(2.6,13.68),(5.7,-13.68),(-2.6,-13.68)]
HOLES=four(11.5,11.5)
CAM_X=7.30
FLAT=-15.8
def state(g):
 assert -1.2<=g<=67.3
 return g/2,0.,-math.degrees((g-33.)/(2.*R))
def xscrew(x,y,z,t,L,r,R,h,cs=True):
 return shift(screw(0,0,0,t,L,r,R,h,cs).rotate((0,0,0),(0,1,0),90),x,y,z)
def xslot(y,z,x,X,w,l,deg=90):
 return cq.Workplane('YZ').slot2D(l,w,deg).extrude(X-x).translate((x,y,z)).val()
def shoe():
 # The tie screws are loaded into the rear before fastening the three Mini8 output screws.
 a=output_mount(box(-15.8,15.8,-15.8,15.8,0,4,2.85))
 for x,y in HOLES:
  a=cut(a,cyl(1.365,-.15,4.1,x,y),cyl(2.44,-.15,2.36,x,y))
 for x in (-CAM_X,CAM_X):a=cut(a,axis_y(.83,FLAT-.1,-9.10,x,2.))
 return a
def endcap():
 # A short end cap (only behind the motor) supports four lands on the metal rear face.
 # The standoff section carries the compression load. The sensor PCB clears the four ties.
 a=box(-15.8,15.8,-15.8,15.8,4.,MOTOR_REAR,2.86)
 a=cut(a,box(-14.36,14.36,-14.36,14.36,3.95,MOTOR_REAR+.5,1.48))
 for t in (-1,1):
  a=fuse(a,box(*sorted([t*11.9,t*15.05]),-7.65,7.65,16.15,MOTOR_REAR,.86),
          box(-7.65,7.65,*sorted([t*11.90,t*15.05]),16.15,MOTOR_REAR,.86))
 # Independent lateral access for the power breakout, CAN and motor tails.
 a=cut(a,box(-9.55,9.55,13.9,16.3,4.52,12.28,.37))
 for t in (-1,1):
  a=cut(a,box(*sorted([t*13.85,t*16.38]),-6.75,6.75,4.86,12.38,.46))
 for z in (8.1,11.55):
  a=cut(a,xzslot(0,z,-16.2,-13.95,1.54,14.4,0))
 return a
def motor():
 # Nominal 14.2 mm gripper motor shaft. B07 starts 14.85 mm from the mounting
 # face. A 20 or 20.5 mm shaft intersects the beam/rail. See decision/fit_audit.json.
 b=box(-14.1,14.1,-14.1,14.1,MOTOR_REAR,MOTOR,2.8)
 b=fuse(b,cyl(11.,MOTOR,MOTOR+2.))
 b=cut(b,cyl(3.,MOTOR-.2,MOTOR+2.2),*insert_holes(HOLES,1.06,MOTOR_REAR-.5,MOTOR+.5))
 p={}
 for n,z,Z,c in [('Back',MOTOR_REAR,MOTOR_REAR+5.,iron),('Core',MOTOR_REAR+5.,MOTOR-5.,black),('Nose',MOTOR-5.,MOTOR+2.01,silver)]:
  p['REF-2830-'+n]=(b.intersect(box(-17,17,-17,17,z,Z)).clean(),c)
 sh=cut(cyl(2.5,MOTOR-.2,MOTOR+14.2),box(-3.,3.,2.,4.,MOTOR+4.,MOTOR+14.21))
 p['REF-2830-Shaft']=(sh,silver)
 # 28D rear driver. Side contacts, PCB underside + soldered/side pigtail <= 6.6 mm.
 p['REF-28D-magnet']=(cyl(3,17.1,MOTOR_REAR),steel)
 brd=box(-14.,14.,-14.,14.,12.,13.6,1.36)
 brd=cut(brd,*insert_holes(HOLES,1.36,11.,14.))
 p['REF-28D-CAN-PCB']=(brd,(.055,.26,.20))
 p['REF-28D-encoder']=(box(-2.2,2.2,-2.2,2.2,13.6,14.8,.2),black)
 # Fit envelopes for low-profile sideways harnesses, not physical headers to be ordered from CAD.
 p['REF-28D-J1-Power']=(box(-8.35,8.35,7.20,15.95,5.40,12.,.46),ivory)
 p['REF-28D-J3-CAN']=(box(8.60,15.95,-5.85,5.85,6.14,12.,.35),ivory)
 p['REF-28D-J2-Motor']=(box(-15.95,-8.65,-5.92,5.92,5.72,12.,.35),black)
 p['REF-28D-TJA1051']=(box(2.1,7.2,-5.7,-1.,10.1,12.,.3),graphite)
 for j,(x,X,y,yy) in enumerate([(-7.8,-3.,-8.7,-2.),(-2.2,1.3,-8.7,-2.),(2.1,7.2,-9.7,-6.4),(-7.5,-1.,-.95,5.68),(.3,7.35,-.40,6.32)]):
  p[f'REF-28D-Block{j}']=(box(x,X,y,yy,8.25 if j==4 else 9.8,12.,.27),iron if j==4 else graphite)
 # Only short contact-side tails. Free cable geometry intentionally outside of CAD.
 for i,clr in enumerate(((.82,.073,.075),black)):
  p[f'BC-Power-tail{i}']=(axis_y(.66,15.95,19.8,-6.35+i*2.54,8.6),clr)
 for i,clr in enumerate(((.28,.53,.89),(.95,.68,.13))):
  p[f'BC-CAN-tail{i}']=(axis_x(.53,15.95,19.75,-1.15+2*i,8.65),clr)

 for j,(x,y) in enumerate(HOLES):
  p[f'REF-28D-spacer{j}']=(cut(cyl(2.17,13.6,MOTOR_REAR,x,y),cyl(1.32,13.,20.,x,y)),black)
  # Nominal isolating collars only set board distance, not a structural bearing.
  p[f'REF-28D-seat{j}']=(cut(cyl(2.10,4.,11.80,x,y),cyl(1.365,3.9,12.,x,y)),black)
  p[f'REF-28D-gasket{j}']=(cut(cyl(2.16,11.80,12.,x,y),cyl(1.365,11.7,12.2,x,y)),rubber)
  p[f'HW-Tie-M25-{j}']=(screw(x,y,2.36,-1,42.,1.015,2.22,2.18),silver)
 return {n:(shift(s,0,Y),c) for n,(s,c) in p.items()}
def foot():
 a=box(-15.25,15.25,-16.27,16.27,MOTOR,FACE,2.1)
 a=cut(a,cyl(11.12,MOTOR-.2,MOTOR+2.26),cyl(5.2,MOTOR+2.1,FACE+.2))
 for x,y in HOLES:a=cut(a,cyl(1.34,MOTOR-.1,FACE+.15,x,y),cone(1.34,2.5,FACE-1.16,FACE,x,y))
 for x,y in POST:a=cut(a,cyl(1.035,MOTOR-.1,FACE+.1,x,y))
 return a
def pinion():
 g=cq.Workplane('XY').polyline(B_pinion()).close().extrude(GEAR1-GEAR0).translate((0,0,GEAR0)).val()
 g=fuse(g,cyl(5.,FACE+.22,GEAR0))
 g=cut(g,cyl(2.52,FACE+.1,GEAR1+.1),axis_y(1.025,0,6,0,55.30))
 return g
def stem():
 p=box(-8.64,5.45,11.1,16.28,FACE,LOW,1.05)
 return cut(p,*insert_holes(POST[:2],1.36,FACE-.1,LOW+.1),slot(-1.57,13.69,FACE-.1,2.25,4.25,LOW+.1,0))
def bridge():
 a=box(-54.,54.,-5.85,5.85,LOW,DECK,1.78)
 w=box(-8.64,5.45,2.7,16.28,LOW,DECK,1.05)
 a=fuse(a,w,rot(w))
 for x,y in POST:a=cut(a,cyl(1.36,LOW-.1,DECK+.1,x,y),cone(1.36,2.55,DECK-1.19,DECK,x,y))
 for x in RHOLES:a=cut(a,cyl(.83,LOW-.1,DECK+.1,x,0))
 for k in (-1,1):
  for y in (-4.2,4.2):a=cut(a,slot(k*32,y,LOW-.1,1.62,33.,DECK+.1,0))
 for t in (-1,1):a=cut(a,cyl(.984,LOW-.2,DECK+.2,t*52.6,t*-3.6))
 return a
def rail():
 p=box(-54,54,-2.5,2.5,DECK,DECK+3.6,.23)
 for x in RHOLES:p=cut(p,cyl(1.2,DECK-.1,DECK+3.7,x,0),cyl(1.80,DECK+.80,DECK+3.7,x,0))
 for t in (-1,1):p=cut(p,axis_x(.44,-55,55,2.51*t,DECK+2.23))
 return p
def block5():
 # Rolling races and seals represented by prismatic envelopes.
 a=box(OFFSET-8,OFFSET+8,-6.,6.,DECK+1.50,BASE,.71)
 a=cut(a,box(-1,19,-2.53,2.53,DECK+1.4,DECK+3.67))
 for y in (-4.,4.):a=cut(a,cyl(.81,BASE-1.5,BASE+.1,OFFSET,y))
 return a
def rack():
 # Web travels strictly outside the guide and clears the stationary supports.
 pts=[(x+16.5,y) for x,y in B_rack()]
 a=cq.Workplane('XY').polyline(pts).close().extrude(5.8).translate((0,0,57.75)).val()
 a=fuse(a,box(36.7,46.8,6.92,10.5,57.75,63.55,.35),
     box(39.15,46.80,6.92,10.50,62.5,BASE,.42))
 for x in (41.1,44.85):a=cut(a,cyl(.83,BASE-7,BASE+.1,x,8.73))
 return shift(a,-33.,0,0)
def saddle():
 p=box(.56,18.1,-10.85,10.85,BASE,TOP,1.43)
 for x,y in [(OFFSET,-4),(OFFSET,4),(8.10,8.73),(11.85,8.73)]:
  p=cut(p,cyl(1.075,BASE-.2,TOP+.2,x,y),cone(1.075,1.84,TOP-.765,TOP,x,y))
 for y in (-8.36,8.36):
  p=cut(p,cyl(1.075,BASE-.2,TOP+.2,3.45,y),cone(1.94,1.075,BASE,BASE+.865,3.45,y))
 p=cut(p,cyl(1.075,BASE-.1,TOP+.1,15.65,-8.36),cone(1.94,1.075,BASE,BASE+.865,15.65,-8.36))
 return p

# Interchangeable slim-tipped jaw. The four last millimetres of the contact land are smooth.
BOSS=((3.45,8.36),(3.45,-8.36),(15.65,-8.36))
@lru_cache(None)
def blade():
 a=(cq.Workplane('XZ').moveTo(1.35,0).lineTo(18.05,0).lineTo(18.05,4.6)
    .threePointArc((17.65,6.31),(16.1,7.45))
    .bezier([(7.85,12.50),(7.40,22.0),(4.10,35.965)],includeCurrent=True)
    .threePointArc((3.855,36.35),(3.46,36.5)).lineTo(1.35,36.5).close().extrude(-21.4).translate((0,-10.7,TOP)).val())
 # Lateral taper with a short radius at the nose. Tip envelope is 5.8 wide at the terminal face.
 env=(cq.Workplane('YZ').moveTo(-10.8,0).lineTo(10.8,0).lineTo(10.8,7.)
      .lineTo(7.8,20.).lineTo(3.46,36.04).threePointArc((3.24,36.38),(2.9,36.50))
      .lineTo(-2.9,36.50).threePointArc((-3.24,36.38),(-3.46,36.04))
      .lineTo(-7.8,20).lineTo(-10.8,7.).close().extrude(20.).translate((0,0,TOP)).val())
 a=a.intersect(env).clean()
 for x,y in BOSS:a=cut(a,cyl(1.57,TOP-.1,TOP+5.3,x,y))
 a=cut(a,box(4.60,12.30,-5.72,5.72,TOP-.1,TOP+6.7,2.25))
 for t in [-1,1]:
  c=(cq.Workplane('XZ').moveTo(3.52,6.34).lineTo(12.64,6.34).threePointArc((13.0,6.66),(12.71,7.01))
    .threePointArc((7.86,12.2),(5.41,18.1)).threePointArc((4.,19.35),(3.52,18.5))
    .close().extrude(-4.8).translate((0,6.22,TOP)).val())
  a=cut(a,c if t>0 else mirror_y(c))
 return a
def pad():
 # Contact datum remains x=0 both for a coarse belly grip and for fine picking.
 a=(cq.Workplane('YZ').moveTo(-7.35,7.6).lineTo(7.35,7.6).lineTo(7.35,19.95)
   .lineTo(3.02,36.08).threePointArc((2.89,36.28),(2.71,36.35)).lineTo(-2.71,36.35)
   .threePointArc((-2.89,36.28),(-3.02,36.08)).lineTo(-7.35,19.95)
   .close().extrude(1.35).translate((0,0,TOP)).val())
 for h in np.arange(8.65,30.,2.0):a=cut(a,axis_y(.30,-8.,8.,-.03,TOP+float(h)))
 return a
@lru_cache(None)
def station():
 p={'B01-Shoe':(shoe(),iron),'B02-CAN-Cap':(endcap(),iron),
 'B04-Seat':(foot(),iron),'B06-Post-R':(stem(),graphite),
 'B06-Post-L':(rot(stem()),graphite),'B07-Spine':(bridge(),silver),'REF-Rail-5x108':(rail(),steel)}
 p.update(motor())
 for t in (-1,1):
  p[f'HW-Stop{t}']=(cyl(.980,LOW+.1,TOP-.5,52.60*t,-3.60*t),iron)
 for j,(x,y) in enumerate(HOLES):
  p[f'HW-Face-{j}']=(screw(x,y,FACE,1,7,1.024,2.32,1.18,True),black)
 for j,(x,y) in enumerate(POST):
  p[f'HW-Stem-{j}']=(screw(x,y,DECK,1,18,1.02,2.4,1.19,True),black)
 for j,x in enumerate(RHOLES):
  p[f'HW-Rail-{j}']=(screw(x,0,DECK+.8,1,4,.81,1.71,1.92),iron)
 return p
@lru_cache(None)
def grip():
 p={'B08-Rack':(rack(),black),'REF-MGN05C':(block5(),graphite),
 'B09-Saddle':(saddle(),silver),'B10-Blade':(blade(),graphite),'B11-Pad':(pad(),rubber)}
 for j,(x,y) in enumerate([(OFFSET,-4.),(OFFSET,4.),(8.1,8.73),(11.85,8.73)]):
  p['HW-Saddle-'+str(j)]=(screw(x,y,TOP,1,(5. if j<2 else 9.),.79,1.765,.95,True),black)
 for j,(x,y) in enumerate([(3.45,8.36),(3.45,-8.36),(15.65,-8.36)]):
  p['HW-Blade-'+str(j)]=(screw(x,y,BASE,-1,8.,.79,1.82,1.02,True),black)
  p['IN-Blade-'+str(j)]=(cut(cyl(1.56,TOP,TOP+5,x,y),cyl(.82,TOP-.1,TOP+5.1,x,y)),copper)
 return p
@lru_cache(None)
def drive():
 return {'B05-Pinion':(pinion(),steel),'HW-Grub':(axis_y(1.008,2.,4.93,0.,55.30),black)}
def items(g=33,wrist=True):
 x,z,d=state(g)
 p=common() if wrist else {}
 p.update(station())
 p['REF-2830-Shaft']=(rot(p['REF-2830-Shaft'][0],d),silver)
 for n,(s,c) in drive().items():p[n]=(rot(s,d),c)
 for n,(s,c) in grip().items():
  a=shift(s,x)
  p[n+'-R']=(a,c)
  p[n+'-L']=(rot(a),c)
 return p
def motion(n):
 if n.startswith(('B05-','REF-2830-Shaft','HW-Grub')):return 'pinion'
 if n.startswith(('B08','B09','B10','B11','REF-MGN','HW-Saddle','HW-Blade','IN-Blade')):return 'jaw'+n[-2:]
 return 'base'
def inspect():
 import render
 p=items()
 for n,(s,c) in p.items():
  if not s.isValid() or (not n.startswith('REF') and len(s.Solids())!=1):print('BAD',n,s.isValid(),len(s.Solids()))
 print('B',len(p),dimensions(p),state(0),state(33),state(66),flush=True)
 render.render(list(p.values()),str(ROOT/'work'/'B-CAN.png'),views=['-y','iso','+x'],size=(500,610),zoom=1.06,edges=False)
 for g in [33,0,66]:
  d=items(g,wrist=False)
  print('check',g,flush=True)
  h,c=collisions(d,lambda i,j:g==33 or motion(i)!=motion(j))
  print('checked',c,'hits',len(h),flush=True)
if __name__=='__main__':inspect()
