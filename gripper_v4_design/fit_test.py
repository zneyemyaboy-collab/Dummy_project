"""FIT coupons have no load bearing duty. Do not put these on an energized arm."""
from build import *
def fixture():
 # Dimensions referenced to the servo spline, with gauge sitting below mounting ears.
 plate=box(-40.3,19.7,-13.8,13.8,0,2.5,1.5)
 plate=cut(plate,box(SERVO_X-20.65,SERVO_X+20.65,-10.15,10.15,-.1,3,.7),
           *insert_holes(servo_pts(),1.7,-1,4))
 # two paired notches mark x=0 and y=0
 for sign in (-1,1):
  plate=cut(plate,cyl(.72,-1,4,0,13.8*sign),cyl(.72,-1,4,SERVO_X+sign*30,0))
 # Slot profile trials with one, two or three index dots
 slots=box(-24,24,-14,14,0,5.4,2)
 for i,w in enumerate([8.10,8.25,8.40]):
  x=(i-1)*14
  slots=cut(slots,slot(x,1.5,-1,w,w+9.85,7))
  for j in range(i+1):
   slots=cut(slots,cyl(.8,-1,6,x+3*(j-.5*i),-10.5))
 return {'TEST-A-servo-ears':plate,'TEST-B-roller-clearance':slots}
def probes():
 # Straight driver clearance in defined order. Ø2.2 for M2 screws; Ø3.0 for M3 except countersunk Ø2.4.
 p=items(33)
 stages=[('Mount',('02',),4,2.4),('Rear',('02','03'),0,3),('Servo',('03','REF-Servo'),36.6,3),
   ('Tray',('04','REF-Servo'),44,3),('Disc',('04','06'),55,2.4),('Rollers',('04','06'),59,3),
   ('Bridge',('05','07','REF-Rail','REF-Block'),71,3),('Slider',('07','05','08'),83.2,2.2)]
 result=[]
 for name,pre,z,d in stages:
  for n,(s,_) in hardware(33).items():
   if not n.startswith('HW-'+name):continue
   b=s.BoundingBox()
   x,y=(b.xmax+b.xmin)/2,(b.ymax+b.ymin)/2
   test=cyl(d/2,z if name!='Rear' else -70,165 if name!='Rear' else 0,x,y)
   hits={k:v for k,(i,c) in p.items() if k.startswith(pre) and (v:=overlap(test,i))>.001}
   result.append({'name':n,'overlaps_mm3':hits})
 for x in old.P.RAIL_HOLES_X:
  # Install from top, with blocks located away from each specific hole.
  c=47.5 if abs(x)<31 else 14.5
  p2={'L':shift(block(),-c),'R':shift(block(),c),'bridge':bridge(),'rail':rail()}
  tool=cyl(1.1,75.5,160,x)
  hits={k:v for k,i in p2.items() if (v:=overlap(tool,i))>.001}
  result.append({'name':'rail '+str(x),'overlaps_mm3':hits})
 return result
if __name__=='__main__':
 dd=OUT/'fit-first';dd.mkdir(exist_ok=True)
 for n,s in fixture().items():
  assert s.isValid() and len(s.Solids())==1
  print(n,s.Volume(),bounds(s))
  f=dd/(n+'.stl')
  s.exportStl(str(f),tolerance=.015,angularTolerance=.08,relative=False)
  assert meshcheck(f)[1]==0
 view({k:(shift(s,0,i*34),ruby if i else dark) for i,(k,s) in enumerate(fixture().items())},'coupons.png',(.16,-.42,1),(0,1,0),size=(760,620),zoom=1.19)
 rs=probes()
 (OUT/'driver_access.json').write_text(json.dumps(rs,indent=2))
 print('driver tests',len(rs),'interferences',[r for r in rs if r['overlaps_mm3']])
