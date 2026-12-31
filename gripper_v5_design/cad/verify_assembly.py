from build import *
from enclosure import check_enclosure
from sweep import run
def access():
 checks=[]
 def tool(process,name,driver,pairs):
  hits={k:round(v,5) for k,(s,c) in pairs.items() if (v:=overlap(driver,s))>.001}
  checks.append({'process':process,'access':name,'blocked':hits})
 def subset(p,*pre):return {n:u for n,u in p.items() if n.startswith(pre)}
 p=components(33)
 for op,pre,z,d in [('Rear',('01','02'),1,3.0),('Servo',('02','REF-Servo'),36.6,3.0),
                   ('Tray',('02','03','REF-Servo'),45,3.),('Disc',('03','05','REF-Disc'),55,2.4),
                   ('Roller',('03','05','REF-Disc','REF-Roller','06'),59,2.6),
                   ('Slider',('04','07','REF-Rail','REF-Block'),87.7,2.1),('Centre',('03','06','05'),62.65,2.5)]:
  for n,(s,col) in p.items():
   if not n.startswith('HW-'+op):continue
   b=s.BoundingBox()
   x,y=(b.xmin+b.xmax)/2,(b.ymin+b.ymax)/2
   tool(op,n,cyl(d/2,-85 if op=='Rear' else z,1 if op=='Rear' else 160,x,y),subset(p,*pre))
 for k in (-1,1):
  for y in (-5.2,5.2):
   for z in (91.2,97):tool('Finger','%d %d %s'%(k,z,y),axis_x(1.1,-98,-28.5,y,z) if k<0 else axis_x(1.1,28.5,98,y,z),subset(p,'07','08','10'))
 for i,x in enumerate(old.P.RAIL_HOLES_X):
  g=60 if abs(x)<31 else 6
  tool('Rail','%.1f gap=%s'%(x,g),cyl(1.08,79.95,166,x),subset(components(g),'04','07','REF-Rail','REF-Block'))
 for i,(x,y) in enumerate(four(6,6)):
  tool('Encoder','%d'%i,cyl(1,-12,67,x,y),subset(p,'PCB-B','EC-B','04'))
 for i,(x,z) in enumerate(PCB_HOLES):
  tool('Cover',str(i),axis_y(1.15,-95,-38.72,x,z+21),subset(p,'09','HW-Case','01','03'))
 pp={**p,'motor':(j6parts()[0],alloy),'body':(j6parts()[1],dark)}
 tool('Clamp','pinch',axis_x(1.32,6.81,80,6.5,-5.7),pp)
 tool('Clamp','flat',axis_x(.91,10.03,80,0,-5.7),pp)
 write('drivers.json',checks)
 print('Tool paths:',len(checks),[q for q in checks if q['blocked']],flush=True)
if __name__=='__main__':
 check_enclosure()
 access()
 if '--access' not in sys.argv:run(True)
