"""GV4 fastener envelopes. Nominal threads use minor cores; inserts not modelled."""
from gv4 import *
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
def j6hardware():
 return {'HW-J6-'+str(i):(screw(x,y,-22,1,16,1.22,2.75,3),onyx) for i,(x,y) in enumerate(ring(18.75,(-45,135)))}
if __name__=='__main__':
 p=items(33)
 for g in [33,0,25,66]:
  allp={**items(g),**hardware(g),**extras(),**j6hardware()}
  print('check',g,check(allp),flush=True)
