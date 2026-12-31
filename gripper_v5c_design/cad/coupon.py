"""An unpowered rectangular three-groove gauge for transverse access, mm."""
from publish import *
def make():
 # Channels parallel to X. From one, two and three witness dimples, W=8/10/12 and depth=1/4/8.
 a=box(-12.,12.,-23.5,23.5,0,11,1.6)
 for i,(y,w,h)in enumerate([(-16.,8.,1.),(-2.,10.,4.),(14.,12.,8.)]):
  a=cut(a,box(-13,13,y-w/2,y+w/2,11-h,12))
  for j in range(i+1):
   a=cut(a,cyl(.65,10.25,11.5,(j-i*.5)*2.60,y-w/2-1.65))
 return a
a=make()
p=OUT/'fit/06-Fine-slot-8-10-12'
r=stepcheck(a,p.with_suffix('.step'))
r['mesh']=stl(a,p.with_suffix('.stl'));assert r['step_readback'] and not r['mesh']['bad_directed_edges']
print(r,flush=True);write('coupon.json',r)
mesh('Gauge',{'Slot-gauge':(a,iron)})
