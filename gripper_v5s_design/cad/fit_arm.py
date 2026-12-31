from camera import *
from survey import read,stem as names
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
def gap_between(a,b):
 return max(max(b[2*i]-a[2*i+1],a[2*i]-b[2*i+1])for i in range(3))
def arm_check():
 data=names();assert len(data)==180
 results={}
 kcam=kit('A')
 elems={k:v for k,v in kcam.items() if min(v[0].BoundingBox().zmin,-1)<-18.}
 for k in ('A','B'):
  fixed=model(k,33.)
  for n,v in fixed.items():
   if n.startswith('00-') or n.startswith('HW-J6') or n.startswith('REF-Mini8-50'):elems[n]=v
 for i,(n,b) in data.items():
  if b[5]<-50.:continue
  candidates=[(nm,s) for nm,(s,c)in elems.items() if gap_between(bounds(s),b)<.001]
  if not candidates:continue
  a=read(i)
  for nm,s in candidates:
   ov=overlap(s,a)
   results[i+'_'+nm]=round(ov,5)
   print(i,nm,round(ov,5),flush=True)
 write('integration-current.json',results)
if __name__=='__main__':arm_check()
