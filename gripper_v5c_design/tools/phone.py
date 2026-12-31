"""Static turntable for phones whose browser has WebGL disabled. Each frame is full CAD."""
from whole import *
dest=WORK/'phone-current';dest.mkdir(exist_ok=True)
def frames(count=24):
 for k,attached in [('B',True),('A',True),('B',False),('A',False)]:
  d=build(k,attached)
  for i in range(count):
   out=dest/f'{k}{int(attached)}-{i:02}.jpg'
   if out.exists():continue
   a=math.atan2(-.67,1)+2*math.pi*i/count
   eye=(math.cos(a),math.sin(a),.345)
   W=912;H=810
   T=orbit(eye,(0,0,1));center=vec([0,82,-40]);scale=2.02
   m=render(d,(W,H),scale,center,eye,(0,0,1),aa=1,ao=11)
   area=m.getbbox()
   if any([area[0]==0,area[1]==0,area[2]==W,area[3]==H]):print('clipped',k,i,area,flush=True)
   im=contact(W,H,scale,T,center,'#f3f5f6')
   im.paste(m,(0,0),m);im.save(out,quality=87,optimize=True)
  print(k,attached,'done',flush=True)
if __name__=='__main__':frames()
