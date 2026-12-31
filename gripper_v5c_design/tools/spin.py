"""Mobile fallback: 24 angles per installed option, no 3D permissions needed."""
from pictures import *
from whole import contact
dest=WORK/'fine-ring';dest.mkdir(exist_ok=True)
def frames(k):
 d=whole(k==2,k!=0)
 for j in range(24):
  f=dest/f'{k}-{j:02}.jpg'
  if f.exists():continue
  a=math.atan2(-.68,1)+2*math.pi*j/24
  eye=(math.cos(a),math.sin(a),.39)
  T=orbit(eye,(0,0,1));center=vec([0,82,-36]);scale=1.95
  im=render(d,(914,844),scale,center,eye,(0,0,1),aa=1,ao=12)
  box=im.getbbox()
  if min(box[0],box[1])<2 or box[2]>912 or box[3]>842:
   print('check',k,j,box,flush=True)
  s=contact(914,844,scale,T,center,'#f3f5f6');s.paste(im,(0,0),im);s.save(f,quality=87,optimize=True)
 print('set',k,'ready',flush=True)
for k in [2,1,0]:frames(k)
