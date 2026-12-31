"""Compare the actual CAD meshes in a slot, using nominal geometry only."""
from scene import *
from whole import settings
import plates as p,csv
top=77.65
def parts(variant,g=33):
 a=get(variant)
 units={}
 for n,(v,f,c,h,t) in a.items():
  if not n.startswith(('B10-','B11-','B09-','HW-Blade-','IN-Blade-')):continue
  units[n]=(v+vec([(1 if n.endswith('-R')else -1)*(g-33.)/2,0,0]),f,c,h)
 return units
def howwide(d,z):
 q=[]
 for n,(v,i,c,s)in d.items():
  if not (n.startswith(('B10','B11'))and n.endswith('-R')):continue
  # Envelope of the portion above the slot mouth, including the intersection curves.
  zed=v[:,2]>=z-1e-5
  if not zed.any():continue
  q.append(v[zed])
  for u,w in ((0,1),(1,2),(2,0)):
   chosen=i[zed[i[:,u]]!=zed[i[:,w]]];a=v[chosen[:,u]];b=v[chosen[:,w]]
   if len(a):
    q.append(a+(b-a)*((z-a[:,2])/(b[:,2]-a[:,2]))[:,None])
 m=np.concatenate(q)
 return float(np.ptp(m[:,1])),float(np.ptp(m[:,0]))
def measure():
 out={};rows=[['指型','进入槽深 mm','横向占宽 mm','单侧总厚度 mm','12 mm 槽单边余量 mm']]
 for tag,L in [('Short',30.50),('B',36.50)]:
  q=parts(tag);r={};z=top+L
  for depth in [0,.25,.5,1,2,3,4,5,6,7,8,9,10,12,14,16]:
   w,h=howwide(q,z-depth)
   if depth==0 and tag=='B':
    # Terminal straight segment is -2.9..+2.9 in the profile. Mesh z rounds to .01 mm near the fillet.
    w,h=5.8,2.11
   r[depth]=[round(w,3),round(h,3)]
   rows.append(['新细指'if tag=='B'else '原短指',depth,round(w,3),round(h,3),round((12.-w)/2,3)])
  limits={}
  for W in [8,10,12,14,16]:
   low,high=0.,L
   for _ in range(18):
    m=(low+high)*.5
    if howwide(q,z-m)[0]+.60<=W:low=m
    else:high=m
   limits[W]=round(low,3)
  out[tag]={'length':L,'envelope_yx':r,'max_slot_depth_allow_0p30_each':limits}
 (ROOT/'reports/slot.json').write_text(json.dumps(out,indent=2),encoding='utf8')
 with (OUT/'calibration/指尖窄槽余量.csv').open('w',encoding='utf-8-sig',newline='')as f:csv.writer(f).writerows(rows)
 print(out['B']['envelope_yx'][8],out['B']['max_slot_depth_allow_0p30_each'],flush=True)
 return out
def picture():
 d=measure()
 p.setup(2220,1480,'夹指加长 6 mm，端面收窄到 5.8 mm','保留 0–66 mm 开度和原指根孔位。左侧两幅沿开合方向观察，使用相同的比例和安装基准。','03')
 S=20.3;zero=1151
 txt,rule=p.txt,p.rule
 for x,k,L,name in [(361,'Short',30.5,'原短指'),(965,'B',36.5,'新细指')]:
  q={n:v for n,v in parts(k).items() if n.endswith('-R')and n.startswith(('B10','B11','B09'))}
  a=render(q,size=(547,922),scale=S,cent=(0,0,top+18),eye=(1,0,0),aa=2)
  p.cut(a,x,zero-18*S)
  w=d[k]['envelope_yx'][0][0]
  z=zero-L*S
  yy=z-65
  for t in (-1,1):
   u=x+t*w*S/2;rule(u,z-4,u,yy-13,p.muted,2);rule(u-6,yy+8,u+6,yy-8,p.muted)
  rule(x-w*S/2,yy,x+w*S/2,yy,p.muted)
  txt(x,yy-34,f'{w:.1f} mm',30,p.red if k=='B' else p.ink,True,True,'mm')
  txt(x,1268,name+'   /   '+str(L)+' mm',31,p.ink,True,False,'mm')
  # Thin 12 mm slot walls at an 8 mm nominal insertion depth.
  pos=z+8*S
  for side in (-1,1):
   xx=x+side*6*S
   rule(xx,z-10,xx,pos,p.mint if k=='B'else p.red,4);rule(xx,pos,xx+side*47,pos,p.mint if k=='B'else p.red,4)
  txt(x,pos+35,'槽口',22,'#ffffff',True,False,'mm')
 rule(1287,310,1287,1300)
 q=parts('B',6.)
 eye=(.96,-1.76,.79);size=(840,659);center,r,T=settings(q,*size,eye,.92)
 p.cut(render(q,size,r,center,eye,aa=2),1740,656)
 txt(1365,1020,'12 mm 窄槽 · 插入 8 mm',35,p.ink,True)
 txt(1365,1092,'截面宽约 11.0 mm，理论单边余量约 0.5 mm。',27,p.muted)
 txt(1365,1145,'末端保留平整软垫，后段保留横纹。',27,p.muted)
 txt(1365,1197,'粗抓可用指腹，精细对位用靠近指尖的位置。',27,p.muted)
 rule(80,1320,2140,1320)
 txt(82,1395,'5.8 mm 为指端平面宽度。窄槽示例只检验宽度方向，未计制造误差、受力变形和定位误差。',28,p.muted)
 p.save('B-CAN-细指对比')
if __name__=='__main__':picture()
