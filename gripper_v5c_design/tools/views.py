"""Orthographic engineering presentation for the current coaxial and servo builds."""
from scene import *
import plates as p
from whole import art,build
def dim(x,y,t,v,l,hori=True):
 c='#475764'
 if hori:
  p.rule(x,y,x+t,y,c,2)
  for xx in (x,x+t):
   p.rule(xx,y-l,xx,y+11,c,2);p.rule(xx-7,y+7,xx+7,y-7,c,3)
  p.txt(x+t/2,y+28,v,25,p.ink,True,True,'mm')
 else:
  p.rule(x,y,x,y+t,c,2)
  for yy in(y,y+t):p.rule(x-12,yy,x+l,yy,c,2);p.rule(x+7,yy-7,x-7,yy+7,c,3)
  p.txt(x-19,y+t/2,v,25,p.ink,True,True,'rm')
def ortho(k):
 a=k=='A'
 p.setup(2460,1610,k+'    /    '+('平行连杆舵机' if a else '单板 CAN 细指夹爪')+'三视图','同一比例正投影，开度 33 mm。轴向尺寸从原 J6 端面起，含定位垫和谐波。单位 mm，不含相机和线头示意。','07' if a else '08')
 scale=6.27;zwhere=1335;w=71.84 if a else 108.;D=39.59 if a else 33.2
 tip=tips(k,33)[3]+33.1
 top=zwhere-tip*scale
 loc=(0,0,(zwhere-836)/scale-33.1)
 d=scene(k,include=lambda n:not n.startswith("BC-"))
 for x,name in ((635,'正视'),(1335,'右视'),(1975,'指尖方向')):
  p.txt(x,322,name,30,p.ink,True,False,'mm')
 front=render(d,(824,1110),scale,loc,(0,-1,0),aa=2)
 side=render(d,(457,1110),scale,loc,(1,0,0),aa=2)
 end=render(d,(824,550),scale,(0,0,35),(0,0,1),(0,1,0),aa=2)
 p.cut(front,635,836);p.cut(side,1335,836);p.cut(end,1975,693)
 start=635-w*scale/2
 p.rule(175,zwhere,1495,zwhere,'#99a8af',2)
 dim(170,top,tip*scale,f'{tip:.2f}',(298 if a else 302),False)
 dim(start,1432,scale*w,f'{w:.2f}',63)
 dim(1335-((20.72 if a else 16.6)*scale),1432,D*scale,f'{D:.2f}',63)
 dim(1975-16.5*scale,916,33.*scale,'33.00',101)
 for q in np.arange(363,zwhere+37,30):p.rule(1335,q,1335,q+12,'#b34a4d',2)
 p.txt(1608,1090,'全开净距',27,p.muted);p.txt(2318,1090,'66.00',30,p.ink,True,True,'rm')
 p.rule(1608,1130,2318,1130)
 p.txt(1608,1180,'指腹参考点距腕心',27,p.muted);p.txt(2318,1180,f'{95.6+tips(k,33)[2]:.2f}',30,p.ink,True,True,'rm')
 p.rule(1608,1220,2318,1220)
 p.txt(1608,1270,'精细参考点距腕心',27,p.muted);p.txt(2318,1270,'207.20',30,p.ink,True,True,'rm')
 p.rule(1608,1310,2318,1310)
 p.txt(1608,1360,'端面宽度',27,p.muted);p.txt(2318,1360,'5.80',30,p.ink,True,True,'rm')
 p.txt(90,1545,'红虚线为工具轴。33 mm 为两指垫间的名义净距，钢制紧固件采用简化包络。装配评审使用。',26,p.muted)
 p.save(k+'-CAN-三视图')
def expo(k):
 d=scene(k,33.,False,include=lambda n:not n.startswith('BC-'),explode=1.)
 if k=='A':c=(0,1,47);eye=(1.15,-1.65,.92);up=(0,0,1)
 else:c=(0,0,90);eye=(1.2,-1.8,.53);up=(0,0,1)
 from whole import settings
 sz=(1360,1700)
 c,scale,T=settings(d,*sz,eye,.905)
 im=bg(render(d,sz,scale,c,eye,up,aa=1,ao=25),'#f5f6f6')
 im.save(PICT/(k+'-爆炸.png'))
def half(k,cam=False):
 imgs=[]
 for g in (0.,33.,66.):
  imgs.append(bg(render(scene(k,g,cam),size=(666,975),scale=5.45,cent=(0,0,38.),eye=(0,-1,.0),aa=2),'#f5f6f6'))
 a=Image.new('RGB',(1998,975),'white')
 for i,t in enumerate(imgs):a.paste(t,(i*t.width,0))
 a.save(PICT/(k+'-行程.png'))
if __name__=='__main__':
 ortho('B');expo('B');half('B')
