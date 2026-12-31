from scene import *
import plates as pl
from whole import settings
pl.setup(2140,1430,'B 的驱动板装在哪里？','短尾盖里面是成品闭环驱动，前臂上是 S62。两块板通过四根短线连接，电机外侧没有笼架。','09')
def screen(m,center,w,h,eye,margin=.93,up=(0,0,1)):
 M=orbit(eye,up);q=np.concatenate([v[0]@M.T for v in m.values()])
 c=(q.min(axis=0)+q.max(axis=0))@M/2
 K=margin*min(w/np.ptp(q[:,0]),h/np.ptp(q[:,1]))
 a=render(m,(w,h),K,c,eye,up,aa=2,ao=23)
 pl.cut(a,*center)
 return lambda pt: np.round(vec(center)+((M@(vec(pt)-c))*vec([K,-K,K]))[:2]).astype(int).tolist()
d=scene('B',33,False,arm=True)
h={};a={}
for k,v in d.items():
 if k.startswith(('S01-','HS-','EC-','S02-','S62-')) or (k.startswith('Arm-') and 95<=int(k[4:])<=147):h[k]=v
 if not k.startswith(('B01','B02','REF-2830','REF-28D')):continue
 z=0 if k.startswith('B01')else 14 if k.startswith('B02')else 62 if k.startswith('REF-2830')else 41
 a[k]=(v[0]+vec([0,0,z]),*v[1:])
P=screen(h,(526,736),906,646,(-1.,-.44,-.29),.95,(0,1,0))
Q=screen(a,(1555,782),594,698,(1.,-1.52,.83),.97)
p=pl.txt;r=pl.rule
r(1065,319,1065,1185)
for x,s,t in [(90,'01    前臂固定侧','S62 通信、供电和采样板，62 × 28 mm'),(1140,'02    旋转端','MKS SERVO28D RS485，电机与尾盖拆开示意')]:
 p(x,338,s,36,pl.ink,True);p(x,397,t,26,pl.muted)
def label(pt,x,y,title,right=True):
 d=-1 if right else 1
 r(*pt,x+28*d,y,pl.red,2);r(x+28*d,y,x+9*d,y,pl.red,2)
 pl.d.ellipse((pt[0]-6,pt[1]-6,pt[0]+6,pt[1]+6),fill=pl.red)
 p(x,y,title,24,pl.red,True,False,'lm' if right else 'rm')
label(P((-34.7,-3,-170)),428,514,'S62 通风盖')
label(Q((9,-9,96)),1803,526,'28 步进电机')
label(Q((12,-11.5,53.9)),1785,759,'成品驱动板')
label(Q((15,-9,25)),1822,937,'承压短尾盖')
label(Q((13,-14,2.)),1815,1083,'J6 输出法兰')
r(73,1185,2067,1185)
p(81,1244,'电脑 USB   →   REF 主控   →   机械臂 CAN   →   S62   →   RS485   →   28D   →   步进电机',33,pl.ink,True)
p(80,1323,'B 档按机械臂 24 V 母线降到 15 V。实物需确认电机后孔、板背 6.6 mm 净高与侧向出线，尾板器件为占位包络。',27,pl.muted)
pl.save('B-驱动与前臂板')
