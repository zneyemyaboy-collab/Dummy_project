from scene import *
import plates as P
from whole import art,settings
def fixed(n):return n.startswith(('Arm-','00-','HW-J6','REF-Mini8'))
def whole(top=True,cam=True,angle=44.,gap=33):
 d=scene('B',gap,cam,angle,True);T=matx(105)
 for n,(v,t,c,f)in list(d.items()):
  H=T@matz(180) if top and not fixed(n) else T
  d[n]=(v@H.T,t,c,f)
 return d
def tail(p):
 out={}
 for n,(v,t,c,f)in p.items():
  if n.startswith('B01'):delta=0
  elif n.startswith('B02'):delta=12
  elif n.startswith(('REF-28D','BC-')):delta=34
  elif n.startswith('REF-2830'):delta=50
  else:continue
  out[n]=(v+vec((0,0,delta)),t,c,f)
 return out
def focus(m,w=930,h=1080,eye=(1.58,.89,.83)):
 a=orbit(eye,(0,0,1));v=np.concatenate([v[0]@a.T for v in m.values()]);origin=(v.min(0)+v.max(0))@a/2
 return render(m,(w,h),.93*min(w/np.ptp(v[:,0]),h/np.ptp(v[:,1])),origin,eye,aa=2)
def plate():
 P.setup(2250,1460,'B    /    单板 CAN 直连','夹爪新增一块 SERVO28D CAN。指长 36.5 mm，开度 0–66 mm。K230 可拆卸。','01')
 d=whole(True,True)
 a=art(d,1320,950,eye=(-1.,-.63,.414),margin=.91,ao=18)
 P.im.paste(a,(42,337));a.save(PICT/'full-top.png')
 P.rule(1396,305,1396,1292)
 q=tail(scene('B',33))
 m=focus(q,554,825,(-1.12,1.75,1.07))
 P.cut(m, (1690),(790))
 # short callouts follow the vertical drive stack
 P.txt(1510,341,'单板结构',33,P.ink,True)
 for y,x,s in [(527,1880,'28 步进电机'),(815,1886,'28D CAN'),(987,1886,'承压短尾盖'),(1158,1886,'J6 法兰')]:
  P.txt(x,y,s,25,P.red if 'CAN' in s else P.ink,True)
 P.txt(104,349,'原 J5 后盖   /   无附加板',29,P.muted,True)
 P.rule(78,1298,2172,1298)
 P.txt(80,1374,'PC  ·  USB     →     原 REF 主控     →     CAN1   1 Mbit/s     →     28D CAN     →     夹爪电机',37,P.ink,True)
 P.save('B-CAN-整机')
def more():
 for cam in [False,True]:
  d=whole(False,cam)
  art(d,1450,1096,eye=(1.,-.76,.38)).save(PICT/('full-'+('bottom' if cam else 'bare')+'.png'))
 for g in (0,33,66):
  im=bg(render(scene('B',g),size=(770,462),aa=2,ao=18,lens=44.))
  im.save(PICT/f'cam{g}.png')
 a=focus(scene('B'),1040,1040,(.82,-1.63,.84))
 bg(a).save(PICT/'hand.png')
 a=focus(scene('B',33,True),1280,1024,(1.5,.95,.64))
 bg(a).save(PICT/'wrist.png')
 a=focus({n:v for n,v in scene('B').items()if n.startswith(('REF-28D','BC-'))},1260,760,(.69,.8,-1.35))
 bg(a).save(PICT/'board.png')
if __name__=='__main__':plate();more()
