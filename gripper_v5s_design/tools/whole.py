import plates as pl
from scene import *
def build(k,attached=True,g=33):
 d=scene(k,g,attached,arm=True)
 T=matx(105)
 for n in d:
  v=d[n]
  d[n]=(v[0]@T.T,*v[1:])
 return d
def settings(d,W,H,eye,margin=.902):
 T=orbit(eye,(0,0,1))
 minima=[];maxima=[]
 for pts,*q in d.values():
  a=pts@T.T;minima.append(np.min(a,axis=0));maxima.append(np.max(a,axis=0))
 l=np.min(minima,axis=0);r=np.max(maxima,axis=0)
 cen=(l+r)/2@T
 scale=min(W/(r[0]-l[0]),H/(r[1]-l[1]))*margin
 return cen,float(scale),T
def contact(W,H,scale,T,center,c):
 im=Image.new('RGB',(W,H),c)
 a=np.array(im,dtype=np.float32)
 origin=scale*(T@(vec((.67,110.82,-167.22))-center))
 xs=(np.arange(W,dtype='f')-W/2-origin[0])/scale
 ys=(np.arange(H,dtype='f')-H/2+origin[1])/scale
 h=max(.065,T[2,2]);y,x=np.meshgrid(ys/h,xs,indexing='ij')
 halo=.14*np.exp(-((x+3)**2/5400+(y-4)**2/5300))
 for wx,wy,s in [(52,47,.10),(44,41,.18)]:
  z1=x*T[0,0]-y*T[1,0]/h
  z2=x*T[0,1]-y*T[1,1]/h
  halo+=s*np.exp(-((z1/wx)**6+(z2/wy)**6))
 a*=1-halo[...,None]
 return Image.fromarray(a.astype('uint8'))
def art(d,W,H,eye=(1.,-.65,.40),aa=2,c='#f5f6f6',margin=.905,ao=24):
 center,scale,T=settings(d,W,H,eye,margin)
 im=render(d,(W,H),scale,center,eye,(0,0,1),aa=aa,ao=ao)
 out=contact(W,H,scale,T,center,c);out.paste(im,(0,0),im)
 return out
def duo(attached=True):
 pl.setup(2360,1530,'装到 Dummy V2 上','原整机装配姿态，开度 33 mm。两款共用 J6 的 50∶1 谐波减速器。'+('图中装有可拆卸 K230。' if attached else '图中已取下相机和支架。'),'01')
 for i,k in enumerate('AB'):
  d=build(k,attached)
  im=art(d,1112,1000,aa=2)
  pl.im.paste(im,(55+i*1145,320));x=108+i*1145
  pl.txt(x,1350,k,47,pl.red,True,True)
  pl.txt(x+74,1346,'平行连杆舵机'if k=='A'else'同轴 28 步进',41,pl.ink,True)
  pl.txt(x+74,1420,'连杆随开度收折，闭合时手掌最宽约 58 mm。' if k=='A' else '电机外露，双齿条沿中心导轨平移，横轨长 108 mm。',27,pl.muted)
  im.save(PICT/f'Dummy-{k}-{"cam" if attached else "bare"}.png')
 pl.rule(1180,325,1180,1455)
 pl.save('整机-带K230' if attached else '整机-裸爪')
if __name__=='__main__':
 duo(True);duo(False)
