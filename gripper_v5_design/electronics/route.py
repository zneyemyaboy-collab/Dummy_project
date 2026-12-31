"""Construct A & B copper from design.py. Locked power tree + short fan-outs on solid planes + grid router."""
from layout_check import *
import ctypes,subprocess
import numpy as np
from collections import defaultdict
P=BASE/'work/grid.static.dll'
D=.1
def loadgrid():
 src=BASE/'electronics/grid.cpp'
 if not P.exists() or P.stat().st_mtime<src.stat().st_mtime:
  subprocess.run(['g++','-O3','-std=c++17','-shared','-static','-static-libgcc','-static-libstdc++',str(src),'-o',str(P)],check=True)
 dll=ctypes.CDLL(str(P)).walkgrid
 i=ctypes.c_int;ptr=ctypes.c_void_p
 dll.argtypes=[i,i,ptr,ptr,i,i,i,i,ptr,i];dll.restype=i
 return dll
def track(b,net,w,*path,l=0):
 pts=[]
 for p in path:
  if isinstance(p,str):
   z=b.pin(p)
   assert z.net==net,(net,p,z.net)
   p=(z.x,z.y)
  if not pts or pts[-1]!=tuple(p):pts.append(tuple(p))
 if len(pts)>1:b.route.append(dict(net=net,w=w,pts=pts,l=l))
def via(b,net,x,y,d=.58,hole=.28):
 b.vias.append(dict(net=net,x=round(x,5),y=round(y,5),d=d,hole=hole))
def main(b):
 t=lambda *a,**kw:track(b,*a,**kw)
 # input PHYSICAL 24V pair, fused series and reverse diode
 t('BUS24',.95,'J1.2','J1.1',(2.15,15.8),'F1.1')
 t('FUSED',1.3,'F1.2',(2.15,28.55),'D1.2')
 t(I,1.35,'D1.1',(12.75,31),(15.57,28.18),'U3.2','U3.3','U3.4')
 t(I,1.,'U3.4',(20.65,23.25),'C15.1')
 t(I,.87,'U3.2',(15.57,26.12),'C14.1')
 t(I,.85,'C14.1',(9.22,23.55),(8.12,22.45),(7.3,22.45),'D2.1')
 t(I,.36,'C14.1','TP2.1')
 # regulated 6V line, eFuse input & output. Neck only at the VQFN toe.
 t(R,1.55,'U3.9','U3.10','U3.11',(38.43,24.18),'C16.1')
 t(R,1.45,'C16.1',(39.3,23.8),(40.45,22.65),(45.65,22.65),(48.1,20.2),(51.3,20.2),(52.2,21.1),'C20.1')
 t(R,.95,'C20.1',(52.2,22.8),(53.,22.8))
 for i in (1,2):t(R,.31,(53.,22.8),(53.,b.pin('U5.'+str(i)).y),'U5.'+str(i))
 t(R,.31,'U5.5',(52.35,24.55),(52.2,24.4),'C20.1')
 for i in (17,18):t(S,.31,'U5.'+str(i),(58.05,b.pin('U5.'+str(i)).y),(58.05,22.8))
 t(S,.83,(58.05,22.8),(58.6,22.8),(59.2,22.8),(60.4,22.8),(60.65,23.05),(62.5,23.05),(63.7,21.85),'C24.1')
 t(S,1.05,'C25.1',(60.75,13.75),(58.8,11.8),'R35.1')
 t('JR6',1.18,'R35.2',(64.2,11.4),(69.2,16.4),'J2.2')
 t(S,.2,'R35.1','U6.8')
 t('JR6',.2,'R35.2','U6.1')
 t('JR6',1.15,'J2.2',(69.2,17.25),(73.5,21.55),'D4.1')
 t(S,1.05,'C24.1',(63.7,15.35),(62.85,14.5),'C25.1')
 # Xtal short traces; caps share their signal node. No via unterminated.
 t('OSCIN',.18,'U1.5',(30.2,14.05),(29.15,13.0),'Y1.1',(28.55,13.0),(26.90,11.35),'C8.1')
 t('OSCOUT',.18,'U1.6',(30.84,14.55),(29.59,15.8),(27.80,15.8),'Y1.3',(25.55,14.7),'C9.1')
 # VQFN compact fan-out, narrow digital sense traces escape before plane vias
 t('PG',.17,'U5.16',(58.25,23.55),(58.44,23.74))
 via(b,'PG',58.44,23.74)
 t('PGTH',.17,'U5.15',(57.85,24.05),(58.22,24.42),(59.31,24.42),'R21.1')
 t('FLT_N',.17,'U5.14',(57.84,24.55),(58.31,25.02),(58.58,25.02))
 via(b,'FLT_N',58.58,25.02)
 t('IMON',.17,'U5.13',(57.76,25.05),(58.83,26.12),(59.6,26.12),'R19.1')
 t('SOFT',.18,'U5.9',(55.25,26.45),(54.05,27.65),'C21.1')
 t('SW_EN',.18,'U5.12',(56.75,26.90),(57.4,27.55),'R18.1')
 t('ILIM',.18,'U5.10','R17.1')
 via(b,G,54.20,26.57)
 t(G,.2,'U5.8',(54.75,26.02),(54.20,26.57))
 # SWCLK and SWDIO stay reachable even with both SPI and CAN remapped.
 for label,viaX,viaY in [('U1.37',38.75,11.99),('U1.34',38.89,13.41),('U1.46',34.25,12.55),('U1.7',33.09,14.79),('U1.40',37.25,12.06)]:
  pad=b.pin(label);net=pad.net
  if abs(viaX-pad.x)>abs(viaY-pad.y):
   sign=1 if viaX>pad.x else -1
   t(net,.18,label,(viaX-sign*abs(viaY-pad.y),pad.y),(viaX,viaY))
  else:t(net,.18,label,(viaX,viaY))
  via(b,net,viaX,viaY)
 t('MCU_CS',.18,'U1.38',(38.25,9.47),(39.2,9.47),'R9.1')
 t('PGTH',.17,'R21.1',(59.8,24.13),(60.69,25.02),(62.1,25.02),(62.7,24.42),'R22.1')
 t('AVDD',.21,'U1.9',(30.6,16.05),(30.25,16.4),'C6.1')
 for num,x,y in [(10,33.45,16.43),(11,34.3,17.45),(12,32.66,18.46),(43,35.75,12.55)]:
  j='U1.'+str(num);p=b.pin(j)
  if num==12:t(p.net,.18,j,(32.35,17.55),(32.66,17.86),(x,y))
  elif num==10:t(p.net,.18,j,(33.33,16.55),(x,y))
  elif num==11:t(p.net,.18,j,(33.9,17.05),(x,y))
  else:t(p.net,.18,j,(x,y))
  via(b,p.net,x,y)
 via(b,'NRST',29.08,19.53)
 t('NRST',.18,'C10.1',(29.08,19.53))
 t('NRST',.18,(29.08,19.53),(29.08,18.8),(30.05,17.83),(33.09,14.79),l=1)
 t('AVDD',.21,(30.25,16.4),(30.05,16.2),(28.,16.2),(27.25,16.95),'C7.1')
 t('AVDD',.28,'C7.1',(27.25,18.25),'FB1.1')
 via(b,'IA_OUT',33.24,20.45)
 t('IA_OUT',.18,'R36.1',(32.9,20.15),(33.24,20.45))
 via(b,'EN_READ',38.83,16.05)
 t('EN_READ',.18,'U1.28',(38.83,16.05))
 # VQFN and DDA thermal arrays, class filled + capped via-in-pad.
 for x,y in [(55.5,23.8),(54.62,23.8),(56.38,23.8),(55.5,22.92),(55.5,24.68),
             (48.35,12.95),(49.65,12.95),(48.35,14.25),(49.65,14.25)]:
  via(b,G,x,y,.42,.2)
 # close bypass pairs and MCU fingers, short copper to VDD/AVDD.
 for k in [('U1.1','C1.1'),('U1.24','C2.1'),('U1.36','C3.1'),('U1.48','C4.1'),('U2.3','C11.1'),('U4.1','C18.1')]:
  p,q=map(b.pin,k)
  if k[0]=='U1.48':t(V,.24,k[0],(33.25,9.7),(32.98,9.43),(32.05,9.43),(31.3,8.68),k[1])
  elif k[0]=='U4.1':t(V,.52,k[0],(45.7,11.7),k[1])
  elif k[0]=='U1.1':t(V,.23,k[0],(30.75,12.05),k[1])
  else:t(V,.23,k[0],(q.x,p.y),k[1])
def geometry(b):
 for q,p in b.pads():
  if p.kind=='npth':
   # copper exclusion around screw head and full through clearance
   g=Point(p.x,p.y).buffer(2.7 if b.tag=='A' else 1.675)
   yield 'hole',q,'',g,-1
  else:yield 'smd' if p.drill==0 else 'pth',q,p.net,padshape(p),-1 if p.drill else 0
 for i,t in enumerate(b.route):
  yield 'line',str(i),t['net'],LineString(t['pts']).buffer(t['w']/2,quad_segs=12),t['l']
 for i,v in enumerate(b.vias):yield 'via',str(i),v['net'],Point(v['x'],v['y']).buffer(v['d']/2),-1
def dry(b):
 # continuous geometry DRC, independent of grid search.
 pairs=[];p=Polygon(b.outline).buffer(-.25)
 q=list(geometry(b));g=[a[3] for a in q];tree=shapely.STRtree(g)
 mind=2.
 for i,(k,id,n,s,z) in enumerate(q):
  if k!='hole' and not p.covers(s):pairs.append(('EDGE',k,id,n))
  for j in tree.query(s,predicate='dwithin',distance=.45):
   if j>=i:continue
   kind,idx,m,h,y=q[j]
   if z!=-1 and y!=-1 and z!=y:continue
   dis=s.distance(h)
   if n and m==n:
    if k=='via' and kind in ['smd','pth','via'] and idx not in ('U5.25','U4.9') and dis<.03:
     pairs.append(('VIA-PAD',n,id,idx,round(dis,4)))
    continue
   limit=.16
   if (n in ('BUS24','FUSED',I) or m in ('BUS24','FUSED',I)) and n!=G and m!=G:limit=.24
   if k=='hole' or kind=='hole':limit=.10
   mind=min(mind,dis)
   if dis+1e-6<limit:pairs.append((n,k,id,m,kind,idx,round(dis,4)))
 return pairs,mind
if __name__=='__main__' and 'fixed' in sys.argv:
 b=controller();main(b)
 print(dry(b))

from functools import lru_cache
class Engine:
 def __init__(self,b):
  self.b=b;self.nx=round(b.w/D)+1;self.ny=round(b.h/D)+1
  self.slab=self.nx*self.ny
  self.walk=loadgrid()
  self.foot=list(geometry(b))
  self.idx=len(b.route),len(b.vias)
  self.G=Polygon(b.outline)
  self.bad=[]
  self.yy,self.xx=np.mgrid[:self.ny,:self.nx]*D
  self.edge=shapely.contains_xy(self.G.buffer(-.42),self.xx,self.yy)
  self.ve=shapely.contains_xy(self.G.buffer(-.62),self.xx,self.yy)
  self.active=[]
  self.out=np.empty(40000,np.int32)
  self.guard={}
  for ref,u in b.parts.items():
   if u.pkg=='XTAL3225':
    self.guard[ref]=rect(u.x,u.y,4.0,3.0)
 def occupy(self,geo,gap):
  key=(id(geo),round(gap,4))
  if key in self.cache:return self.cache[key]
  shape=geo.buffer(gap,quad_segs=12)
  x,y,X,Y=shape.bounds
  x=max(0,int(x/D));y=max(0,int(y/D));X=int(X/D)+2;Y=int(Y/D)+2
  sl=slice(y,Y),slice(x,X)
  a=shapely.intersects_xy(shape,self.xx[sl],self.yy[sl])
  self.cache[key]=(sl,a)
  return sl,a
 def masks(self,net,w):
  mat=np.zeros((5,self.ny,self.nx),dtype='uint8')
  mat[:2]=~self.edge;mat[2]=~self.ve
  for k,ref,n,s,z in self.foot:
   same=n==net
   margin=(.2 if k=='hole' else .275 if n in (I,'BUS24','FUSED') and net!=G else .182)
   if not same:
    sl,a=self.occupy(s,margin+w/2)
    if z==-1:mat[(slice(0,2),)+sl]|=a
    else:mat[(z,)+sl]|=a
   if same and k=='line':continue
   sl,a=self.occupy(s,.29+(.075 if same and k=='smd' else margin))
   mat[(2,)+sl]|=a
  if net not in ('OSCIN','OSCOUT',G):
   for g in self.guard.values():
    sl,a=self.occupy(g,.11)
    mat[(slice(0,3),)+sl]|=a
  return mat
 def add_new(self):
  nr,nv=self.idx
  for i in range(nr,len(self.b.route)):
   t=self.b.route[i]
   self.foot.append(('line',str(i),t['net'],LineString(t['pts']).buffer(t['w']/2,quad_segs=12),t['l']))
  for i in range(nv,len(self.b.vias)):
   v=self.b.vias[i];self.foot.append(('via',str(i),v['net'],Point(v['x'],v['y']).buffer(v['d']/2),-1))
  self.idx=(len(self.b.route),len(self.b.vias))
 def encode(self,x,y,z):
  return round(x/D)+round(y/D)*self.nx+z*self.slab
 def decode(self,k):
  return (k%self.nx/10,(k%self.slab)//self.nx/10,k//self.slab)
 def points(self,item):
  k,r,n,s,z=item
  if k in ('smd','pth'):
   p=self.b.pin(r)
   return [self.encode(p.x,p.y,L) for L in ([0,1] if z==-1 else [z])]
  if k=='via':
   p=self.b.vias[int(r)]
   return [self.encode(p['x'],p['y'],L) for L in (0,1)]
  t=self.b.route[int(r)]
  out=[]
  for (x,y),(X,Y) in zip(t['pts'],t['pts'][1:]):
   v=max(1,round(max(abs(X-x),abs(Y-y))/D))
   for i in range(v+1):out.append(self.encode(x+(X-x)*i/v,y+(Y-y)*i/v,z))
  return out
 def groups(self,net,plane=False):
  # actual connected copper islands
  parts=[q for q in self.foot if q[2]==net];ds=list(range(len(parts)))
  def parent(j):
   while ds[j]!=j:j=ds[j]
   return j
  gs=[q[3] for q in parts];tree=shapely.STRtree(gs)
  for i,j in tree.query(gs,predicate='intersects').T:
   if j<=i:continue
   if parts[i][4]==parts[j][4] or -1 in (parts[i][4],parts[j][4]):ds[parent(j)]=parent(i)
  packs=defaultdict(list)
  for i,item in enumerate(parts):packs[parent(i)].append(item)
  return [(j,items) for j,items in packs.items() if not (plane and any(t[4]==-1 for t in items))]
 def path(self,src,goal,net,w,plane=False,novia=False,mask=None):
  mat=self.masks(net,w) if mask is None else mask
  targets=mat[3:].reshape(-1);targets.fill(0)
  targets[goal]=1
  start=np.array(src,dtype=np.int32)
  ct=self.walk(self.nx,self.ny,mat.ctypes.data,start.ctypes.data,len(start),int(plane),int(novia),10,self.out.ctypes.data,len(self.out))
  if ct<=0:return False
  path=[self.decode(int(j)) for j in self.out[:ct]]
  prevdir=None;last=path[0];pts=[last[:2]]
  layer=last[2]
  for current in path[1:]:
   x,y,z=current
   if z!=layer:
    track(self.b,net,w,*pts,l=layer)
    via(self.b,net,x,y)
    layer=z;pts=[(x,y)];prevdir=None
   else:
    d=(round(x-last[0],2),round(y-last[1],2))
    if d==prevdir:pts[-1]=(x,y)
    else:pts.append((x,y))
    prevdir=d
   last=current
  track(self.b,net,w,*pts,l=layer)
  if plane and not targets[self.out[ct-1]]:via(self.b,net,*path[-1][:2])
  self.add_new()
  return True
 def plane(self,net):
  groups=self.groups(net,True)
  # fan out small IC pads first. Nearby spokes can share this return via.
  groups.sort(key=lambda g:min(s[3].area for s in g[1]))
  done=[q for _,gp in self.groups(net) if any(t[4]==-1 for t in gp) for q in gp]
  targets=[j for it in done for j in self.points(it)]
  for _,items in groups:
   src=[k for t in items for k in self.points(t)]
   w=.25 if any(q[3].area<.4 for q in items) else .38
   size=len(self.foot)
   result=False
   for d in [w,.2,.17]:
    if self.path(src,targets,net,d,plane=True):
     result=True;break
   if not result:
    self.bad.append((net,items[0][1]));continue
   targets.extend(src)
   for it in self.foot[size:]:targets.extend(self.points(it))
 def signal(self,net):
  if not net:return
  groups=[items for _,items in self.groups(net)]
  if len(groups)<2:return
  # start with largest existing trunk or net hub, then connect closest island
  groups.sort(key=lambda v:sum(q[3].area for q in v),reverse=True)
  def pts(g):return list(dict.fromkeys(k for t in g for k in self.points(t)))
  done=groups.pop(0);goal=pts(done)
  w=.3 if net in (S,R,I,'AVDD',G,V) else .2 if net in ('CANH','CANL') else .18
  mask=self.masks(net,w)
  while groups:
   cost=[min(float(p[3].distance(q[3])) for p in it for q in done) for it in groups]
   i=min(range(len(groups)),key=lambda ii:cost[ii])
   take=groups.pop(i);src=pts(take)
   size=len(self.foot)
   if not(self.path(src,goal,net,w,mask=mask) or (w>.17 and self.path(src,goal,net,.17))):
    self.bad.append((net,take[0][1]));continue
   goal.extend(src)
   done.extend(take)
   for p in self.foot[size:]:
    goal.extend(self.points(p));done.append(p)
   if len(self.foot)>size:mask=self.masks(net,w)
 def run(self):
  self.cache={}
  b=self.b
  if b.tag=='A':
   priority=['IA_ADC','IA_OUT','MCU_CLK','MCU_MO','SWCLK','SWDIO','CAN_TX','CAN_RX','PG','FLT_N','EN_READ','NRST','UART_TX','UART_RX','CANL','CANH','AVDD','ILIM','UV','OV','SOFT','ADJ_M','TRIM','PGTH','IMON','I_SENSE',R,S,'MCU_MO','MCU_CLK','MCU_CS','PWM50','RAW_ADC','VS_ADC','SDO','MOSI','SCK','CS_N']
   self.plane(G);self.plane(V)
  else:
   priority=[G,V,'SCK','CS_N','MOSI','SDO','MISO']
  for net in dict.fromkeys(priority+list(b.nets())):
   if b.tag=='A' and net in [G,V]:continue
   self.signal(net)
  self.cache={}
  return self.bad
if __name__=='__main__' and 'fixed' not in sys.argv:
 for b in [pickup(),controller()]:
  if len(sys.argv)>1 and b.tag not in sys.argv:continue
  assert layout(b)==[],layout(b)
  if b.tag=='A':main(b)
  r=Engine(b);bad=r.run()
  print('routed',b.tag,len(b.route),len(b.vias),'unrouted',bad,flush=True)
  print('drc',dry(b),flush=True)
  if bad or dry(b)[0]:raise SystemExit('REVIEW NEEDED - refusing to overwrite accepted layout')
  b.save()
