"""Construct A & B copper from design.py. Locked power tree + short fan-outs on solid planes + grid router."""
from layout_check import *
import ctypes,subprocess
import numpy as np
from collections import defaultdict
P=BASE/'work/neggrid.dll'
D=.1
def loadgrid():
 src=BASE/'electronics/neggrid.cpp'
 if not P.exists() or P.stat().st_mtime<src.stat().st_mtime:
  subprocess.run(['g++','-O3','-std=c++17','-shared','-static','-static-libgcc','-static-libstdc++',str(src),'-o',str(P)],check=True)
 dll=ctypes.CDLL(str(P)).walkgrid
 i=ctypes.c_int;ptr=ctypes.c_void_p
 dll.argtypes=[i,i,ptr,ptr,i,i,i,i,ptr,i,ptr];dll.restype=i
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
def via(b,net,x,y,d=.50,hole=.23):
 b.vias.append(dict(net=net,x=round(x,5),y=round(y,5),d=d,hole=hole))
def main(b):
 from fixed import critical
 critical(b,track,via)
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
   margin=(.2 if k=='hole' else .275 if n in (I,'BUS24','FUSED') and net!=G else .174)
   if not same:
    sl,a=self.occupy(s,margin+w/2)
    if z==-1:mat[(slice(0,2),)+sl]|=a
    else:mat[(z,)+sl]|=a
   if same and k=='line':continue
   sl,a=self.occupy(s,.25+(.060 if same and k=='smd' else margin))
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
  ct=self.walk(self.nx,self.ny,mat.ctypes.data,start.ctypes.data,len(start),int(plane),int(novia),10,self.out.ctypes.data,len(self.out),getattr(self,'costs_ptr',None))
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
  w=.3 if net in (S,R,I,'AVDD',G,V) else .2 if net in ('CANH','CANL') else .17
  mask=self.masks(net,w)
  while groups:
   cost=[min(float(p[3].distance(q[3])) for p in it for q in done) for it in groups]
   i=min(range(len(groups)),key=lambda ii:cost[ii])
   take=groups.pop(i);src=pts(take)
   size=len(self.foot)
   if not(self.path(src,goal,net,w,mask=mask) or (w>.16 and self.path(src,goal,net,.16))):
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
   priority=['PG','SW_EN','LED_N','VS_ADC','IA_ADC','IA_OUT','SWCLK','SWDIO','BUS_TX','BUS_RX','DIR','CAN_TX','CAN_RX','PG','FLT_N','EN_READ','NRST','CANL','CANH','AVDD','ILIM','UV','OV','SOFT','PGTH','I_SENSE',R,S,'RAW_ADC','VS_ADC']
   self.plane(G);self.plane(V)
  else:
   priority=[G,V,'SCK','CS_N','MOSI','SDO','MISO']
  for net in dict.fromkeys(priority+list(b.nets())):
   if b.tag=='A' and net in [G,V]:continue
   self.signal(net)
  self.cache={}
  return self.bad
if __name__=='__main__' and 'fixed' not in sys.argv:
 for b in [controller()]:
  if len(sys.argv)>1 and b.tag not in sys.argv:continue
  assert layout(b)==[],layout(b)
  if b.tag=='A':main(b)
  r=Engine(b);bad=r.run()
  from inspect_route import render
  for layer in (0,1):render(b,BASE/'work'/f'test-board-{layer}.png',k=24,layer=layer)
  if bad:
   dat=BASE/'work/last-route.json'
   dat.write_text(json.dumps(dict(lines=b.route,vias=b.vias)),encoding='utf8')
  print('routed',b.tag,len(b.route),len(b.vias),'unrouted',bad,flush=True)
  print('drc',dry(b),flush=True)
  if bad or dry(b)[0]:raise SystemExit('REVIEW NEEDED - refusing to overwrite accepted layout')
  b.save()
