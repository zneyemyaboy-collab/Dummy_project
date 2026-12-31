"""Keep fixed copper and planes. Negotiate signal congestion, then recompute full DRC."""
from route import *
from inspect_route import render
from collections import Counter
import time,random
class Negotiate(Engine):
 def groups(self,*args,**kw):
  return super().groups(*args,**kw)
 def blocked(self,it):
  return it[0] in ('line','via') and int(it[1])>=(self.frozen[0] if it[0]=='line' else self.frozen[1])
 def masks(self,net,w):
  if not getattr(self,'nego',False):return super().masks(net,w)
  allfoot=self.foot
  self.foot=[q for q in self.foot if q[2]==net or not self.blocked(q)]
  mat=super().masks(net,w)
  self.foot=allfoot
  self.costs=np.zeros((3,self.ny,self.nx),np.int32)
  for it in self.foot:
   k,r,n,s,z=it
   if n==net or not self.blocked(it):continue
   # Penalise ripping up an already long/rerouted signal. Prefer the remaining open channels.
   price=255+min(14,self.hits[n])*89 + self.tabu.get(n,0)
   sl,a=self.occupy(s,.174+w/2)
   if z==-1:
    for i in (0,1):self.costs[(i,)+sl]+=a*price
   else:self.costs[(z,)+sl]+=a*price
   sl,a=self.occupy(s,.25+.174)
   self.costs[(2,)+sl]+=a*price
  self.costs+=self.history
  self.costs_ptr=self.costs.ctypes.data
  return mat
 def remove(self,nets):
  for a,lk in zip([self.b.route,self.b.vias],self.frozen):
   a[lk:]=[t for t in a[lk:]if t['net'] not in nets]
  self.foot=list(geometry(self.b));self.idx=len(self.b.route),len(self.b.vias)
  self.cache={}
 def conflicts(self,n):
  q=[t for t in self.foot if self.blocked(t)]
  st=shapely.STRtree([t[3] for t in q])
  move=set()
  for k,r,name,s,z in q:
   if name!=n:continue
   for idx in st.query(s,predicate='dwithin',distance=.163):
    h,u,m,t,y=q[idx]
    if m==n or (z!=y and z!=-1 and y!=-1):continue
    move.add(m)
    bounds=s.buffer(.18).intersection(t.buffer(.18))
    sl,a=self.occupy(bounds,.06)
    for L in ([z] if z!=-1 else [y] if y!=-1 else [0,1]):self.history[(L,)+sl]+=a*76
    self.history[(2,)+sl]+=a*76
    self.cache.clear()
  return move
def go():
 b=controller();assert not layout(b);main(b);assert not dry(b)[0]
 r=Negotiate(b);r.cache={};r.plane(G);r.plane(V)
 print('plane',r.bad,flush=True)
 if r.bad:raise RuntimeError('plane escape')
 r.frozen=r.idx
 r.history=np.zeros((3,r.ny,r.nx),np.int32)
 r.hits=Counter();r.tabu={}
 order=['PG','SW_EN','FLT_N','EN_READ','I_SENSE','VS_ADC','RAW_ADC','IA_ADC','IA_OUT','BUS_TX','BUS_RX','CANL','CANH','DIR','BOOT1','TYPE','SWCLK','SWDIO','CAN_RX','CAN_TX','NRST','LED_N','CMD_EN']
 pending=list(dict.fromkeys(order+[n for n in b.nets() if n not in (V,G)]))
 start=time.monotonic();best=9999
 for j in range(135):
  if not pending:break
  n=pending.pop(0);r.bad=[]
  r.nego=False;r.costs_ptr=None
  r.signal(n)
  if not r.bad:continue
  r.hits[n]+=1
  r.remove({n});r.nego=True;r.bad=[]
  r.signal(n)
  if r.bad:
   print('locked',n,r.bad,flush=True)
   r.remove({n});pending.append(n)
   if r.hits[n]>1:break
   continue
  blocked=r.conflicts(n)
  print(j,n,'redo',sorted(blocked),'queue',len(pending),'time',round(time.monotonic()-start,1),flush=True)
  r.remove(blocked);pending.extend(sorted(blocked-set(pending)))
  r.tabu={k:max(0,x-600) for k,x in r.tabu.items() if x>600}
  r.tabu[n]=3200
  if len(pending)<best or j%16==0:
   best=min(len(pending),best)
   (BASE/'work/neg-current.json').write_text(json.dumps(dict(traces=b.route,vias=b.vias,pending=pending)),encoding='utf8')
 errors,mind=dry(b)
 missing=[net for net in b.nets()if net not in (G,V) and len(r.groups(net))!=1]
 for layer in (0,1):render(b,BASE/'work'/f'neg{layer}.png',k=24,layer=layer)
 print('finished',len(b.route),len(b.vias),errors[:9],mind,missing,flush=True)
 (BASE/'work/neg-final.json').write_text(json.dumps(dict(traces=b.route,vias=b.vias,pending=missing)),encoding='utf8')
 assert not missing and not errors
 b.save()
if __name__=='__main__':go()
