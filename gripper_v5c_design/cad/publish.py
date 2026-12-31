"""Generate neutral solids and scale-preserving samples. One of each unique part."""
from model import *
import collections,struct,math,traceback
from pathlib import Path
def meshcheck(path):
 data=path.read_bytes()
 n=struct.unpack_from('<I',data,80)[0];assert len(data)==84+n*50
 edge=collections.Counter();v=0.
 for i in range(n):
  t=struct.unpack_from('<12f',data,84+i*50)
  a,b,c=t[3:6],t[6:9],t[9:12]
  for p,q in [(a,b),(b,c),(c,a)]:edge[(p,q)]+=1
  v+=(a[0]*(b[1]*c[2]-b[2]*c[1])+a[1]*(b[2]*c[0]-b[0]*c[2])+a[2]*(b[0]*c[1]-b[1]*c[0]))/6
 non=sum(v!=1 or edge[(j,k)]!=1 or k==j for (k,j),v in edge.items())
 return {'triangles':n,'bad_directed_edges':non,'mm3':round(v,4)}
def stl(s,path):
 bb=s.BoundingBox()
 s=shift(s,-bb.xmin,-bb.ymin,-bb.zmin)
 s.exportStl(str(path),tolerance=.012,angularTolerance=.1,relative=False)
 return meshcheck(path)
def precise(s):
 from OCP.BRepGProp import BRepGProp
 from OCP.GProp import GProp_GProps
 g=GProp_GProps()
 BRepGProp.VolumeProperties_s(s.wrapped,g,1.0e-8,True,False)
 return g.Mass()
def stepcheck(s,f):
 assert s.isValid() and len(s.Solids())==1,f.name
 s.exportStep(str(f))
 a=cq.importers.importStep(str(f)).val()
 delta=precise(a)-precise(s)
 r=dict(bounds=bounds(s),mm3=round(precise(s),4),step_readback=bool(a.isValid() and len(a.Solids())==1 and abs(delta)<max(.005,1e-5*s.Volume())),delta_mm3=round(delta,7))
 return r
def assembly(p,path,label):
 asm=cq.Assembly(name=label)
 for n,(s,c) in p.items():asm.add(s,name=n,color=cq.Color(*c))
 asm.export(str(path))
 check=cq.Assembly.load(str(path))
 names={n.split('/')[-1] for s,n,loc,c in check}
 total=sum(s.Volume() for s,c in p.values())
 loaded=sum(s.Volume() for s,n,loc,c in check)
 valid=all(s.isValid() for s,n,loc,c in check)
 r={'file':path.name,'count':len(names),'delta_mm3':round(loaded-total,6),'names_match':names==set(p),'all_valid':valid,'passed':names==set(p) and abs(loaded-total)<max(.005,total*1e-5) and valid}
 print('STEP',r,flush=True)
 return r
def tools():
 # Mini8 unpowered GO envelope, mating rings, wrist seat and horn probes. No loaded use.
 a=spacer()
 u=A.flange()
 u=cut(u,*[box(*sorted([12.1*k,25*k]),-16,16,-3,13) for k in (-1,1)])
 horn=cut(cyl(8.55,0,3),cyl(3.15,-1,4),*insert_holes(A.HORN,1.08,-1,4))
 shaft=fuse(box(-15,15,-15,15,0,3,2.8),cyl(3.98,3,6.2))
 shaft=cut(shaft,cyl(11.10,-1,2.22),cyl(2.60,-1,8),*insert_holes(B.HOLES,1.34,-1,4))
 coupon=cut(box(-13,13,-7,7,0,5,1.9),*[cyl(d/2,-1,6,x,0) for x,d in zip([-8,0,8],[3.04,3.12,3.20])])
 b=box(-10,10,-6.6,6.6,0,2.7,1.1)
 for y in (-4,4):b=cut(b,cyl(1.08,-.1,3,0,y))
 return {'00-J6-pocket-56':a,'01-Mini8-pilot':u,'02-A-Horn-PCD12':horn,'03-B-28-Pilot':shaft,'04-D3-joint':coupon,'05-B-MGN05':b}
def unique(k):
 p=model(k,19.6 if k=='A' else 33.)
 d={}
 for n,(s,c) in p.items():
  if not n.startswith(k) or len(n)<3 or not n[1:3].isdigit():continue
  i=n[:3]
  if i in d:continue
  if k=='A' and n.startswith(('A08','A09','A10','A11','A12','A13','A14','A02','A03','A04','A05')):s=s.rotate((0,0,0),(1,0,0),-90)
  if i in ('A06','A07'):s=s.rotate((0,0,0),(1,0,0),-90)
  if i=='B02':s=s.rotate((0,0,0),(0,1,0),90)
  if i in ('B11',):s=s.rotate((0,0,0),(0,1,0),-90)
  d[i]=(n,s)
 return [(n,s) for i,(n,s) in sorted(d.items())]
def components(k):
 r={}
 for n,s in unique(k):
  f=OUT/k/'parts'/(n+'.step')
  b=s.BoundingBox()
  s=shift(s,-b.xmin,-b.ymin,-b.zmin)
  t=r[n]=stepcheck(s,f)
  t['mesh']=stl(s,OUT/k/'stl'/(n+'.stl'))
  print(n,t['step_readback'],t['mesh']['bad_directed_edges'],flush=True)
 write('parts'+k+'.json',r)
def fit():
 r={}
 f=OUT/'common'/'00-Pilot56.step'
 r['00-Pilot56']=stepcheck(spacer(),f)
 for n,s in tools().items():
  assert s.isValid() and len(s.Solids())==1,n
  r[n]=stl(s,OUT/'fit'/(n+'.stl'))
 write('coupons.json',r)
 print('fit',r,flush=True)
def publish(k):
 r=[]
 for g in (33,0,66):
  p=model(k,g)
  r.append(assembly(p,OUT/k/f'GV5C-{k}-{g:02}.step',f'GV5C-{k}-M8-{g:02}'))
  write('assembly'+k+'.json',r)
def main():
 jobs=sys.argv[1:] or ['partsA','partsB','coupons','assyA','assyB']
 for task in jobs:
  print(task,flush=True)
  try:
   if task.startswith('parts'):components(task[-1])
   elif task=='coupons':fit()
   elif task.startswith('assy'):publish(task[-1])
   else:raise ValueError(task)
  except Exception:traceback.print_exc()
if __name__=='__main__':main()
