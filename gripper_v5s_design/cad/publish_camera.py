from camera import *
from publish import assembly,stepcheck,stl,unique
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
def distance(a,b):
 g=BRepExtrema_DistShapeShape(a.wrapped,b.wrapped);g.Perform()
 assert g.IsDone()
 return g.Value()
def cleanpin():
 pb=ROOT/'reports'/'partsB.json';r=json.loads(pb.read_text(encoding='utf8'))
 n,s=next((n,s)for n,s in unique('B') if n=='B05-Pinion')
 b=s.BoundingBox()
 rr=stepcheck(shift(s,-b.xmin,-b.ymin,-b.zmin),OUT/'B/parts/B05-Pinion.step')
 print(rr,flush=True);r[n].update(rr);write('partsB.json',r)
 assert rr['step_readback']
def run():
 dest=OUT/'camera';dest.mkdir(exist_ok=True)
 r={'nominal_pitch_deg':ANGLE,'axis_home_deg':NOMINAL,'pivot_mm':qround(PIV),'optical_centers':{k:qround(optical(ANGLE[k])) for k in 'AB'},'U20_clearance_mm':distance(carrier()['K-REF-LAN'][0],carrier()['K01-Saddle'][0]),'parts':{},'A':{},'B':{}}
 print('U20 side clearance',r['U20_clearance_mm'],flush=True)
 for n,s in [('K01-Saddle',cradle()),('K02-A-Yoke',shoe('A')),('K02-B-Yoke',shoe('B'))]:
  m=r['parts'][n]=stepcheck(s,dest/(n+'.step'))
  m['mesh']=stl(s,dest/(n+'.stl'))
  print(n,m['step_readback'],m['mesh']['bad_directed_edges'],flush=True)
  assert m['step_readback'] and not m['mesh']['bad_directed_edges']
 for k in 'AB':
  checks=r[k]['poses']={}
  for a in [ANGLE[k],40.,54.]:
   p=setup(k,33,a)
   def cond(i,j):
    if not (i.startswith('K') or j.startswith('K')):return False
    if a==ANGLE[k]:return True
    return (i in carrier())!=(j in carrier())
   h,c=collisions(p,cond);checks[str(a)]={'AABB_candidates':c,'overlap':h}
   print(k,a,c,len(h),flush=True);write('camera-install.json',r)
   assert not h
  p=kit(k)
  mesh('K'+k,p)
  ix={n:dict(mm3=s.Volume(),center=s.Center().toTuple(),bounds=bounds(s),moving_angle=n in carrier()) for n,(s,c) in p.items()}
  write('K'+k+'-parts.json',ix)
  r[k]['remove']=removed(k)
  write('camera-install.json',r)
 for k in 'AB':
  p=kit(k)
  r[k]['kit']=assembly(p,dest/f'K230-{k}-{int(ANGLE[k])}deg.step','K230-Kit-'+k)
  r[k]['hand']=assembly(setup(k),OUT/k/f'GV5S-{k}-K230.step','GV5S-K230-'+k)
  write('camera-install.json',r)
if __name__=='__main__':run()
