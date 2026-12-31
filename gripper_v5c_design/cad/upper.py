"""J6 output at a half-turn for the upper-camera design review. Keep the housing, hub input and robot unchanged."""
from camera import *
from into_arm import export_into_dummy,load_xcaf,TDF_LabelSequence,walk,TopLoc_Location
from survey import read,stem
from fit_arm import gap_between
from publish import assembly
def rolled(g=33):
 out={}
 for n,(s,c) in setup('B',g).items():
  if n.startswith('REF-Mini8'):
   solids=s.Solids()
   assert len(solids)==32 and abs(solids[0].BoundingBox().zmax)<.15
   s=cq.Compound.makeCompound([rot(solids[0])]+solids[1:])
  elif not n.startswith(('00-','HW-J6-')):s=rot(s)
  out[n]=(s,c)
 return out
def physical():
 p=rolled()
 b={n:bounds(s)for n,(s,c) in p.items()}
 checks=[];fault=[]
 for i,(name,bx)in stem().items():
  if bx[5]<-43.:continue
  for n,v in b.items():
   if gap_between(v,bx)>-.0002:continue
   ov=overlap(p[n][0],read(i));checks.append([n,i,round(ov,6)])
   if ov>.001:fault.append(checks[-1])
 print('contacts',checks,flush=True);assert not fault
 for n,(s,c)in p.items():
  if n.startswith(('HW-Flange','B01')):
   vol=overlap(s,p['REF-Mini8-50'][0]);assert vol<.001,(n,vol)
 f=OUT/'B'/'Dummy-V2-B-CAN-Top.step'
 export_into_dummy(p,str(f),tf())
 print('written',f.name,flush=True)
 d,t=load_xcaf(str(f));roots=TDF_LabelSequence();t.GetFreeShapes(roots);ls=[]
 assert roots.Length()==1
 walk(t,roots.Value(1),TopLoc_Location(),[],0,ls)
 res={'contacts_with_original':checks,'interference':fault,'original':0,'addon':0,'anchors':{}}
 for names,j,sh,leaf in ls:
  if not leaf:continue
  dest='addon' if 'GV5C (28D' in '/'.join(names)else 'original'
  res[dest]+=1;n=names[-1].split('<')[0]
  if n in ['K-REF-Optic','B10-Blade-R','B11-Pad-R','REF-28D-CAN-PCB','B02-CAN-Cap','00-Pilot56']:
   v=old.xform(cq.Shape.cast(sh),old.invert(tf()))
   r=v.Center().toTuple()
   assert math.dist(r,p[n][0].Center().toTuple())<.01
   res['anchors'][n]=qround(r)
   if n=='B10-Blade-R':res['tip_z']=round(v.BoundingBox().zmax,3)
 assert len(res['anchors'])==6 and res['original']==180 and res['addon']==len(p) and abs(res['tip_z']-114.15)<.01
 write('arm-upper.json',res);print('checked',res['anchors'],flush=True)
if __name__=='__main__':physical()
