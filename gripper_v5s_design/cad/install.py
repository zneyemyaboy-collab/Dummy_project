"""Install a new copy of each assembly in the source arm STEP without altering the source."""
from camera import *
from survey import read,stem as names
from into_arm import load_xcaf, TDF_LabelSequence,walk,TopLoc_Location,export_into_dummy
from fit_arm import gap_between
from OCP.BRepBndLib import BRepBndLib
from OCP.Bnd import Bnd_Box
import gc
def physicalcheck():
 data=names();assert len(data)==180
 result={}
 # compare to original 180 components in the EXACT saved robot pose
 done={}
 @lru_cache(14)
 def existing(i):return read(i)
 for k in 'AB':
  for a in [ANGLE[k],40.,54.]:
   key=k+'_'+str(a)
   add=setup(k,33,a) if a==ANGLE[k] else kit(k,a)
   h=[];ct=0
   boxes={n:bounds(s) for n,(s,c) in add.items()}
   for i,(desc,box0) in data.items():
    if box0[5]<-45:continue
    for n,b in boxes.items():
     if gap_between(box0,b)>=-.0001:continue
     src=(i,n,a if n in carrier() else (k if n.startswith('K') else -1))
     if src not in done:
      v=overlap(add[n][0],existing(i))
      done[src]=round(v,6)
      print(k,a,i,n,done[src],flush=True)
     if done[src]>.001:h.append([i,n,done[src]])
     ct+=1
   result[key]={'original':len(data),'checked_contacts':ct,'intersections':h}
   write('arm-clearance.json',result)
 assert not any(v['intersections'] for v in result.values())
def install(k):
 p=setup(k)
 arm=OUT/k/f'Dummy-V2-{k}-K230.step'
 export_into_dummy(p,str(arm),tf())
 print('wrote',arm,flush=True)
 del p;gc.collect()
 doc,tool=load_xcaf(str(arm));roots=TDF_LabelSequence();tool.GetFreeShapes(roots)
 ls=[]
 for i in range(roots.Length()):walk(tool,roots.Value(i+1),TopLoc_Location(),[],0,ls)
 oldc=newc=0;exact=[]
 for names0,d,s,leaf in ls:
  if not leaf:continue
  if 'GV5S (Mini8' in '/'.join(names0):
   newc+=1
   if 'K-REF-Optic' in names0[-1] or 'Pad-R' in names0[-1] or 'Pilot56' in names0[-1]:
    sh=old.xform(cq.Shape.cast(s),old.invert(tf()))
    exact.append([names0[-1],qround(sh.Center().toTuple())])
  else:oldc+=1
 out={'name':arm.name,'original':oldc,'addon':newc,'roots':roots.Length(),'readback_landmarks':exact,'local_to_assembly':tf()}
 print('read',k,oldc,newc,exact,flush=True);write('arm_'+k+'.json',out)
 assert oldc==180 and newc==len(setup(k)) and len(exact)>=3
if __name__=='__main__':
 for item in (sys.argv[1:] or ['check','A','B']):
  if item=='check':physicalcheck()
  else:install(item)
