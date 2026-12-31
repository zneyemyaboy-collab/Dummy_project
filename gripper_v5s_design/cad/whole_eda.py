"""Add J5 controller in its own assembly, preserve the source STEP. Only four hardware swaps."""
from tray import *
from camera import setup
from into_arm import export_into_dummy,load_xcaf,TDF_LabelSequence,walk,TopLoc_Location
import sys,gc
def combine(k):
 p=setup(k);dest=OUT/k/f'Dummy-V2-{k}-K230.step'
 # Staged copy must pass readback before it is published.
 temp=ROOT/'work'/('checkBoard'+k+'.step')
 new=posed(k)
 export_into_dummy(p,str(temp),tf(),new)
 print('Read back',k,len(p),len(new),flush=True)
 doc,tool=load_xcaf(str(temp));roots=TDF_LabelSequence();tool.GetFreeShapes(roots)
 ls=[]
 for i in range(roots.Length()):walk(tool,roots.Value(i+1),TopLoc_Location(),[],0,ls)
 counts={'arm':0,'tool':0,'device':0};anchors={}
 for labels,dep,t,leaf in ls:
  if not leaf:continue
  name='/'.join(labels)
  category='device' if 'S62 (' in name else 'tool' if 'GV5S (Mini8' in name else 'arm'
  counts[category]+=1
  if category=='arm':continue
  n=labels[-1].split('<')[0]
  if n.startswith(('K-REF-Optic','S62-PCB','S01-Vented','HS-35','A14-Pad-R','B11-Pad-R')):
   s=old.xform(cq.Shape.cast(t),old.invert(tf()))
   loc=s.Center().toTuple();d=math.dist((p if category=='tool' else new)[n][0].Center().toTuple(),loc)
   assert d<.005,(n,d)
   anchors[n]=qround(loc)
 print(counts,anchors,flush=True)
 assert counts=={'arm':176,'tool':len(p),'device':len(new)} and len(anchors)>=8 and roots.Length()==1
 handonly=ROOT/'work'/('Arm-original-hardware-'+k+'.step')
 if dest.exists()and not handonly.exists():dest.replace(handonly)
 temp.replace(dest)
 write('arm-'+k+'-controller.json',dict(components=counts,anchors=anchors,original_leaves=180,replaced=[131,132,133,134],T_tool_to_assembly=tf(),file=dest.name))
if __name__=='__main__':
 for k in sys.argv[1:] or ['B','A']:
  combine(k);gc.collect()
