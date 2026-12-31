from build import *
from into_arm import load_xcaf, TDF_LabelSequence, walk, TopLoc_Location, export_into_dummy
def report():

 t=tf()
 path=str(OUT/'Dummy-B-GV5-review.step')
 parts=components(33)
 export_into_dummy(parts,path,t)
 print('saved',path)
 doc,tool=load_xcaf(path)
 roots=TDF_LabelSequence()
 tool.GetFreeShapes(roots)
 a=[];walk(tool,roots.Value(1),TopLoc_Location(),[],0,a)
 info={'transform':t,'roots':roots.Length(),'original_leafs':0,'new_leafs':0,'candidate_pairs':0,'contacts':[]}
 orig=[];add=[];sc={}
 for names,dep,occ,leaf in a:
  if not leaf:continue
  shape=cq.Shape.cast(occ)
  n='/'.join(names[1:])
  if 'GV5 (Review' in n:
   info['new_leafs']+=1;add.append((n,shape,shape.BoundingBox()))
   clr=next((clr for k,(s,clr) in parts.items() if k in n),alloy)
  else:
   info['original_leafs']+=1;orig.append((n,shape,shape.BoundingBox()))
   clr=onyx if 'Dummy-0' in n or '步进' in n else dark if 'Motor' in n else alloy
   if '谐波' in n or '带轮' in n:clr=ruby
  sc[str(len(sc))]=(shape,clr)
 print('Read back',info)
 assert info['new_leafs']==len(parts)
 for i,s,b in orig:
  for j,v,w in add:
   if min(min(getattr(b,k+'max'),getattr(w,k+'max'))-max(getattr(b,k+'min'),getattr(w,k+'min')) for k in 'xyz')<=.001:continue
   info['candidate_pairs']+=1
   vol=overlap(s,v)
   print(i[-42:],j[-35:],round(vol,6),flush=True)
   if vol>.001:info['contacts'].append([i,j,vol])
 (ROOT/'reports'/'integration.json').write_text(json.dumps(info,indent=2,ensure_ascii=False),encoding='utf8')
 print('integration complete')
 assert not info['contacts'],info['contacts']
 view(sc,'arm.png',(1.1,-.85,.5),(0,0,1),size=(1240,975),zoom=1.24)
 print('arm render complete')
if __name__=='__main__':report()
