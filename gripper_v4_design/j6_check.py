"""Registration at measured axes, supplemented by mating part BREP checks."""
from hardware import *
if __name__=='__main__':
 m,mot,h=actual()
 print('Aligned surfaces mm',bounds(m),bounds(mot),bounds(h))
 joints={'Mini8':m,'J6_body':shift(h,0,0,-SPACER),'J6_motor':shift(mot,0,0,-SPACER),
         'IndexSpacer':spacer(),'Plate':flange(),**{k:v[0] for k,v in j6hardware().items()}}
 joints.update({k:v[0] for k,v in hardware(33).items() if k.startswith('HW-Mount')})
 res={}
 for i,j in combinations(joints,2):
  if i.startswith('J6_') and j.startswith('J6_'):continue
  if i!= 'Mini8' and not (i.startswith('J6_') or 'Index' in i or 'Plate' in i):continue
  vol=overlap(joints[i],joints[j])
  print(i,j,vol,flush=True)
  res[i+' to '+j]=round(vol,7)
 (OUT/'J6_boolean.json').write_text(json.dumps(res,indent=2))
 print('Largest intersection',max(res.values()))
