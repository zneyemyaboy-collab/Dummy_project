from build import *
from OCP.BRepCheck import BRepCheck_Analyzer
def compare(n,s):
 path=str(ROOT/'work'/(n+'.step'))
 s.exportStep(path)
 t=cq.importers.importStep(path).val()
 print(n,'v',s.Volume(),t.Volume(),'delta',t.Volume()-s.Volume(),'valid',t.isValid(),'solids',len(t.Solids()),'badfaces',[(i,bounds(f)) for i,f in enumerate(t.Faces()) if not f.isValid()][:8],flush=True)
 if not t.isValid():
  ck=BRepCheck_Analyzer(t.wrapped)
  for face in t.Faces():
   if not ck.IsValid(face.wrapped):print('bad',bounds(face),list(ck.Result(face.wrapped).Status())[:6])
for n,(s,_) in sorted(partmap().items()):compare(n,s)
views()
