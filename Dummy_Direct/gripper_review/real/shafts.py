from pathlib import Path
import sys
root=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(root/'gripper_v3_design/tools'))
import step_probe as p
for name,file,needle in [('Original',next((root/'稚晖君版本').glob('*/4.Model/Dummy v164.step')),'PK513PA-H50S v1'),('V2',next(root.glob('1.Dummy*/*/4.Model/Dummy V2*/*v2装配体.step')),'35-20')]:
 doc,tool=p.load_xcaf(str(file))
 roots=p.TDF_LabelSequence()
 tool.GetFreeShapes(roots)
 items=[]
 for i in range(1,roots.Length()+1):p.walk(tool,roots.Value(i),p.TopLoc_Location(),[],0,items)
 out=[]
 for path,depth,shape,leaf in items:
  if not leaf or needle not in '/'.join(path):continue
  out.append('/'.join(path))
  for c in p.cylinders(shape,1.3,4.1):
   if abs(c['v'][0]-c['v'][1])>=4:
    out.append('D %.3f length %.3f sweep %.1f center %s axis %s'%(2*c['r'],abs(c['v'][0]-c['v'][1]),c['sweep'],[round(x,3) for x in c['p']],[round(x,3) for x in c['d']]))
 t='\n'.join(out)
 Path(__file__).with_name(name+'-shaft.txt').write_text(t,encoding='utf8')
 print(name,t[:750],flush=True)
