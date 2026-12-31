"""Recover unrolled arm components in the Mini8 output frame for interference tests."""
from interface import *
from into_arm import load_xcaf,TDF_LabelSequence,walk,TopLoc_Location
cache=ROOT/'work/arm'
def index():
 d,tool=load_xcaf(old.DUMMY_STEP)
 roots=TDF_LabelSequence()
 tool.GetFreeShapes(roots);lst=[]
 for i in range(roots.Length()):walk(tool,roots.Value(i+1),TopLoc_Location(),[],0,lst)
 names={}
 inv=old.invert(tf())
 cache.mkdir(parents=True,exist_ok=True)
 for n,dep,shape,leaf in lst:
  if not leaf:continue
  k=f'{len(names):03d}'
  s=old.xform(cq.Shape.cast(shape),inv)
  b=bounds(s)
  names[k]=['/'.join(n[1:]),b]
  s.exportBrep(str(cache/(k+'.brep')))
  if b[4]<-30 and b[5]>-200 and (b[1]-b[0]>8 or b[3]-b[2]>8 or b[5]-b[4]>8):print(k,n[-1][:32],b,flush=True)
 assert len(names)==180
 (cache/'leaves.json').write_text(json.dumps(names,indent=1,ensure_ascii=False),encoding='utf8')
 return names
def stem():
 return json.loads((cache/'leaves.json').read_text('utf8')) if (cache/'leaves.json').exists() else index()
def read(k):return old.load_brep(str(cache/(str(k).zfill(3)+'.brep')))
def preview():
 import render
 d=stem()
 p=[]
 for k,(n,b) in d.items():
  if not ('J5:' in n or 'J6:' in n):continue
  c=graphite if 'Dummy-00' in n else silver if '电机' in n else scarlet if '谐波' in n else iron
  p.append((read(k),c))
 render.render(p,str(ROOT/'work'/'j5.png'),views=['+x','-x','-y','iso'],size=(390,560),zoom=1.09,edges=False)
if __name__=='__main__':preview()
