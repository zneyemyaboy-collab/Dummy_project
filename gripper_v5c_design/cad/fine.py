"""Rebuild the B10/B11 pair only and republish validated mates."""
from build_can import *
from publish import unique
import render
def previewcheck():
 d=subdir("B");m=json.loads((d/'list.json').read_text('utf8'))
 for n,f in [('B10-Blade',B.blade()),('B11-Pad',B.pad())]:
  print(n,bounds(f),f.isValid(),len(f.Solids()),f.Volume(),flush=True)
  assert f.isValid() and len(f.Solids())==1
  for suffix in ('-R','-L'):
   v=shift(f,16.5)
   if suffix=='-L':v=rot(v)
   key=n+suffix;v.exportBrep(str(d/(key+'.brep')))
   m[key].update(bounds=bounds(v),mm3=v.Volume(),center=v.Center().toTuple())
 (d/'list.json').write_text(json.dumps(m,indent=1),encoding='utf8')
 load.cache_clear()
 cases={}
 for g in (0.,1.,3.,8.,33.,66.):
  p=model('B',g,False)
  changes=lambda n:n.startswith(('B10-','B11-'))
  h,c=collisions(p,lambda i,j:(changes(i)or changes(j))and (g==33. or B.motion(i)!=B.motion(j)))
  cases[str(g)]={'candidates':c,'overlap':h}
  print(g,h,c,flush=True)
  assert not h
 write('fine-motion.json',cases)
 p=model('B',33)
 r=json.loads((ROOT/'reports/partsB.json').read_text('utf8'))
 for n,s in unique('B'):
  if not n.startswith(('B10','B11')):continue
  b=s.BoundingBox();s=shift(s,-b.xmin,-b.ymin,-b.zmin)
  t=r[n]=stepcheck(s,OUT/'B'/'parts'/(n+'.step'));t['mesh']=stl(s,OUT/'B'/'stl'/(n+'.stl'))
  print(n,t,flush=True)
  assert not t['mesh']['bad_directed_edges']and t['step_readback']
 write('partsB.json',r)
 mesh('B',p)
 a={n:v for n,v in p.items() if n.startswith(('B10','B11','B09','HW-Blade','IN-Blade','HW-Saddle'))}
 render.render(list(a.values()),str(ROOT/'work/Fine1.png'),views=['-y','iso','+x'],size=(500,510),zoom=1.14,edges=False)
 return p
if __name__=='__main__':
 previewcheck()
 rep=json.loads((ROOT/'reports/kit.json').read_text('utf8'))
 rep['hand']=assembly(setup('B'),OUT/'B'/'GV5C-B-K230.step','GV5C-Fine-B-44deg')
 write('kit.json',rep)
 publish('B')
 install('B')
