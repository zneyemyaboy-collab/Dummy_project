"""Create one local, offline 3D viewer with the original licensed Three.js runtime."""
from pathlib import Path
from PIL import Image
import json,base64,io
r=Path(__file__).resolve().parent;w=r.parent/'work/standard_shaft';o=r/'output'
v=r.parent/'viewer';s=(v/'index.in.html').read_text('utf8')
def block(b,e):return s[s.index(b):s.index(e,s.index(b))]
def b64(path):return base64.b64encode(path.read_bytes()).decode()
def encoded(path):
 a=Image.open(path).convert('RGB');a.thumbnail((1360,1120));m=io.BytesIO();a.save(m,'JPEG',quality=92);return base64.b64encode(m.getvalue()).decode()
engine=block("function unpack(s)","function label()")+block("const getDir=","function setPose(s)")+block("function zoom(f)","window.addEventListener('keydown'")+block("async function decode(k)","run().catch")
i=engine.index('  const dir=');j=engine.index('\n',i)
engine=engine[:i]+"  const dir=mode==='all'?V(-1,-.7,.41):mode==='hand'?V(.75,-1.64,.72):mode==='top'?V(0,-.065,1.):mode==='layers'?V(.7,-1.5,1.13):V(.54,-1,1.12)"+engine[j:]
engine=engine.replace("obj.userData.component=k","obj.userData.component=k;obj.userData.home=mat.color.clone()")
engine=engine.replace("store.mesh[k]=null","store.mesh[k]=null").replace("['arm','B','Pair','KB']","['arm','B','KB']")
engine=engine.replace(' label()',' labels()').replace("$('#busy').hidden=true","$('#msg').hidden=true")
meta=dict(mesh={k:b64(w/f'mesh{k}.json.gz') for k in ['B','KB','arm']},img={p.stem:encoded(p)for p in (o/'views').glob('*.png')})
q=(r/'stock.in.html').read_text('utf8').replace('@ENGINE@',engine).replace('@THREE@',b64(v/'three.module.min.js')).replace('@LICENSE@',(v/'LICENSE').read_text('utf8')).replace('@DATA@',json.dumps(meta,separators=(',',':')))
dest=o/'B-标准轴双导轨-3D.html'
dest.write_text(q,'utf8')
print(dest.name,dest.stat().st_size)
