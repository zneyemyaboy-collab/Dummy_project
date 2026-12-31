from pathlib import Path
import io,json,base64,gzip
from PIL import Image
v=Path(__file__).resolve().parent;r=v.parent;out=r/'output';w=r/'work'
def enc(f):return base64.b64encode(f.read_bytes()).decode()
def jpg(f):
 a=Image.open(f).convert('RGB');a.thumbnail((1900,1350));b=io.BytesIO();a.save(b,'JPEG',quality=92);return base64.b64encode(b.getvalue()).decode()
def pack(lite=False):
 data=dict(mesh={},photos={},tips=jpg(out/'B-CAN-细指对比.png'),wire=jpg(out/'B-CAN-线束.png'),picture=jpg(out/'B-CAN-整机.png'))
 for g in (0,33,66):data['cam'+str(g)]=jpg(out/'views'/f'cam{g}.png')
 if not lite:
  for k in ('arm','B','KB','Pair'):data['mesh'][k]=enc(w/('mesh'+k+'.json.gz'))
 for k in '012':
  q=sorted((w/'fine-ring').glob(k+'-*.jpg'));assert len(q)==24,len(q)
  data['photos'][k]=[enc(f) for f in q]
 h=(v/'index.in.html').read_text('utf8').replace('@THREE@','' if lite else enc(v/'three.module.min.js')).replace('@DATA@',json.dumps(data,separators=(',',':'))).replace('@LICENSE@',(v/'LICENSE').read_text('utf8'))
 f=out/('B-CAN-手机环视.html'if lite else 'B-CAN-整机3D.html')
 f.write_text(h,encoding='utf8');print(f.name,f.stat().st_size,flush=True)
if __name__=='__main__':pack();pack(True)
