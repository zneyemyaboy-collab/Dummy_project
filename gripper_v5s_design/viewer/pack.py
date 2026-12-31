"""Self-contained full 3D and smaller phone turntable. No separate server, packages or USB."""
from pathlib import Path
from PIL import Image
import io,base64,json,sys
v=Path(__file__).resolve().parent;r=v.parent;out=r/'output';work=r/'work'
def text(f):return f.read_text(encoding='utf8')
def enc(f):return base64.b64encode(f.read_bytes()).decode()
def jpg(f):
 im=Image.open(f);im.thumbnail((1640,1210));o=io.BytesIO();im.convert('RGB').save(o,'JPEG',quality=91,optimize=True);return base64.b64encode(o.getvalue()).decode()
def run(phone=False):
 data={'mesh':{},'photos':{},'fov':jpg(out/'K230-镜头视角.png')}
 if not phone:
  for k in ['arm','A','B','KA','KB','mount','mountA']:
   f=work/f'mesh{k}.json.gz'
   if f.exists():data['mesh'][k]=enc(f)
 for k in 'AB':
  for i in range(2):
   photos=sorted((work/'phone-current').glob(f'{k}{i}-*.jpg'))
   if len(photos)==24:
    pics=[enc(q) for q in photos]
   else:pics=[jpg(out/'views'/('Dummy-'+k+('-cam'if i else '-bare')+'.png'))]
   data['photos'][k+str(i)]=pics
 template=text(v/'index.in.html').replace('@THREE@',enc(v/'three.module.min.js') if not phone else '').replace('@DATA@',json.dumps(data,separators=(',',':'))).replace('@LICENSE@',text(v/'LICENSE'))
 if phone:template=template.replace('夹爪装配台','整机环视')
 dest=out/('Dummy-V2-手机环视.html' if phone else 'Dummy-V2-3D.html')
 dest.write_text(template,encoding='utf8')
 print(dest.name,dest.stat().st_size,list(data['mesh']),{k:len(v)for k,v in data['photos'].items()})
if __name__=='__main__':
 run();run(True)
