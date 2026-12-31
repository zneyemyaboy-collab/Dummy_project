"""Generate metric viewer triangles in mm, neutral pose at 33 mm aperture."""
from build import *
import base64, gzip, tempfile
def main():
 m,_,_=actual()
 p=grip(33,m);data=[]
 for n,(s,color) in p.items():
  kind='fixed'
  if n.startswith(('06','HW-Disc','OPT-Cap','OPT-Magnet','REF-25T','HW-Roller','REF-Roll','REF-Wash')):kind='rotor'
  if n.startswith(('07','08','REF-Block','HW-Slider')): kind='left' if n.endswith('-L') or 'SliderL' in n else 'right'
  # Virtual exploded arrangement, not a disassembly sequence
  stacks=[(('01','HW-J6'),-43),(('REF-Mini8',),-26),(('02','HW-Mount'),-14),
          (('03','HW-Rear'),-1),(('REF-Servo','HW-Servo'),14),(('04','HW-Tray'),30),
          (('05','OPT-PCB','OPT-AS','HW-Bridge'),67),(('REF-Rail','HW-Rail','REF-Block'),81)]
  z=45 if kind=='rotor' else 100
  for names,v in stacks:
   if n.startswith(names):z=v;break
  # Hide internal ball train in the preview only
  if n=='REF-Mini8-50':
   s=cq.Compound.makeCompound([i for i in s.Solids() if i.BoundingBox().zmax> -2 or i.BoundingBox().zmin < -28.3])
  verts,faces=s.tessellate(.06,.23)
  a=np.array([v.toTuple() for v in verts])[np.array(faces)]
  b=np.rint(a*100).astype('<i2').tobytes()
  data.append(dict(n=n,k=kind,col=[round(255*v) for v in color],z=z,b=base64.b64encode(b).decode()))
 d=base64.b64encode(gzip.compress(json.dumps(data,separators=(',',':')).encode(),mtime=0)).decode()
 cache=ROOT/'viewer_assets'
 cache.mkdir(exist_ok=True);(cache/'model.b64').write_text(d)
 print(len(data),len(d))
if __name__=='__main__':main()
