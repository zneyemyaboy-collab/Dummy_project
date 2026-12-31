"""Parametric motion trees + import/export of lossless snapshots."""
from interface import *
import servo as A
import step28 as B
import base64,gzip
MODELS={'A':A,'B':B}
for d in ['A','B','views','common','fit','docs','electronics','firmware','calibration']:
 (OUT/d).mkdir(exist_ok=True,parents=True)
for d in ('A','B'):
 for q in ['parts','stl']:(OUT/d/q).mkdir(exist_ok=True)
def subdir(k):return ROOT/'work'/('cad'+k)
def move(k,g,n):
 a=MODELS[k]
 group=a.motion(n)
 x0,z0,d0=a.state(33.)
 x,z,d=a.state(g)
 t=-1 if group.endswith('-L') else 1
 tx=ty=tz=dx=dy=dz=0
 if group.startswith('gear'):tx,dz,dy=t*A.R,A.Z,t*(d-d0)
 if group.startswith('rod'):tx,dz,dy=t*A.RA,A.ZA,t*(d-d0)
 if group=='pinion':dx=d-d0
 if group.startswith('jaw'):return (0.,0.,0.,0.,t*(x-x0),z-z0)
 return tx,dz,dy,dx,0.,0.
def moved(k,g,n,s):
 x,z,a,w,u,v=move(k,g,n)
 if a:return swing(s,x,z,a)
 if w:return turn(s,w,0,B.Y)
 if u or v:return shift(s,u,0,v)
 return s
def model(k,g=33,wrist=True):
 return {n:(moved(k,g,n,s),c) for n,(s,c) in load(k).items() if wrist or not is_base(n)}
@lru_cache(None)
def load(k):
 p=subdir(k)
 m=json.loads((p/'list.json').read_text('utf8'))
 return {n:(old.load_brep(str(p/(n+'.brep'))),tuple(v['color'])) for n,v in m.items()}
def is_base(n):
 return n.startswith(('00-','REF-Mini8','HW-J6'))
def material(n):
 if n.startswith(('HW','JR','B05','REF-Rail','REF-MGN')):return 'bright'
 if n.startswith(('A13','A04','B03','B10')):return 'poly'
 if n.startswith(('A14','B11')):return 'grip'
 return 'metal'
def mesh(k,p,fineness=.18,den=100):
 data=[]
 for n,(s,col) in p.items():
  pts,tri=s.tessellate(.03,fineness)
  a=np.array([v.toTuple() for v in pts])
  assert np.abs(a).max()*den<=32765,n
  v=np.rint(a*den).astype('<i2')
  idx=np.array(tri,dtype='<u2' if len(a)<65536 else '<u4')
  q={'n':n,'g':MODELS[k].motion(n) if k in MODELS else 'base','c':[round(v*255) for v in col],
     'm':material(n),'den':den,'v':base64.b64encode(v.tobytes()).decode(),
     'i':base64.b64encode(idx.tobytes()).decode(),'wide':bool(len(a)>=65536)}
  data.append(q)
 (ROOT/'work'/('mesh'+k+'.json.gz')).write_bytes(gzip.compress(json.dumps(data,separators=(',',':')).encode(),compresslevel=5,mtime=0))
 print('mesh',k,len(data),flush=True)
def cache(k):
 f=MODELS[k]
 p=f.items(33)
 dest=subdir(k);dest.mkdir(parents=True,exist_ok=True)
 m={}
 for n,(s,c) in p.items():
  assert s.isValid() and len(s.Solids())==(32 if n=='REF-Mini8-50' else 1),n
  m[n]={'color':c,'bounds':bounds(s),'group':f.motion(n),'mm3':s.Volume(),'center':s.Center().toTuple()}
  s.exportBrep(str(dest/(n+'.brep')))
 (dest/'list.json').write_text(json.dumps(m,indent=2),encoding='utf-8')
 print('compiled',k,len(p),flush=True)
 mesh(k,p)
def default():
 for k in (sys.argv[1:] or ['A','B']):
  cache(k)
if __name__=='__main__':default()
