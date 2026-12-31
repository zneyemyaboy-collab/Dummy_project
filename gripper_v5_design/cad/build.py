"""Create exchange CAD, mass ledger and assembly renders. Run from gripper_v5_design."""
from gv5 import *
from sweep import group
import struct,collections,csv,base64,gzip,os,io
import render,into_arm
from PIL import Image
V=OUT/'views'
def write(name,r):
 (ROOT/'reports'/name).write_text(json.dumps(r,indent=2,ensure_ascii=False),encoding='utf8')
def view(p,out,eye=(.9,-1.75,.84),up=(0,0,1),size=(1240,1160),zoom=1.17,edges=True):
 render.render([(s,col) for s,col in p.values()],str(V/out),views=['g'],size=size,bg=(.976,.982,.986),zoom=zoom,edges=edges,custom_views={'g':(eye,up)})
 assert (V/out).is_file()
def fit():
 plate=box(-40.3,19.7,-13.8,13.8,0,2.5,1.5)
 plate=cut(plate,box(SERVO_X-20.65,SERVO_X+20.65,-10.15,10.15,-.1,3,.7),
           *insert_holes(servo_pts(),1.7,-1,4))
 for sign in (-1,1):
  plate=cut(plate,cyl(.72,-1,4,0,13.8*sign),cyl(.72,-1,4,SERVO_X+sign*30,0))
 slots=box(-24,24,-14,14,0,5.4,2)
 heat=box(-24,24,-8,8,0,7.5,2)
 for i,w in enumerate([8.10,8.25,8.40]):
  x=(i-1)*14
  slots=cut(slots,slot(x,1.5,-1,w,w+9.85,7))
  heat=cut(heat,cyl((3.10+.1*i)/2,1.5,8,x,-.7),cyl((4.00+.1*i)/2,1.5,8,x,4.45))
  for j in range(i+1):
   slots=cut(slots,cyl(.8,-1,6,x+3*(j-.5*i),-10.5))
   heat=cut(heat,cyl(.8,-1,8,x+3*(j-.5*i),-5.2))
 # Removable trial collar, open bore. Flat witness window and cross-hole. No screw.
 gauge=cut(cyl(11,0,11),cyl(2.65,-1,12),box(-.5,.5,0,12,-1,12),axis_x(1.65,0,12,0,5.3))
 return {'TEST-A-servo-ears':plate,'TEST-B-roller-fit':slots,'TEST-C-inserts':heat,'TEST-D-unpowered-hub':gauge}
def meshcheck(path):
 data=path.read_bytes()
 n=struct.unpack_from('<I',data,80)[0];assert len(data)==84+n*50
 edge=collections.Counter();v=0.;deg=0
 for i in range(n):
  t=struct.unpack_from('<12f',data,84+i*50)
  a,b,c=t[3:6],t[6:9],t[9:12]
  for k,j in ((a,b),(b,c),(c,a)):edge[(k,j)]+=1
  v+=(a[0]*(b[1]*c[2]-b[2]*c[1])+a[1]*(b[2]*c[0]-b[0]*c[2])+a[2]*(b[0]*c[1]-b[1]*c[0]))/6
 non=sum(q!=1 or edge[(j,k)]!=1 or k==j for (k,j),q in edge.items())
 return {'triangles':n,'bad_directed_edges':non,'mm3':round(v,4)}
def stl(s,path):
 bb=s.BoundingBox()
 s=shift(s,-bb.xmin,-bb.ymin,-bb.zmin)
 s.exportStl(str(path),tolerance=.015,angularTolerance=.12,relative=False)
 return meshcheck(path)
def parts():
 rows={}
 for n,(s,_) in sorted(partmap().items()):
  assert s.isValid() and len(s.Solids())==1,n
  f=OUT/'parts'/(n+'.step')
  s.exportStep(str(f))
  a=cq.importers.importStep(str(f)).val()
  assert a.isValid() and len(a.Solids())==1 and abs(a.Volume()-s.Volume())<max(.005,1e-5*s.Volume()),n
  r=rows[n]=dict(bounds=bounds(s),mm3=round(s.Volume(),3),step_readback=True,delta_mm3=round(a.Volume()-s.Volume(),7))
  if n[:2] in ('02','03','04','07','08','09','10'):
   if n[:2]=='10':s=s.rotate((0,0,0),(0,1,0),90)
   if n[:2] in ('08','09'):s=s.rotate((0,0,0),(1,0,0),90)
   r['mesh']=stl(s,OUT/'stl'/(n+'.stl'))
  print(n,r,flush=True)
 tests=fit()
 for n,s in tests.items():
  assert s.isValid()
  rows[n]={'mm3':round(s.Volume(),3),'mesh':stl(s,OUT/'fit'/(n+'.stl'))}
 write('parts.json',rows)
 view({n:(shift(s,0,i*34),ruby if i%2==0 else dark) for i,(n,s) in enumerate(tests.items())},'fit.png',(.55,-.65,1.7),(0,1,0),(870,960),1.05)
 assert all(k.get('mesh',{}).get('bad_directed_edges',0)==0 for k in rows.values())
def mass():
 p=components(33);weights={}
 def add(n,m,xyz):weights[n]=[round(m,4),*[round(k,3) for k in xyz]]
 prints=('02','03','04','07','08','09')
 for n,(s,c) in p.items():
  q=s.Volume()/1000
  if n.startswith('REF-Servo'):g=55.
  elif n=='REF-Rail':g=26.4
  elif n.startswith('REF-Block'):g=10.
  elif n.startswith('REF-Magnet'):g=q*7.5
  elif n.startswith('REF-Disc'):g=q*2.70
  elif n.startswith('REF-'):g=q*7.8
  elif n.startswith('HW-'):g=q*7.85
  elif n.startswith('10-'):g=q*1.20
  elif n.startswith(prints):g=q*1.27*.7
  elif n.startswith('PCB'):g=q*1.9
  elif n.startswith('EC-'):continue
  else:g=q*2.7
  add(n,g,s.Center().toTuple())
 add('EC-buck',4,p['EC-A-U3'][0].Center().toTuple())
 add('EC-remainder-and-solder',7.0,(3,-22,21))
 add('insert-allowance',6,(0,0,56))
 add('wiring-allowance',9,(14,-17,32))
 # volume of minor cores underestimates heads and threads, but nominal envelopes omit bores.
 def estimate(fill):
  w=0;cg=np.zeros(3)
  for n,(m,x,y,z) in weights.items():
   if n.startswith(prints):m*=fill/.7
   w+=m;cg+=m*np.array([x,y,z])
  return {'grams':round(w,1),'cg_flange_mm':list(np.round(cg/w,2)),
   'horizontal_J5_Nm':round((w*(62.5+MOUNT)+cg[2])*9.80665e-6,4),
   'peak_static_J6_Nm':round(np.linalg.norm(cg[:2])*9.80665e-6,5)}
 r={'estimates':{str(x):estimate(x) for x in (.55,.70,1.0)},'inventory_mass_and_com':weights,
    'wrist_to_pad':62.5+MOUNT+Z_TCP,'wrist_to_tip':62.5+MOUNT+Z_TIP,
    'notes':'Nominal @33mm gap. PETG effective fraction. PCB/cables/insert allowances. Excludes arm-side harness, item, camera and changes to J6.'}
 write('mass.json',r);print('mass',r['estimates'])
def export(p,path):
 asm=cq.Assembly(name='GV5-Direct-J6')
 for n,(s,col) in p.items():asm.add(s,name=n,color=cq.Color(*col))
 asm.export(str(path))
 check=cq.Assembly.load(str(path))
 names={n.split('/')[-1] for s,n,loc,c in check}
 assert names==set(p),(names-set(p),set(p)-names)
 total=sum(s.Volume() for s,c in p.values())
 loaded=sum(s.Volume() for s,n,loc,c in check)
 assert abs(loaded-total)<max(.005,total*1e-5)
 return dict(step=path.name,count=len(names),delta_mm3=round(loaded-total,6))
def module():
 rows=[]
 for a in [33]:
  p=components(a)
  assert all(s.isValid() for s,c in p.values())
  rows.append(export(p,OUT/f'GV5-hand-{a}.step'))
  for k in ('A','B'):
   q={n:x for n,x in p.items() if n=='PCB-'+k or n.startswith('EC-'+k+'-')}
   rows.append(export(q,OUT/'pcb'/k/f'GV5-{k}-envelope.step'))
 write('assemblies.json',rows)
 print('STEP readback',rows,flush=True)
def views():
 p=components(33)
 view(p,'assembly.png',(.85,-1.48,.65),size=(1350,1220),zoom=1.24)
 view({n:x for n,x in p.items() if not n.startswith(('09-','HW-Case'))},'electronics.png',(.34,-1.5,.62),zoom=1.22)
 view({n:x for n,x in p.items() if n.startswith(('PCB-B','EC-B','05','06','REF-Disc','REF-Magnet','REF-Roll','HW-Roller','REF-Washer','HW-Centre','HW-Disc','04-'))},
      'feedback.png',(.37,-1.25,.38),size=(1440,570),zoom=2.1)
 q={n:x for n,x in p.items() if n.startswith(('07','08','05','06','10','REF-Disc','REF-Roll','REF-Washer','HW-Disc','HW-Roll','HW-Tip'))}
 view(q,'transmission.png',(-.01,-.1,-1),(0,1,0),(1000,720),1.21)
 view({n:x for n,x in p.items() if n.startswith(('01','HW-Dflat','HW-Pinch'))},'coupler.png',(.55,-1,-1.13),(0,1,0),(880,725),1.16)
 for g,n in [(0,'closed'),(66,'open')]:
  view(components(g),n+'.png',(0,-1,0),size=(900,900),zoom=1.23)
 q={}
 for n,(s,col) in p.items():
  if n.startswith('HW-'):continue
  dx,dy,dz=exploded(n)
  q[n]=(shift(s,dx,dy,dz),col)
 view(q,'exploded.png',(1.03,-1.36,.84),size=(1300,1650),zoom=1.10)
def exploded(n):
 if n.startswith(('01','HW-Pinch','HW-Dflat')):return (0,0,-36)
 if n.startswith(('02','HW-Rear')):return (0,0,-8)
 if n.startswith(('09','HW-Case')):return (0,-91,-8)
 if n.startswith(('PCB-A','EC-A')):return (0,-47,-8)
 if n.startswith(('REF-Servo','HW-Servo')):return (0,0,14)
 if n.startswith(('03','HW-Tray')):return (0,0,34)
 if n.startswith(('PCB-B','EC-B','HW-Sensor')):return (0,0,85)
 if n.startswith(('04','HW-Rail','REF-Rail','REF-Block')):return (0,0,100)
 if group(n)=='rotor':return (0,0,58 if n.startswith(('05','HW-Disc','REF-Disc','REF-Wash','REF-Roll','HW-Roll')) else 72)
 if n.startswith(('08','10','HW-Tip')):
  sign=1 if n.endswith('-R') else -1
  return (sign*(34 if n.startswith('08') else 18 if n.startswith('10') else 49),0,134)
 return (0,0,118)
def mesh():
 p=components(33);data=[]
 for n,(s,col) in p.items():
  verts,faces=s.tessellate(.04,.18)
  a=np.array([v.toTuple() for v in verts])[np.array(faces)]
  assert np.abs(a).max()<327
  data.append(dict(n=n,g=group(n),e=exploded(n),c=[round(k*255) for k in col],b=base64.b64encode(np.rint(100*a).astype('<i2').tobytes()).decode()))
 (ROOT/'work'/'model.b64').write_text(base64.b64encode(gzip.compress(json.dumps(data,separators=(',',':')).encode(),mtime=0)).decode(),encoding='ascii')
 print('mesh',len(data),flush=True)
if __name__=='__main__':
 for task in sys.argv[1:] or ['parts','mass','module','views','mesh']:
  print('Building',task,flush=True)
  dict(parts=parts,mass=mass,module=module,views=views,mesh=mesh)[task]()
