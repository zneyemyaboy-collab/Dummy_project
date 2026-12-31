"""Produce neutral STEP parts, trial STL meshes, mass estimates and assembly views."""
from hardware import *
from look import view
import csv, struct, collections, hashlib
PRINTS=('03','04','05','07','08')
def grams(n,s,fill=.70):
 if n.startswith(PRINTS[:-1]):return s.Volume()*.00127*fill
 if n.startswith('08'):return s.Volume()*.0012
 if n.startswith('REF-Servo'):return 55.
 if n.startswith('REF-Block'):return 10.
 if n.startswith('REF-Rail'):return 26.4
 if n.startswith(('REF-Roll','REF-Wash')):return s.Volume()*.00785
 return s.Volume()*.0027
def mass_report(parts):
 mt={n:round(grams(n,s),3) for n,(s,c) in parts.items()}
 # Fasteners/heatsets/harness allowances (kept separate)
 mt.update({'fasteners_inserts':20.,'cable':7.})
 def calc(fill):
  w=0.;cg=np.zeros(3)
  for n,(s,c) in parts.items():
   if n.startswith('01'):continue
   q=grams(n,s,fill)
   w+=q;cg+=q*np.array(s.Center().toTuple())
  cg+=np.array([0,0,44])*20+np.array([0,0,32])*7
  w+=27
  return {'mass_g':round(w,3),'com':list(np.round(cg/w,3)),'moment_about_J5_Nm':round((w*(90+SPACER)+cg[2])*9.80665e-6,4),
   'worst_gravity_torsion_J6_Nm':round(np.linalg.norm(cg[:2])*9.80665e-6,5)}
 d={'grams':mt,'gripper_only':{str(f):calc(f) for f in [.55,.7,1.]},
    'jaw_tcp_mm':90+SPACER+115,'tip_mm':90+SPACER+137.2}
 (OUT/'mass.json').write_text(json.dumps(d,indent=2))
 print(json.dumps(d),flush=True)
def meshcheck(path):
 data=path.read_bytes()
 n=struct.unpack_from('<I',data,80)[0];assert len(data)==84+n*50
 edge=collections.Counter();v=0.
 for i in range(n):
  t=struct.unpack_from('<12f',data,84+i*50)
  a,b,c=t[3:6],t[6:9],t[9:12]
  for k,j in ((a,b),(b,c),(c,a)):edge[(k,j)]+=1
  v+=(a[0]*(b[1]*c[2]-b[2]*c[1])+a[1]*(b[2]*c[0]-b[0]*c[2])+a[2]*(b[0]*c[1]-b[1]*c[0]))/6
 non=sum(q!=1 or edge[(j,k)]!=1 or k==j for (k,j),q in edge.items())
 print(path.name,n,non,round(v,2))
 return [n,non,round(v,3)]
def built():
 folder=OUT/'parts';folder.mkdir(exist_ok=True)
 stl=OUT/'trial-stl';stl.mkdir(exist_ok=True)
 model=items(33)
 mass_report(model)
 report={}
 for n,(s,_) in model.items():
  if n.startswith('REF') or n.endswith('-L'):continue
  assert s.isValid() and len(s.Solids())==1,n
  name=n.replace('-R','') if n.endswith('-R') else n
  path=folder/(name+'.step')
  s.exportStep(str(path))
  t=cq.importers.importStep(str(path)).val()
  assert t.isValid() and abs(t.Volume()-s.Volume())<.01,n
  r={'bounds':bounds(s),'mm3':round(s.Volume(),3),'valid_STEP':True}
  if n.startswith(PRINTS):
   f=stl/(name+'.stl')
   q=s
   if n.startswith('08'): q=s.rotate((0,0,0),(0,1,0),90)
   if n.startswith('07'): q=s.rotate((0,0,0),(0,1,0),90)
   b=q.BoundingBox()
   q=shift(q,-b.xmin,-b.ymin,-b.zmin)
   q.exportStl(str(f),tolerance=.02,angularTolerance=.12,relative=False)
   r['triangles_badDirectedEdges_volume']=meshcheck(f)
  report[name]=r
 (OUT/'parts.json').write_text(json.dumps(report,indent=2))
 print('Parts complete',flush=True)

def grip(g,m,feedback=True):
 p={**items(g),**hardware(g),**j6hardware(),'REF-Mini8-50':(m,alloy)}
 if feedback:p.update(extras())
 return p
def module():
 m,_,_=actual()
 p=grip(25,m)
 export(p,OUT/'GV4S-module-25.step')
 print('STEP module exported')
 v={n:w for n,w in grip(44,m).items() if n!='REF-Mini8-50'}
 v['REF-Mini8-50']=(m,alloy)
 view(v,'GV4S.png',(.97,-1.6,.88),size=(1120,1050),zoom=1.18)
 opened={k:w for k,w in grip(25,m).items() if not k.startswith(('04','05','REF-Rail','REF-Block','HW-Tray','HW-Bridge','HW-Rail','HW-Slider','OPT','07','08'))}
 view(opened,'drive.png',(.95,-1.1,1.55),size=(920,850),zoom=1.15)
 exploded={}
 for n,(s,c) in grip(44,m).items():
  if n.startswith(('HW-','OPT-')):continue
  z= -22 if n.startswith('01') else -10 if n=='REF-Mini8-50' else 6 if n.startswith('02') else 20 if n.startswith('03') else 30 if n.startswith('REF-Servo') else 44 if n.startswith('04') else 62 if n.startswith(('06','REF-Roller','REF-Washer','REF-25')) else 87 if n.startswith('05') else 100 if n.startswith(('REF-Rail','REF-Block')) else 124
  exploded[n]=(shift(s,0,0,z),c)
 view(exploded,'exploded.png',(1.2,-1.75,1),size=(1020,1420),zoom=1.09)
 p={k:v for k,v in grip(25,m).items() if k.startswith(('06','07','08','REF-Roller','REF-Washer','HW-Rollers','REF-25T'))}
 view(p,'linkage.png',(.06,-.25,-1),(0,1,0),size=(980,740),zoom=1.12)
 print('renders done')
if __name__=='__main__':built();module()
