"""First moment and polar inertia estimates, not measurements or payload ratings."""
from scene import *
import csv
D=ROOT/'reports'
m8='REF-Mini8-50'
# Use dedicated package weights for assemblies. Do not infer magnetic motor mass from a solid bounding box.
def weight(n,t):
 q=t['mm3']*.001
 if n.startswith('REF-XC330-'):return (23,'XC330-T288-T，整机标称') if n.endswith('-00') else (0,'已在舵机总成计算')
 if n.startswith('REF-2830'):return (103.,'28×30 步进电机占位估重')if n.endswith('Core') else (0,'已在电机估重计算')
 if n.startswith('REF-28D'):return (11.,'28D 板及磁铁估重') if n.endswith('PCB') else(0,'已在驱动组件计算')
 if n==m8:return 0,'减速器净重未知，另做敏感性分析'
 if n.startswith('K-REF'):return (50.,'K230 整板情景值，非称重')if n=='K-REF-PCB' else (0,'已在整板估重计算')
 if n.startswith('REF-MGN'):return 8.,'MGN05C 目录值'
 if n.startswith('REF-Rail'):return 16.20,'MGNR05 目录 0.15 kg/m，长 108 mm'
 if n.startswith(('K-Post','K01','A13','B10','A04','A05','B03')):return q*1.03,'PA12 体积估算'
 if n.startswith(('A14','B11')):return q*1.17,'弹性体体积估算'
 if n.startswith('B08'):return q*1.42,'POM 体积估算'
 if n.startswith(('K-BoardScrew','K-Nut','K-Shoulder','K-Tie','K-Washer','B05','HW-','JR-')):return q*7.85,'钢芯包络估算'
 if n.startswith('IN-'):return q*8.45,'黄铜体积估算'
 if n.startswith(('A08','A09')):return q*2.81,'7075 体积估算'
 return q*2.70,'6061 体积估算'
def inertia(m,n,t):
 # Mesh-derived second moment on homogeneous solids. Purchased and stock allowances are equivalent boxes.
 b=t['bounds'];x,y,z=t['center']
 return m*sum((b[j+1]-b[j])**2/12 for j in [0,2])
def balance(k,cam,g=33,M=0,delta=0,c_delta=0,ledger=None):
 a=json.loads((WORK/('cad'+k)/'list.json').read_text())
 if cam:
  for n in json.loads((D/'camera-install.json').read_text())[k]['remove']:del a[n]
  a.update(json.loads((D/('K'+k+'-parts.json')).read_text()))
 w=0.;cg=vec([0.,0.,0.]).astype(float);polar=0.;wg=0.;jg=0.
 def add(n,m,x,y,z,ix,src):
  nonlocal w,cg,polar,wg,jg
  w+=m;cg+=m*np.array([x,y,z])
  if not n.startswith(('00-','HW-J6',m8)):
   wg+=m;jg+=ix+m*(x*x+y*y)
  polar+=ix+m*(x*x+y*y)
  if ledger!=None:ledger.append([n,round(m,4),round(x,3),round(y,3),round(z,3),src])
 for n,t in a.items():
  m,src=weight(n,t)
  center=vec(t['center']);T,b=operate(k,{'n':n,'g':t.get('group','base')},g,ANGLE[k])
  p=T@center+b
  if n=='REF-XC330-00':p=vec([6.90,0.,20.0])
  if n=='REF-2830-Core':m+=delta;p=vec([0.,0.,34.60])
  if n=='REF-28D-PCB':p=vec([0.,0.,11.8])
  if n=='K-REF-PCB':m+=c_delta;p=look(ANGLE[k])[0]+look(ANGLE[k])[1]@vec([-2.,24.,-4.])
  if n==m8:m=M;p=vec([0.,0.,-14.5])
  add(n,m,*p,inertia(m,n,t),src)
 add('lead',5 if k=='A' else 7,0.,-13. if k=="A" else 13.,20.,0.,'旋转端引线余量')
 if cam:add('cam-lead',6.,32.,-44.,-25.,0.,'相机引线余量')
 return dict(post_tare_g=round(wg,1),total_g=round(w,1),cg_mm=[round(float(q)/w,2) for q in cg],
  yaw_static_peak_Nm=round(9.80665e-6*np.linalg.norm(cg[:2]),5),
  j5_horizontal_Nm=round(9.80665e-6*(95.6*w+cg[2]),4),
  j6_rotating_inertia_box_kgm2=round(float(jg)*1e-9,7))
if __name__=='__main__':
 r={}
 for k in 'AB':
  r[k]={}
  for cam in (False,True):
   ledger=[]
   v=r[k]['camera' if cam else 'bare']=balance(k,cam,ledger=ledger)
   print(k,cam,v)
   v['sweep']={str(g):balance(k,cam,g=g) for g in [0,66]}
   v['mass_sensitivity']={str(m):balance(k,cam,M=m) for m in [70,100,130]}
   v['range']=[balance(k,cam,delta=i*18.,c_delta=i*15.)['post_tare_g']for i in[-1,1]]
   with (OUT/k/(k+('-带相机'if cam else '-裸爪')+'-质量估算.csv')).open('w',encoding='utf-8-sig',newline='') as f:
    w=csv.writer(f);w.writerow(['CAD 实例','质量 g','X mm','Y mm','Z mm','口径']);w.writerows(ledger)
 r['basis']='33 mm, wrist hardware + spacer included in total, Mini8 omitted unless sensitivity explicitly set, camera 50 g placeholder, no object, no forearm board. Axial inertia via local AABBs plus parallel axis, comparison only.'
 (D/'balance.json').write_text(json.dumps(r,indent=1),encoding='utf8')
