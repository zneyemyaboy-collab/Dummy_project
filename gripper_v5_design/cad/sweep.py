"""Check static fits once, then all changing relative transforms on a bounded pose grid."""
from gv5 import *
import csv,time
def group(k):
 if k in rotating():return 'rotor'
 if k.endswith(('-L','-R')) and k[:-2] in sliding():return k[-1]
 return 'fixed'
def collisions(p,only_changes=False):
 r=[];ct=0
 b={n:s.BoundingBox() for n,(s,c) in p.items()}
 family={n:group(n) for n in p}
 for n,m in combinations(p,2):
  if only_changes and family[n]==family[m]:continue
  if n.startswith('ARM-') and m.startswith('ARM-'):continue
  if min(min(getattr(b[n],k+'max'),getattr(b[m],k+'max'))-max(getattr(b[n],k+'min'),getattr(b[m],k+'min')) for k in 'xyz')<1e-5:continue
  v=overlap(p[n][0],p[m][0]);ct+=1
  if v>.001:r.append([n,m,round(v,6)])
 return r,ct
def analytic():
 with (ROOT/'reports'/'travel.csv').open('w',encoding='utf-8-sig',newline='') as f:
  cw=csv.writer(f);cw.writerow(['开度mm','滑块中心距中线mm','摇臂角度deg','滚轮绝对Y','滑块端余量mm','滚轮槽单边mm','舌板对侧立柱间隙mm','单指10N所需扭矩Nm假设效率80%','0.3Nm时理论单指力N假设效率80%'])
  for i in range(6601):
   g=i/100;c,a,y=kin(g)
   clear=4.125-4-max(0,10.825-y,y-20.675)
   assert abs(33-40*math.sin(math.radians(a))-g)<1e-8
   assert clear>.10 and 60-c-11.25>=1.249 and c-10-3.6>=.899
   cw.writerow([round(v,6) for v in [g,c,a,y,60-c-11.25,clear,c-10-3.6,20*y/800,240/(2*y)]])
def run(full=True):
 analytic()
 results={'unit':'mm, mm3','threshold':.001,'scope':'first pose includes all pairs except original-original. Following samples remove pairs with invariant relative transforms. No cable, tool loads or elastic motion.','poses':{}}
 mot,b=j6parts()
 results['preexisting_motor_body_overlap_mm3']=overlap(mot,b)
 bad=0
 for i,g in enumerate([33,0,66,25,1,2,5,8,11,14,17,20,23,26,29,32,34,37,40,43,46,49,52,55,58,61,64,65]):
  p=components(g,full)
  p.update({'ARM-motor':(mot,alloy),'ARM-housing':(b,dark)})
  pairs,n=collisions(p,i>0)
  results['poses'][str(g)]={'bodies':len(p),'bbox_pairs':n,'overlaps':pairs}
  bad+=len(pairs)
  print(g,n,pairs,flush=True)
  (ROOT/'reports'/('sweep.json' if full else 'mechanical-only.json')).write_text(json.dumps(results,ensure_ascii=False,indent=1),encoding='utf8')
 assert bad==0,bad
if __name__=='__main__':run('--mech' not in sys.argv)
