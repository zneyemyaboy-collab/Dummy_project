"""Independent contact-phase check, runs with Python + Shapely outside the CAD environment."""
from pathlib import Path
import sys,math,json
import numpy as np
from shapely import Polygon
from shapely.affinity import translate,rotate
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'cad'))
from teeth import *
ar=Polygon(A_sector(True));al=Polygon(A_sector(False))
br=Polygon(B_rack());bl=rotate(br,180,origin=(0,0));bp=Polygon(B_pinion())
assert all(t.is_valid for t in (ar,al,br,bl,bp))
def rz(t,a,x=0):
 return translate(rotate(t,a,origin=(0,0),use_radians=True),xoff=x)
def check(gaps):
 counts=len(gaps)
 vals=[]
 for g in gaps:
  a=math.asin((A_C+g/2-A_R)/A_L)
  r=rz(ar,-a,A_R);l=rz(al,a,-A_R)
  u=(g-33.)/2
  gear=rz(bp,-u/B_R)
  high=translate(br,xoff=u);low=translate(bl,xoff=-u)
  ds=(r.distance(l),gear.distance(high),gear.distance(low))
  if min(ds)<=1e-7:
   print('INTERFERENCE',round(g,5),ds,r.intersection(l).area,gear.intersection(high).area);break
  vals.append(ds)
 if vals:print('working backlash · extreme nominal normal gap',len(vals),np.min(vals,axis=0),np.max(vals,axis=0))
 return {'requested':counts,'checked':len(vals),'min_mm':np.min(vals,axis=0).tolist() if vals else [],'max_mm':np.max(vals,axis=0).tolist() if vals else [],'order':['A_left_right','B_upper','B_lower'],'gap_mm':[min(gaps),max(gaps)],'flank_shave_mm_per_tooth':SHAVE}
r=check(np.linspace(0,66,3301))
(ROOT/'reports'/'tooth-sweep.json').write_text(json.dumps(r,indent=2))
assert r['checked']==r['requested']
