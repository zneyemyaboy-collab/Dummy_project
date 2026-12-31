"""Geometric motion sweep: flipped tooth silhouette, engagement and end clearances."""
from pathlib import Path
import sys,math,numpy as np,csv,json
from shapely.geometry import Polygon
from shapely.affinity import translate,rotate,scale
root=Path(__file__).resolve().parent
sys.path.insert(0,str(root.parent/'cad'))
from teeth import B_pinion,B_rack,B_R
units=root/'output'
g0=Polygon(B_pinion())
pin=scale(g0,xfact=-1,yfact=1,origin=(0,0))
rack=Polygon(B_rack());second=rotate(rack,180,origin=(0,0))
assert all(s.is_valid for s in [g0,pin,rack,second])
sym_area=pin.symmetric_difference(g0).area
assert sym_area<1e-5
out=[];clear=[]
for i in range(3301):
 g=i*.02;u=(g-33.)/2
 a=rotate(pin,-u/B_R,origin=(0,0),use_radians=True)
 b=translate(rack,xoff=u);c=translate(second,xoff=-u)
 gap1=a.distance(b);gap2=a.distance(c)
 assert min(gap1,gap2)>1e-6
 clear.extend([gap1,gap2])
 if i%50==0:
    x=12.5+g/2
    out.append([round(g,2),round(x,4),round(x-8-4,4),round(54.-(x+8),4),round(52.3-.98-(18.1+g/2),4),round(gap1,6),round(gap2,6)])
summary={'mesh_steps':3301,'step_mm':.02,'sym_area_mm2':sym_area,'min_nominal_normal_mm':float(min(clear)),'max_nominal_normal_mm':float(max(clear)),'guide_mm':50,'block_mm':16,'stroke_mm_each':33,'min_end_mm':min(min(q[2:4])for q in out),'min_2_to_64_mm':min(min(q[2:4])for q in out[2:65]),'stop_side_gap_full_mm':out[-1][4]}
assert summary['min_end_mm']==.5 and summary['min_2_to_64_mm']==1.5
(units/'mesh.json').write_text(json.dumps(summary,indent=2),'utf8')
with (units/'行程与余量.csv').open('w',encoding='utf-8-sig',newline='')as f:
 v=csv.writer(f);v.writerow(['开度 mm','右滑块中心 X','靠中间端余量 mm','靠外端余量 mm','挡销与滑座距离 mm','齿侧最小距离1 mm','齿侧最小距离2 mm']);v.writerows(out)
print(summary)