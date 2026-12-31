"""Read back both STEP files and measure interfaces directly. No access to devices."""
from source import *
import numpy as np, cadquery as cq
sys.path.insert(0,str(PROJECT/'gripper_v3_design/tools'))
from step_probe import load_xcaf,walk,TDF_LabelSequence,TopLoc_Location,bbox
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
def load_step(p):
    doc,tool=load_xcaf(str(p))
    roots=TDF_LabelSequence();tool.GetFreeShapes(roots)
    tree=[]
    walk(tool,roots.Value(1),TopLoc_Location(),[],0,tree)
    return {nm[-1].split('<')[0]:cq.Shape.cast(s) for nm,dep,s,leaf in tree if leaf}
def gap(a,b):
    op=BRepExtrema_DistShapeShape(a.wrapped,b.wrapped)
    if not op.IsDone():raise ValueError()
    return op.Value()
a=load_step(OUT/'A-Elbow-support.step')
allparts=load_step(OUT/'D1-Dock-review.step')
print('A actual:',len(a),list(a),flush=True)
print('all components:',len(allparts),flush=True)
assert len(a)==17 and len(allparts)==32 and set(a)<=set(allparts)
def pick(label):return next(v for k,v in allparts.items() if k.startswith(label))
pairs=['A01 A03','A03 A04','A04 A05','A05 A07_1','A05 A07_2','A05 C01','C01 C02','A05 C03','C03 C04_1','C03 C04_2','C04_1 C05_1','C04_2 C05_2','A07_2 C03','A05 A06_1','A05 A06_2','A05 A06_3','A05 A06_4','A01 A02_1','A01 A02_2']
res={}
for q in pairs:
    u,v=q.split()
    d=gap(pick(u),pick(v));res[q]=round(d,6)
    print('gap',q, round(d,6),flush=True)
def obox(name):
    n=pick(name).rotate((0,0,0),(0,1,0),-16)
    return np.array(bbox(n.wrapped))
h0=obox('A05')[5]
tags=['A05','A07_1','A07_2','C01','C02','C03','C04_1','C04_2','C05_1','C05_2']
h={}
for tag in tags:
    b=obox(tag);h[tag]=[round(float(b[2]-h0),5),round(float(b[5]-h0),5)]
    print('level',tag,h[tag],flush=True)
def axes(name,r):
    xy=[]
    for f in pick(name).Faces():
        if f.geomType()=='CYLINDER':
            c=f._geomAdaptor().Cylinder()
            if abs(c.Radius()-r)<1.e-4 and abs(c.Axis().Direction().Z())>.99999:
                xy.append(tuple(round(x,6) for x in c.Location().Coord()[:2]))
    return sorted(set(xy))
axes_4=[axes(n,r) for n,r in [('A03',1.65),('A04',2.25),('A05',2.25),('A05',4.)]]
axes_5=[axes('A03',2.1),axes('A01',4.7)]
print('4 holes',axes_4);print('2 holes',axes_5)
four=sorted(axes('A06_'+str(i),1.985)[0] for i in (1,2,3,4));two=sorted(axes('A02_'+str(i),2.485)[0] for i in (1,2))
print('bolt axes',four,two)
assert all(k==four for k in axes_4) and all(k==two for k in axes_5)
b1=bbox(pick('A05').wrapped);b2=bbox(pick('C01').wrapped)
extra=b1[1]-b2[1]
print('film tail beyond head',extra,flush=True)
assert abs(extra-19)<.002
out={'stepA':list(a),'clearance_mm':res,'top_plane_heights_mm':h,'free_tail_mm':round(extra,5),'M4_axes':four,'M5_axes':two}
(WORK/'auditA.json').write_text(json.dumps(out,indent=2),encoding='utf8')
print('done')
