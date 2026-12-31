from check_step import *
D=load()
base=D['A01_Foot']
from OCP.BRepBndLib import BRepBndLib
from OCP.Bnd import Bnd_Box
bb=Bnd_Box();BRepBndLib.AddOptimal_s(base.wrapped,bb,False,False)
p0=np.array(bb.Get())
print('base',p0)
axes=[]
for f in base.Faces():
    if f.geomType()!='CYLINDER':continue
    c=f._geomAdaptor().Cylinder()
    if abs(c.Radius()-2.75)<1e-4 and abs(c.Location().X()+108)>20:
        x,y,z=c.Location().Coord()
        axes.append([x,y])
assert len(axes)==8
xy=np.array(axes)
print(xy)
lo=(xy.min(axis=0)-p0[:2]-2.75)
hi=(p0[3:5]-xy.max(axis=0)-2.75)
assert np.allclose(lo,[4.25,5.0]) and np.allclose(hi,lo)
check={'rim_min_xy':list(lo),'n_slots':4,'pair_overlap':{}}
for n in ['A02_1_M5x14','A02_2_M5x14','A03_Pillar']:
    val=D[n].intersect(base).Volume()
    print(n,val)
    assert val<.001
    check['pair_overlap'][n]=float(val)
for n in ['A-Elbow-support.step','D1-Dock-review.step','B-Fold-stop.step','B-J23-study-only.step']:
    s=cq.importers.importStep(str(OUT/n)).val()
    check[n]=[len(s.Solids()),s.isValid()]
    print(n,check[n]);assert s.isValid()
# Check actual BREP surfaces of the two keyed seats, projected clearances and removed volume.
orig=load()
head=orig['A05_AngleHead']
target=frame(shape(21),2)
for i in [1,2]:
    pad=orig['A07_%d_HardPad'%i]
    vol=pad.intersect(head).Volume()
    under=pad.intersect(target).Volume()
    under_head=head.intersect(target).Volume() if i==1 else under_head
    check['key_%d'%i]=[float(vol),float(under),float(under_head)]
    print('pocket overlap, pad-to-arm, head-to-arm',check['key_%d'%i])
    assert max(vol,under,under_head)<.0001
for n in ['C01_FilmEnvelope','C03_OptoCarrier']:
    for i in [1,2]:
        v=orig[n].intersect(orig['A07_%d_HardPad'%i]).Volume()
        assert abs(v)<1e-5
# J1 centre distance to nearest front edge of new base is 76 mm, behind the original housing.
gap=min(abs(r['bbox'][0]-p0[3]) for r in parts() if r['link']==0)
check['X_min_difference_from_original_base']=gap
(WORK/'foot_readback.json').write_text(json.dumps(check,indent=1),encoding='utf8')
