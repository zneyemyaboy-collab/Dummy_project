from check_step import *
from source import STEP
import shutil
def v():
    d={}
    for f in sorted(STEP.parent.rglob('J1*.step')):
        tmp=WORK/('J1_%d.step'%f.stat().st_size)
        shutil.copyfile(f,tmp)
        v=cq.importers.importStep(str(tmp)).val()
        for j,fa in enumerate(v.Faces()):
            if fa.geomType()=='PLANE' and fa.normalAt().y>.99 and 15<fa.Area()<90:
                b=ab(fa); print(f.stem,j,fa.Area(),b)
                if b[2]<-30 and b[0]>-3 and b[0]<10:
                    d[f.stem]=dict(bbox=b.tolist(),area=fa.Area())
    p=next(STEP.parent.rglob('J23.step'));shutil.copyfile(p,WORK/'J23_cnc.step')
    v=cq.importers.importStep(str(WORK/'J23_cnc.step')).val()
    print('J23 cnc',ab(v),v.Volume(),'J23 asm',shape(21).Volume())
    for j,fa in enumerate(v.Faces()):
        if fa.geomType()=='PLANE' and 80<=fa.Area()<=118:
            print('J23 cnc',j,round(fa.Area(),3),fa.normalAt(),ab(fa))
    for path in OUT.glob('*.step'):
        if path.name.startswith('D1-on'):continue
        s=cq.importers.importStep(str(path)).val()
        val=[len(s.Solids()),s.isValid()]
        print(path.name,val,flush=True)
        d[path.name]=val
    for i in (100,106):
        sh=shape(i)
        ss=frame(sh,4)
        low=ss.translate(tuple(-H)).rotate((0,0,0),(0,1,0),-15).BoundingBox().zmin
        d[str(i)]=float(low-UWRIST)
        print('separating plane along wrist normal',i,d[str(i)])
    # Verify the rigid chair/land requests against the *old* Resting with the installed new pieces.
    data=load()
    for i,k,l in [(21,'A07_1_HardPad',-1),(21,'A07_2_HardPad',-1),(118,'B02_Contact',2),(118,'B01_FoldStop',2)]:
        g=data[k]
        if l==2:g=g.rotate((35,0,109),(35,1,109),-BETA)
        vol=shape(i).intersect(g).Volume()
        d[k]=vol
        print('incompatibility with former pose',k,vol,flush=True)
    (WORK/'validation.json').write_text(json.dumps(d,indent=2,ensure_ascii=False),encoding='utf8')
if __name__=='__main__':v()
