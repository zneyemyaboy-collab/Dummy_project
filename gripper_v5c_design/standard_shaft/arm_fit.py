"""Installed upper-camera reference, using original assembly location and original joint geometry."""
from build import complete
from front import *
from camera import kit, tf
from into_arm import export_into_dummy,load_xcaf,TDF_LabelSequence,walk,TopLoc_Location
from survey import read,stem
from fit_arm import gap_between
import legacy
def rolled(g,p):
    out={}
    for n,(s,c) in (parts_at(p,g)|kit('B',44)).items():
        if n.startswith('REF-Mini8'):
            solids=s.Solids()
            assert len(solids)==32 and abs(solids[0].BoundingBox().zmax)<.15
            s=cq.Compound.makeCompound([rot(solids[0])]+solids[1:])
        elif not n.startswith(('00-','HW-J6-')):s=rot(s)
        out[n]=(s,c)
    return out
def run():
    p=complete(cached())
    a=stem();assert len(a)==180
    sets={};history={}
    for g in (0,33,66):
        u=rolled(g,p); bb={k:bounds(s)for k,(s,c)in u.items()};notes=[]
        for i,(name,bx)in a.items():
            if bx[5]<-43.:continue
            for n,v in bb.items():
                if gap_between(v,bx)>-.0002:continue
                key=(i,n,v)
                if key not in history:history[key]=overlap(u[n][0],read(i))
                ov=history[key];notes.append([n,i,round(ov,6)])
                assert ov<.001,(g,notes[-1])
        sets[g]={'pairs':notes,'intersections':[]}
        print('original pose',g,len(notes),flush=True)
    u=rolled(33,p)
    out=OUT/'Dummy-V2-B-Stock-Top.step'
    export_into_dummy(u,str(out),tf())
    print(out.name,out.stat().st_size,flush=True)
    d,t=load_xcaf(str(out));roots=TDF_LabelSequence();t.GetFreeShapes(roots);ls=[]
    assert roots.Length()==1
    walk(t,roots.Value(1),TopLoc_Location(),[],0,ls)
    arms=0;added=0;anchors={}
    for names,j,sh,leaf in ls:
        if not leaf:continue
        if 'GV5C (28D' not in '/'.join(names):arms+=1;continue
        added+=1;n=names[-1].split('<')[0]
        if n in ('B07-Dual','B10-Blade-R','REF-2830-Shaft','REF-Rail5x50-R','REF-Rail5x50-L','K-REF-Optic','B05-Pinion','B02-REF-CAN-Cap'):
            v=legacy.xform(cq.Shape.cast(sh),legacy.invert(tf()))
            delta=math.dist(v.Center().toTuple(),u[n][0].Center().toTuple())
            assert delta<.01,(n,delta)
            anchors[n]=bounds(v)
    print('arm original',arms,'added',added,'anchor count',len(anchors),flush=True)
    assert arms==180 and added==len(u) and len(anchors)==8 and abs(anchors['B10-Blade-R'][5]-114.65)<.01
    save('whole',dict(instances_original=arms,instances_added=added,anchor_bboxes_after_readback=anchors,jaw_checks=sets,sha256=hashlib.sha256(out.read_bytes()).hexdigest()))
if __name__=='__main__':run()
