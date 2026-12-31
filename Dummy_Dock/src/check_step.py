"""Static BREP checks. Bolt-to-thread material overlap is expected in minor diameter models."""
from dock import *
import itertools, time
def frame(s,i):
    a=relative(qpark)[i]
    rot=R.from_matrix(a[:3,:3]).as_rotvec(degrees=True)
    alpha=np.linalg.norm(rot)
    if alpha>1e-7:s=s.rotate((0,0,0),tuple(rot/alpha),float(alpha))
    return s.translate(tuple(a[:3,3]))
def load():
    meta=json.loads((WORK/'dock.json').read_text(encoding='utf8'))
    return {p['name']:cq.Shape.importBrep(str(WORK/'dock'/(p['name']+'.brep'))) for p in meta['parts']}
def maybe(b1,b2,eps=.001):
    return np.all(np.minimum(b1[3:],b2[3:])-np.maximum(b1[:3],b2[:3])>eps)
def summary():
    rows=parts()
    info={}
    test=load()
    checks=[]
    bbox={i:ab(s) for i,s in test.items()}
    for i,j in itertools.combinations(test,2):
        if not maybe(bbox[i],bbox[j]):continue
        vol=test[i].intersect(test[j]).Volume()
        if vol>.0001:print('parts',i,j,vol)
        checks.append([i,j,round(vol,7)])
    info['internal_candidates']=checks
    print('pairs checked:',len(checks))
    (WORK/'paired.json').write_text(json.dumps(info,indent=1),encoding='utf8')
    # only drill a separate copy of the J23 CNC body, cylinder pilots represent the tap drill envelope.
    orig=shape(21)
    cuts=[]
    for u0 in (95.,103.):
        b=local(cyl(u0,20,15,2.5,9.2),15).translate(tuple(H0-H))
        envelope=local(cyl(u0,20,15,2.5,8.5),15).translate(tuple(H0-H))
        wall=local(cyl(u0,20,14,4.5,9.5),15).translate(tuple(H0-H))
        frac=orig.intersect(envelope).Volume()/envelope.Volume()
        around=orig.intersect(wall).Volume()/wall.Volume()
        cuts.append([u0,frac,around])
        print('pilot in material / surrounding material fraction',u0,frac,around,flush=True)
        orig=orig.cut(b)
    assert orig.isValid()
    orig.exportBrep(str(WORK/'J23_candidate.brep'))
    cq.exporters.export(orig,str(OUT/'B-J23-study-only.step'))
    info['b_pilot']=cuts
    (WORK/'paired.json').write_text(json.dumps(info,indent=1),encoding='utf8')
    contacts=[]
    for idx in [21,118,142,32,33,13,18,26,119,0,89]:
        # #100 and #106 keep clear of B by an oblique separating plane. See validation.py.
        s=frame(orig if idx==21 else shape(idx),rows[idx]['link'])
        sb=ab(s)
        for name,part in test.items():
            if not maybe(sb,bbox[name]):continue
            # narrow by the exported STL outer envelope of original parts, or test only local contact.
            v=np.load(WORK/('c%03d.npz'%idx))
            t=apply(relative(qpark)[rows[idx]['link']],v['v'])[v['t']]
            box=bbox[name]
            close=(np.all(t.max(axis=1)>=box[:3]-.10,axis=1)&np.all(t.min(axis=1)<=box[3:]+.10,axis=1)).sum()
            if not close:continue
            # use the single shared-coordinate shape, not an approximate hole from the collision mesh
            vol=s.intersect(part).Volume()
            print('robot',idx,name,round(vol,8),flush=True)
            contacts.append([idx,name,round(vol,8)])
        info['exact_local_candidates']=contacts
        (WORK/'paired.json').write_text(json.dumps(info,indent=1),encoding='utf8')
    for path in OUT.glob('*.step'):
        if path.name.startswith('D1-on'):continue
        v=cq.importers.importStep(str(path)).val()
        print(path.name,len(v.Solids()),v.isValid(),flush=True)
        info[path.name]=[len(v.Solids()),v.isValid()]
    (WORK/'paired.json').write_text(json.dumps(info,indent=1),encoding='utf8')
if __name__=='__main__':summary()
