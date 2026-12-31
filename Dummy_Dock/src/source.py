"""Reads the original local assembly at its saved resting pose. No device I/O."""
from pathlib import Path
import sys, json, hashlib, shutil
ROOT=Path(__file__).resolve().parents[1]
PROJECT=ROOT.parent
WORK=ROOT/'work'
OUT=ROOT/'review'
for d in [WORK,OUT]:d.mkdir(exist_ok=True)
V2=PROJECT/'K230_Dummy_USB/workbench/assets/dummy_v2b'
manifest=json.loads((V2/'manifest.json').read_text(encoding='utf8'))
STEP=PROJECT/manifest['step']
ASSEMBLY=WORK/'source.step'

def extract():
    from step_probe import load_xcaf,walk
    import cadquery as cq
    from OCP.TDF import TDF_LabelSequence
    from OCP.TopLoc import TopLoc_Location
    h=hashlib.sha256(STEP.read_bytes()).hexdigest()
    if h!=manifest['step_sha256']: raise ValueError('STEP changed. Recheck coordinates.')
    shutil.copyfile(STEP,ASSEMBLY)
    doc,tool=load_xcaf(str(ASSEMBLY)); roots=TDF_LabelSequence()
    tool.GetFreeShapes(roots)
    tree=[]
    walk(tool,roots.Value(1),TopLoc_Location(),[],0,tree)
    meta=[]
    for names,depth,occ,leaf in tree:
        if not leaf: continue
        name=names[-1]
        def decode(n):
            try: return n.encode('latin1').decode('gbk')
            except Exception: return n
        name=decode(name)
        group=names[1].rsplit(':',1)[0]
        link=next((val for s,val in [('J1',1),('J2&J3',2),('J4',3),('J5',4),('J6',5),('BASE',0)] if group.startswith(s)),None)
        assert link is not None,group
        s=cq.Shape.cast(occ).rotate((0,0,0),(0,0,1),90).translate((35,565,-1))
        b=s.BoundingBox()
        n=len(meta)
        meta.append(dict(id=n,link=link,name=name.split('<')[0],bbox=[round(x,6) for x in [b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax]],n=len(s.Solids())))
        s.exportBrep(str(WORK/('p%03d.brep'%n)))
    (WORK/'assembly.json').write_text(json.dumps(meta,ensure_ascii=False,indent=1),encoding='utf8')
    print('original',h,'leaves',len(meta),'solids',sum(k['n'] for k in meta))
    for a in meta:
        b=a['bbox']
        if max(b[1]-b[0],b[3]-b[2],b[5]-b[4])>=27:print(a['id'],a['link'],a['name'],[round(x,2) for x in b])

def parts():return json.loads((WORK/'assembly.json').read_text(encoding='utf8'))
def shape(idx):
    import cadquery as cq
    return cq.Shape.importBrep(str(WORK/('p%03d.brep'%idx)))
if __name__=='__main__':
    sys.path.insert(0,str(PROJECT/'gripper_v3_design/tools'))
    extract()
