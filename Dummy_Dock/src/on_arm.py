"""Assembly for fit review, original STEP solids in groups, J23 with two mock-up pilots. No camera/hand solids."""
from check_step import *
import sys,json,os,gc
sys.path.insert(0,str(PROJECT/'gripper_v3_design/tools'))
from step_probe import load_xcaf,walk,TDF_LabelSequence,TopLoc_Location,count,TopAbs_SOLID
color=lambda s: cq.Color(*[(int(s[i:i+2],16)/255.)**2.2 for i in (1,3,5)])
target=OUT/'D1-on-Dummy-B.step'
def build_arm():
    # Re-export all 180 original leaves with their labels represented by IDs; preserve original model.
    ass=cq.Assembly(name='Dummy_B_Dock_D1_for_review')
    folders={i:cq.Assembly(name='L%d_Arm'%i) for i in range(6)}
    indices={}
    for p in parts():
        i=p['id']; idx=p['link']
        s=shape(i) if i!=21 else cq.Shape.importBrep(str(WORK/'J23_candidate.brep'))
        s=frame(s,idx)
        name='V2_%03d'%i
        if i==21:name+='_J23_pilot_study'
        indices[name]=p['name']
        col='#47515d' if p['name'].startswith('Dummy') else '#9ca7ab'
        if i in (0,26,27,81,100,130,159): col=RED
        if i in (32,33,119,169,150,171,74,13,18):col='#252f3b'
        folders[idx].add(s,name=name,color=color(col))
    for k,g in folders.items():ass.add(g)
    meta=json.loads((WORK/'dock.json').read_text(encoding='utf8'))
    subs={name:cq.Assembly(name=name+'_Dock') for name in 'ABST'}
    for p in meta['parts']:
        k=p['name'];g=cq.Shape.importBrep(str(WORK/'dock'/(k+'.brep')))
        subs[p['zone']].add(g,name=k,color=color(p['color']))
    for k,g in subs.items():ass.add(g)
    (WORK/'step_names.json').write_text(json.dumps(indices,ensure_ascii=False,indent=1),encoding='utf8')
    print('transforms complete, saving',flush=True)
    ass.save(str(target))
    print(target.name,target.stat().st_size,flush=True)
def verify():
    doc,tool=load_xcaf(str(target))
    roots=TDF_LabelSequence()
    tool.GetFreeShapes(roots);a=[]
    walk(tool,roots.Value(1),TopLoc_Location(),[],0,a)
    leaves=[(nm,sh) for nm,_,sh,isleaf in a if isleaf]
    summary=dict(roots=roots.Length(),leaves=len(leaves),solids=sum(count(s,TopAbs_SOLID) for nm,s in leaves),name=target.name)
    print(summary,flush=True)
    assert summary['roots']==1 and summary['leaves']==212 and summary['solids']==350
    (WORK/'readback.json').write_text(json.dumps(summary),encoding='utf8')
if __name__=='__main__':
    if not (len(sys.argv)>1 and sys.argv[1]=='read'):build_arm()
    gc.collect()
    verify()
