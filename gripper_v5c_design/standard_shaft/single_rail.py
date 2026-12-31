"""Backup for stock 20.5 mm shaft. Retain one 108 rail and the original gripper front."""
from front import *
from clearance import dist
from build import complete
DEST=OUT/'single-rail'
DEST.mkdir(exist_ok=True,parents=True)
EXTRA=6.8
def thick_plate():
    # Recesses retain the original seating plane for the four front screws.
    body=load('B')['B04-Seat'][0]
    pad=box(-15.25,15.25,-16.27,16.27,B.FACE,B.FACE+EXTRA,2.1)
    pad=cut(pad,cyl(5.2,B.FACE-.2,B.FACE+EXTRA+.2))
    for x,y in B.HOLES:pad=cut(pad,cyl(2.65,B.FACE-.2,B.FACE+EXTRA+.2,x,y))
    pad=cut(pad,*insert_holes(B.POST,1.035,B.FACE-.1,B.FACE+EXTRA+.1))
    return shift(fuse(body,pad),0,0,DZ)
def variant():
    # Keep the stock motor, corrected terminal arrangement and old rail, saddle, rack and pinion orientation.
    data=complete(cached())
    q={}
    for n,(s,c) in load('B').items():
        if n=='B04-Seat':q['B04-Tall']=(thick_plate(),iron)
        elif n=='B02-CAN-Cap':q['B02-REF-CAN-Cap']=data['B02-REF-CAN-Cap']
        elif n.startswith(('REF-2830','REF-28D','BC-','HW-Face')):q[n]=data[n]
        elif n.startswith(('B05','B06','B07','B08','B09','B10','B11','HW-Grub','HW-Stem','HW-Rail','HW-Stop','REF-Rail','REF-MGN','IN-Blade','HW-Saddle','HW-Blade')):
            q[n]=(shift(s,0,0,DZ+EXTRA),c)
        else:q[n]=(s,c)
    return q
def run():
    q=variant();assert len(q)==99
    part=q['B04-Tall'][0]
    b=part.BoundingBox()
    assert abs(b.zlen-10.15)<.0001
    result=stepcheck(shift(part,-b.xmin,-b.ymin,-b.zmin),DEST/'B04-Tall.step')
    result['stl']=stl(part,DEST/'B04-Tall.stl')
    assert result['step_readback']and not result['stl']['bad_directed_edges']
    changed=lambda n:n.startswith(('REF-2830','B04','B05','B02','REF-28D','BC-','HW-Grub','HW-Face'))
    hits,pairs=collisions(q,lambda n,m:changed(n)or changed(m))
    assert not hits,hits
    print('B04-Tall',pairs,hits,flush=True)
    result['verified_pairs']=pairs;result['hits']=hits
    distances=[]
    for g in [0,33,66]:
        for L in [20.,20.5,21.]:
            z=parts_at(q,g,L)
            s=z['REF-2830-Shaft'][0]
            for name in ['B07-Spine','HW-Rail-3','B05-Pinion','REF-Rail-5x108','HW-Grub']:
                assert overlap(s,z[name][0])<.0005,(g,L,name)
            delta=dist(s,z['B07-Spine'][0])
            assert delta>=.6499
            distances.append([g,L,round(delta,4)])
    result['shaft_check_gap_length_clearance']=distances
    result['effective_length']=round(q['B10-Blade-R'][0].BoundingBox().zmax+33.1,4)
    result['grub_center']=round(q['HW-Grub'][0].Center().z-M,4)
    result['step_33']=assembly(q,DEST/'B-Single-Stock-33.step','B-Single-Stock-33')
    assert result['step_33']['passed']
    (DEST/'checks.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),'utf8')
    print(result['effective_length'],result['grub_center'],distances,flush=True)
if __name__=='__main__':run()
