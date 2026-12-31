"""Build review solids and test-fit parts for the long-shaft layout. No production release."""
from front import *
import camera
from clearance import dist
import base64,struct,zlib,gzip
def terminal_mockup():
    # Model a flange-side loading slot for each terminal bank. PCB and cable projections are unverified.
    cover=box(-15.8,15.8,-15.8,15.8,4.,B.MOTOR_REAR,2.86)
    cover=cut(cover,box(-14.36,14.36,-14.36,14.36,3.8,B.MOTOR_REAR+.5,1.48))
    for u in (-1,1):
        x,X=sorted([u*11.9,u*15.05])
        cover=fuse(cover,box(x,X,-7.65,7.65,16.15,B.MOTOR_REAR,.86),box(-7.65,7.65,x,X,16.15,B.MOTOR_REAR,.86))
    # Local +X is seen at the left when looking toward the motor from the PCB.
    for a,b,y in [(-16.35,-13.85,8.95),(13.85,16.35,7.7)]:
        cover=cut(cover,box(a,b,-y,y,3.85,12.65,.45))
    cover=cut(cover,box(-6.6,6.6,13.85,16.5,3.85,12.65,.38))
    for z in (8.1,11.55):cover=cut(cover,B.xzslot(0,z,-16.2,-13.95,1.54,14.4,0))
    parts={'B02-REF-CAN-Cap':(cover,iron),
        'REF-28D-J1-Power':(box(-15.95,-8.60,-7.85,7.85,5.4,12.,.36),(.08,.43,.29)),
        'REF-28D-J3-CAN':(box(8.60,15.95,-6.60,6.60,5.4,12.,.36),(.08,.43,.29)),
        'REF-28D-J2-Motor':(box(-5.35,5.35,7.2,15.95,5.4,12.,.36),(.1,.31,.61))}
    for j,c in enumerate([(.85,.12,.06),black]):
        parts['BC-Power-tail'+str(j)]=(axis_x(.66,-20.,-15.95,6.35-j*2.54,8.6),c)
    for j,c in enumerate([(.28,.53,.89),(.95,.68,.13)]):
        parts['BC-CAN-tail'+str(j)]=(axis_x(.53,15.95,19.75,-5.08+j*2.54,8.65),c)
    return parts
def complete(p):
    p=dict(p);del p['B02-CAN-Cap']
    p.update(terminal_mockup())
    return p
def fit_part():
    # One unloaded locating gauge for two 50 mm strips with 8 mm space. All dimensions mm.
    # Central hole and contact flat are references only. Does not retain a loaded carriage.
    body=box(-54,54,-8,8,0.,3.5,1.45)
    body=cut(body,cyl(LAND,-.1,4.))
    for u in (-1,1):
        for x in HOLES:body=cut(body,cyl(1.15,-.1,3.7,u*x,0))
        for y in (-5.45,5.45):body=cut(body,slot(31*u,y,-.1,2.12,32,3.6,0))
    return body
def meshfile(p):
    # Interface with local WebGL renderer. Keep the original archive untouched.
    data=[]
    for n,(s,col)in p.items():
        pts,tri=s.tessellate(.028,.15)
        xyz=np.array([v.toTuple()for v in pts])
        v=np.rint(xyz*100).astype('<i2')
        idx=np.array(tri,dtype='<u2'if len(pts)<65536 else'<u4')
        mat='bright' if n.startswith(('HW','B05','REF-Rail','REF-MGN'))else 'poly'if n.startswith('B10')else 'grip'if n.startswith('B11')else'metal'
        data.append({'n':n,'g':B.motion(n),'c':[round(t*255)for t in col],'m':mat,'den':100,
               'v':base64.b64encode(v.tobytes()).decode(),'i':base64.b64encode(idx.tobytes()).decode(),'wide':bool(len(pts)>=65536)})
    (WORK/'meshB.json.gz').write_bytes(gzip.compress(json.dumps(data,separators=(',',':')).encode(),compresslevel=5,mtime=0))
def machine_files(p):
    log={}
    for n in ('B07-Dual','B08-Dual-R','B09-Dual-R'):
        s=p[n][0];b=s.BoundingBox();s=shift(s,-b.xmin,-b.ymin,-b.zmin)
        r=stepcheck(s,OUT/'parts'/(n+'.step'))
        r['stl']=stl(s,OUT/'fit-stl'/(n+'.stl'))
        assert r['step_readback'] and r['stl']['bad_directed_edges']==0
        log[n]=r
    s=fit_part()
    log['unloaded']=stl(s,OUT/'fit-stl'/'Rail-Spacing-Test.stl')
    assert log['unloaded']['bad_directed_edges']==0
    save('parts',log)
def export():
    p=complete(cached())
    assert len(p)==99 and all(a.isValid()for a,_ in p.values())
    print('parts',len(p),flush=True)
    made=lambda n:n.startswith(('B02','BC-','REF-28D-J'))
    t=terminal_mockup()
    checks={}
    for angle in [44,40,54]:
        k=camera.kit('B',angle)
        key=lambda n:made(n) or n in k
        test=p|k
        h,n=collisions(test,lambda a,b:(key(a)or key(b))and not (a in k and b in k))
        print('rear and cam',angle,n,h[:5],flush=True)
        checks[f'pose_{angle}']={'candidates':n,'intersections':h}
        assert not h
    # Flange-side access: slide bare PCB onto posts before fitting the flange.
    # Check cover walls versus connector and PCB envelopes before the real board is measured.
    access=['REF-28D-J1-Power','REF-28D-J2-Motor','REF-28D-J3-CAN','REF-28D-CAN-PCB','REF-28D-encoder']
    ins=[]
    for dz in (-13,-9,-6,-3,-1,0):
        for n in access:
            v=overlap(t['B02-REF-CAN-Cap'][0],shift(p[n][0],0,0,dz))
            assert v<.0001,(n,dz,v)
            ins.append([n,dz,round(v,6)])
    checks['bare_board_insert_only']=ins
    save('tail_check',checks)
    machine_files(p)
    meshfile(p)
    print('meshed',flush=True)
    a=[]
    for g in [0,33,66]:
        q=parts_at(p,g)
        a.append(assembly(q,OUT/f'B-Stock-{g:02d}.step',f'B-Stock-{g:02d}'))
        assert a[-1]['passed']
    q=p|camera.kit('B',44)
    a.append(assembly(q,OUT/'B-Stock-K230.step','B-Stock-K230'))
    assert a[-1]['passed']
    save('assemblies',a)
if __name__=='__main__':export()
