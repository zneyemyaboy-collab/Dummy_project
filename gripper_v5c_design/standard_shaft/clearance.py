from front import *
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
def dist(a,b):
    d=BRepExtrema_DistShapeShape(a.wrapped,b.wrapped)
    d.Perform()
    assert d.IsDone()
    return d.Value()
def pairs_sweep(p,split=True):
    r={}
    for g in [0,1,2,8,33-6*math.pi,33,33+6*math.pi,64,65,66]:
        moved=parts_at(p,g)
        def cond(a,b):
            ga,gb=B.motion(a),B.motion(b)
            if g!=33 and ga==gb:return False
            # Only front parts can interact with translated or rotating elements.
            return not (a.startswith(('00-','HW-J6','REF-Mini','HW-Flange','B01','B02','REF-28D','BC-','K-'))or b.startswith(('00-','HW-J6','REF-Mini','HW-Flange','B01','B02','REF-28D','BC-','K-')))
        h,n=collisions(moved,cond)
        k=str(round(g,5));v={'pairs':n,'hits':h,'angular_position':-(g-33)*180/(12*math.pi)}
        if split:
            bl=moved['REF-MGN05C-R'][0].BoundingBox()
            v.update(left_edge_clearance=round(bl.xmin-XL,5),right_edge_clearance=round(XR-bl.xmax,5))
            assert min(v['left_edge_clearance'],v['right_edge_clearance'])>=.499
        r[k]=v;print('gap',k,n,h[:3],flush=True)
        assert not h,(g,h[:4])
    return r
def check():
    p=cached()
    report={'local_assembly':True,'sweep':pairs_sweep(p),'tolerance_samples':[]}
    fixed={n:q[0]for n,q in p.items() if n in ['B04-Seat','B07-Dual','REF-Rail5x50-R','REF-Rail5x50-L','REF-2830-Nose']}
    for g in (0,33,66):
        for L in (20.,20.5,21.):
            solid=parts_at(p,g,L);pick=lambda n:solid[n][0]
            s=pick('REF-2830-Shaft')
            clears={n:round(dist(s,t),5)for n,t in fixed.items() if not n.startswith('REF-2830')}
            for n in ['B09-Dual-R','B09-Dual-L','REF-MGN05C-R','REF-MGN05C-L','HW-Grub','B05-Pinion']:
                if n.startswith(('B09','REF-MGN')):clears[n]=round(dist(s,pick(n)),5)
                assert overlap(s,pick(n))<.0005,n
            assert clears['B07-Dual']>=.749 and min(clears['REF-Rail5x50-L'],clears['REF-Rail5x50-R'])>=1.49
            zmax=s.BoundingBox().zmax
            report['tolerance_samples'].append(dict(gap=g,shaft=L,distances_mm=clears,tip_below_rail_top_mm=round(pick('REF-Rail5x50-R').BoundingBox().zmax-zmax,4)))
        print('shaft sweep',g,flush=True)
    checks=[]
    for side in (-1,1):
        g=33+side*6*math.pi
        # A small key reaches the D-flat grub screw along the rail axis with the gripper unpowered.
        path=axis_x(1.05,5.,65.,0,p['HW-Grub'][0].Center().z)
        if side<0:path=rot(path)
        pp=parts_at(p,g)
        bad=[]
        for n,(a,c)in pp.items():
            if n in ('B05-Pinion','HW-Grub'):continue
            q=overlap(path,a)
            if q>.0005:bad.append([n,q])
        assert not bad,bad
        checks.append(dict(gap=round(g,3),axis='X+' if side>0 else 'X-',tool_diameter=2.10,intersections=bad))
    report['tool_access']=checks
    for g in [66.,66.40,66.50]:
        ss=parts_at(p,g)
        vol=overlap(ss['B09-Dual-R'][0],ss['HW-Stop1'][0])
        report.setdefault('stop_test',{})[str(g)]=[round(vol,7),round(dist(ss['B09-Dual-R'][0],ss['HW-Stop1'][0]),5)]
        if g<=66.4:assert vol<.0005
        else:assert vol>.0005
    # End geometry on the rail, unpowered, no real contact/strength claims.
    report['shaft_plane_to_grub']=round(p['HW-Grub'][0].Center().z-M,5)
    report['min_flat_geometric_envelope_at_L21']=round(21-(p['HW-Grub'][0].BoundingBox().zmin-M),5)
    report['TCP_origin_to_tip_mm']=round(p['B10-Blade-R'][0].BoundingBox().zmax+33.10,4)
    report['mass_change_cm3']={key:round((p[key][0].Volume()-load('B')[spec][0].Volume())*.001,5)for key,spec in [('B07-Dual','B07-Spine'),('B08-Dual-R','B08-Rack-R'),('B09-Dual-R','B09-Saddle-R')]}
    print('report',report['tool_access'],report['stop_test'],report['mass_change_cm3'],flush=True)
    save('clearance',report)
if __name__=='__main__':check()
