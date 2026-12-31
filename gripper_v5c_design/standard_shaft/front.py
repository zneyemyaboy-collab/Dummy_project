"""Stock-shaft B gripper candidate. Reuse existing native B solids without changing them.
All coordinates in mm in the local Mini8 output system, Z towards the fingertips.
The rear plate is a reference envelope, not production data for a supplier's screw terminals.
"""
import os,sys,json,math,hashlib,time
from pathlib import Path
HERE=Path(__file__).resolve().parent
BASE=HERE.parent
sys.path.insert(0,str(BASE/'cad'))
from model import B,load,cq,bounds,box,cyl,cone,axis_x,axis_y,cut,fuse,rot,shift,overlap,insert_holes,slot,iron,steel,black,silver,graphite,screw,turn,collisions
from publish import stepcheck,stl,assembly
from functools import lru_cache
from itertools import combinations
import numpy as np
OUT=HERE/'output'
WORK=BASE/'work'/'standard_shaft'
for q in [OUT,WORK,OUT/'parts',OUT/'fit-stl',OUT/'views']:q.mkdir(parents=True,exist_ok=True)
DZ=.5                     # motor 30.50 rather than previous envelope of 30.00
M=B.MOTOR+DZ              # Z = 50.10 mounting face
S=20.50                    # shaft length from motor mounting face
SD=10.20                   # flat length assumed only, confirm with calipers
LAND=3.25                  # 6.50 dia through relief 
OFFSET=12.50               # jaw block centre at nominal zero
XL=4.0; XR=54.0
END=10.; PITCH=15.; HOLES=[XL+END+i*PITCH for i in range(3)]
STOP_X,STOP_Y=52.30,8.10
FLIP=(B.GEAR1-(B.FACE+.22))-(B.GEAR1-B.GEAR0) # 4.23
RACK0=57.75-FLIP; RACK1=63.55-FLIP
assert abs(FLIP-4.23)<1e-7 and abs(XR-HOLES[-1]-END)<1e-7
def reverse_gear(o):
    # 180 degrees around the Y axis at the middle of B05. D flat stays on +Y.
    z=(B.GEAR1+B.FACE+.22)*.5
    return o.rotate((0,0,z),(0,1,z),180)
def plate():
    # Original shoulder pattern. Central screw deleted, no hole in a hardened guide.
    a=box(-54,54,-5.85,5.85,B.LOW,B.DECK,1.45)
    w=box(-8.64,5.45,2.7,16.28,B.LOW,B.DECK,1.05)
    lug=box(48.35,54,-10.35,-2.8,B.LOW,B.DECK,1.18)
    a=fuse(a,w,rot(w),lug,rot(lug))
    a=cut(a,cyl(LAND,B.LOW-.2,B.DECK+.2))
    for x,y in B.POST:
        a=cut(a,cyl(1.36,B.LOW-.1,B.DECK+.1,x,y),cone(1.36,2.55,B.DECK-1.19,B.DECK,x,y))
    for u in [1,-1]:
        for x in HOLES:a=cut(a,cyl(.83,B.LOW-.1,B.DECK+.1,x*u,0))
        for y in [-4.2,4.2]:
            a=cut(a,slot(31*u,y,B.LOW-.1,1.54,32.,B.DECK+.1,0))
        a=cut(a,cyl(.984,B.LOW-.1,B.DECK+.1,u*STOP_X,-u*STOP_Y))
    return a
def guide():
    a=box(XL,XR,-2.5,2.5,B.DECK,B.DECK+3.6,.23)
    for x in HOLES:a=cut(a,cyl(1.2,B.DECK-.1,B.DECK+3.7,x,0),cyl(1.80,B.DECK+.80,B.DECK+3.7,x,0))
    for u in [-1,1]:a=cut(a,axis_x(.44,XL-.1,XR+.1,2.51*u,B.DECK+2.23))
    return a
def rack():
    # Keep the involute XY contour fixed. Move only its working band to match the flipped pinion.
    # At the zero-gap datum, the signed rack travel is -16.5 mm.
    points=[(x-16.5,y) for x,y in B.B_rack()]
    teeth=cq.Workplane('XY').polyline(points).close().extrude(RACK1-RACK0).translate((0,0,RACK0)).val()
    tail=box(3.70,16.0,6.92,10.5,RACK0,RACK1,.35)
    rib=box(6.15,16.0,6.92,10.5,RACK1-1.05,B.BASE,.42)
    a=fuse(teeth,tail,rib)
    for x in (8.10,11.85):a=cut(a,cyl(.83,B.BASE-7,B.BASE+.1,x,8.73))
    return a
def saddle():
    a=box(.56,18.1,-10.85,10.85,B.BASE,B.TOP,1.43)
    for x,y in [(OFFSET,-4),(OFFSET,4),(8.1,8.73),(11.85,8.73)]:
        a=cut(a,cyl(1.075,B.BASE-.2,B.TOP+.2,x,y),cone(1.075,1.84,B.TOP-.765,B.TOP,x,y))
    for x,y in B.BOSS:
        a=cut(a,cyl(1.075,B.BASE-.2,B.TOP+.1,x,y),cone(1.94,1.075,B.BASE,B.BASE+.865,x,y))
    return a
def shaft(L=S,flat=SD):
    return cut(cyl(2.5,M-.2,M+L),box(-3.,3.,2.,4.,M+L-flat,M+L+.1))
def save(n,v):
    (WORK/(n+'.json')).write_text(json.dumps(v,indent=2,ensure_ascii=False,default=float),'utf8')
@lru_cache(None)
def design():
    old=load('B')
    parts={}
    for n,(x,c)in old.items():
        if n.startswith(('B07-','B08-','B09-','REF-Rail','HW-Rail','HW-Stop','HW-Face-','REF-2830-Shaft','REF-2830-Core')):continue
        if n.startswith(('B05-','HW-Grub')):x=reverse_gear(x)
        if n.startswith(('REF-MGN05C','HW-Saddle-0-','HW-Saddle-1-')):x=shift(x,(1 if n.endswith('-R')else -1)*(OFFSET-B.OFFSET))
        if n.startswith(('B04','B05','B06','B10','B11','HW-Stem','HW-Grub','HW-Blade','IN-Blade','HW-Saddle','REF-2830-Nose','REF-MGN')):x=shift(x,0,0,DZ)
        parts[n]=(x,c)
    # Body length change is assigned to the stator pack. Rear reference envelope unchanged.
    core=box(-14.1,14.1,-14.1,14.1,24.6,M-5,2.8)
    parts['REF-2830-Core']=(cut(core,*insert_holes(B.HOLES,1.06,24.5,M-4.9)),black)
    parts['REF-2830-Shaft']=(shaft(),silver)
    for j,(x,y)in enumerate(B.HOLES):
        # 6 mm trial screw enters by 2.65 mm. Strength and real thread depth are not inferred here.
        parts[f'HW-Face-{j}']=(screw(x,y,B.FACE+DZ,1,6.,1.024,2.32,1.18,True),black)
    parts['B07-Dual']=(shift(plate(),0,0,DZ),silver)
    for kind,item,col in [('B08-Dual',rack(),black),('B09-Dual',saddle(),iron),('REF-Rail5x50',guide(),steel)]:
        solid=shift(item,0 if kind.startswith('REF')else 16.5,0,DZ)
        parts[kind+'-R']=(solid,col);parts[kind+'-L']=(rot(solid),col)
    for sign in [-1,1]:
        parts['HW-Stop'+str(sign)]=(cyl(.980,B.LOW+DZ+.1,B.TOP+DZ-.5,STOP_X*sign,-STOP_Y*sign),iron)
        for j,x in enumerate(HOLES):
            parts[f'HW-Rail-{sign}_{j}']=(screw(x*sign,0,B.DECK+DZ+.8,1,4,.81,1.71,1.92),iron)
    assert len(parts)==99
    return parts
def parts_at(p,g=33,L=S,flat=SD):
    out={};angle=-math.degrees((g-33.)/12)
    for n,(s,c) in p.items():
        if n=='REF-2830-Shaft' and (L!=S or flat!=SD):s=shaft(L,flat)
        group=B.motion(n)
        if group=='pinion':s=turn(s,angle)
        elif group.startswith('jaw'):s=shift(s,(1 if n.endswith('-R')else -1)*(g-33)*.5)
        out[n]=(s,c)
    return out
def cache(p):
    meta={}
    for n,(s,c) in p.items():
        if not s.isValid():raise ValueError('invalid '+n)
        assert len(s.Solids())==(32 if n=='REF-Mini8-50' else 1),n
        meta[n]={'bounds':bounds(s),'mm3':s.Volume(),'color':c,'group':B.motion(n)}
        s.exportBrep(str(WORK/(n+'.brep')))
    save('model',meta)
def cached():
    return {n:(cq.Shape.importBrep(str(WORK/(n+'.brep'))),tuple(row['color']))for n,row in json.loads((WORK/'model.json').read_text('utf8')).items()}
def smoke():
    p=design()
    print('assembly',len(p),'new solids',flush=True)
    for k in ['B07-Dual','B08-Dual-R','B09-Dual-R','B05-Pinion','HW-Grub','REF-2830-Shaft','REF-Rail5x50-R','REF-MGN05C-R','HW-Stop1','B10-Blade-R']:
        print(k,bounds(p[k][0]),flush=True)
    cache(p)
    pick=lambda n:n.startswith(('B07','B08','B09','B05','REF-2830-','REF-Rail','HW-Grub','HW-Rail','HW-Face','HW-Stop','REF-MGN','HW-Saddle'))
    hits,ct=collisions(p,lambda a,b:pick(a)or pick(b))
    print('initial test',ct,hits[:10],flush=True)
    save('first_check',dict(candidate_pairs=ct,intersections=hits))
    assert not hits
if __name__=='__main__':smoke()
