"""Local, passive camera and software rendering checks for the new mechanism."""
from pathlib import Path
import json,sys,gzip,base64,math,csv,shutil
base=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(base/'tools'))
import scene as sc, fov
import numpy as np
from PIL import Image, ImageDraw,ImageFont
w=base/'work'/'standard_shaft';out=base/'standard_shaft/output'
for k in ('KB','arm'):
    if not (w/f'mesh{k}.json.gz').exists():shutil.copyfile(base/f'work/mesh{k}.json.gz',w/f'mesh{k}.json.gz')
sc.WORK=w
sc.get.cache_clear()
def scene(g=33,cam=False,arm=False,only=None):
    return sc.scene('B',g,cam,44,arm,only)
def optics():
    log=[];blocked=[];margins=[]
    for g in range(67):
        x=scene(g,True,False,lambda n:not n.startswith(('REF-Mini8','00-','HW-J6')))
        targets={n:[a,b,c+.5]for n,(a,b,c)in fov.targets('B',g).items()}
        samples=[[a,b,c+.5]for a,b,c in fov.corners('B',g)]
        pt=list(targets.values())
        pix=fov.project(pt,44.)
        labels=fov.trace(x,sc.look(44.)[0],pt)
        edge=fov.project(samples,44.)
        margins.append([min(edge[:,0].min(),399-edge[:,0].max()),min(edge[:,1].min(),239-edge[:,1].max())])
        for n,(u,v),hit in zip(targets,pix,labels):
            if hit or not (0<=u<=399 and 0<=v<=239):blocked.append([n,g,hit])
            log.append([g,n,round(float(u),3),round(float(v),3),hit or ''])
    r={'openings':67,'rays':len(log),'minimum_pad_margins_px':[round(float(a),3)for a in np.array(margins).min(axis=0)],'angle':44.,'resolution':[400,240],'blocked':blocked}
    print('camera',str(r)[:237],flush=True)
    (w/'camera.json').write_text(json.dumps(r,indent=2),'utf8')
    with (out/'相机视线.csv').open('w',encoding='utf-8-sig',newline='')as f:
        v=csv.writer(f);v.writerow(['开度 mm','目标','u px','v px','遮挡']);v.writerows(log)
    assert len(blocked)==9 and all(g==0 and k.startswith('B11-Pad') for n,g,k in blocked) and min(r['minimum_pad_margins_px'])>0
    for g in (0,33,66):
        x=scene(g,True,False,lambda n:not n.startswith(('REF-Mini8','00-','HW-J6')))
        sc.bg(sc.render(x,size=(800,480),aa=1,lens=44.)).save(out/'views'/f'cam{g}.png')
def proj(elements,view=(1,-1.7,.8),up=(0,0,1),size=(920,800),margin=.88,aa=2):
    M=sc.orbit(view,up)
    xy=np.concatenate([v@M.T for v,t,c,y in elements.values()])
    m=xy.min(axis=0);n=xy.max(axis=0);mid=(n+m)*.5
    scale=min(size[0]/(n[0]-m[0]),size[1]/(n[1]-m[1]))*margin
    return sc.render(elements,size=size,scale=scale,cent=(mid@M),eye=view,up=up,aa=aa,ao=16)
def highlight(d):
    def shade(k,old):
        if 'Rail5' in k:return sc.vec([.12,.54,.59])
        if '2830-Shaft' in k:return sc.vec([.96,.42,.05])
        if 'B07-' in k:return sc.vec([.48,.58,.66])
        if 'B05-' in k:return sc.vec([.68,.44,.19])
        if 'HW-Grub'in k:return sc.vec([.98,.18,.11])
        return old
    return {k:(v,t,shade(k,c),r)for k,(v,t,c,r)in d.items()}
def render():
    vis=out/'views'
    # Top camera posture reuses original arm orientation; roll only the end-effector set.
    h=scene(33,False)
    sc.bg(proj(h,(.75,-1.64,.72),size=(970,1130)), '#F2F5F7').save(vis/'hand.png')
    c=scene(33,True,True)
    A=set(sc.get('arm'));rot=sc.matx(105)
    scene_arm={}
    for n,(v,t,col,r)in c.items():
        fixed=n in A or n.startswith(('HW-J6-','00-','REF-Mini8'))
        scene_arm[n]=(v@(rot if fixed else rot@sc.matz(180)).T,t,col,r)
    sc.bg(proj(scene_arm,(-1,-.7,.41),size=(1360,950),aa=1),'#F2F5F7').save(vis/'whole.png')
    for g in [0,33,66]:
        show=lambda n:n.startswith(('B07-','REF-Rail5','REF-2830-Shaft','HW-Stop','HW-Rail','REF-MGN05C','HW-Stem-'))
        face=highlight(scene(g,only=show))
        sc.bg(proj(face,(0,-.17,1.),up=(0,1,0),size=(1540,521),margin=.936),'#F2F5F7').save(vis/f'rail{g}.png')
    show=lambda n:n.startswith(('B04-','B05-','B06-','B07-','B08-','REF-Rail5','REF-2830-Shaft','HW-Stop','HW-Rail','REF-MGN05C','HW-Stem-','HW-Grub','HW-Face-','REF-2830-Nose'))
    d=highlight(scene(33,only=show))
    sc.bg(proj(d,(.54,-1,1.12),size=(1440,815)), '#F2F5F7').save(vis/'guide.png')
    z={n:(p+sc.vec([0,0,(18 if n.startswith(('REF-Rail5','REF-MGN','HW-Rail'))else 10 if n.startswith(('B07-','HW-Stem-','HW-Stop'))else 0)]),t,c,r)for n,(p,t,c,r)in d.items()}
    sc.bg(proj(z,(.7,-1.5,1.13),size=(1400,910)), '#F2F5F7').save(vis/'layers.png')
    show=lambda n:n.startswith(('B05-','B08-','REF-2830-Shaft','HW-Grub','B04','REF-2830-Nose'))
    z=highlight(scene(33,only=show))
    sc.bg(proj(z,(.2,-1.,.69),size=(1090,640)),'#F2F5F7').save(vis/'rack.png')
    print('images written',flush=True)
if __name__=='__main__':optics();render()
