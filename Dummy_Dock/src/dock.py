"""Dummy Dock D1, mechanical concept only. Distances are mm, angles are deg.
This file produces review geometry only. No live IO and no control code."""
from source import ROOT,PROJECT,WORK,OUT,shape,parts
from kin import *
import cadquery as cq
from facecloud import mesh
from dataclasses import dataclass
from pathlib import Path
import json,math,os
# Review pose only, inside both travel limits. The old motion program cannot use it.
BETA=float(os.getenv('DOCK_MARGIN','1.0'))
assert 0.0<=BETA<=1.5
qpark=rest.copy();qpark[1]+=BETA;qpark[2]-=BETA
H0=mats(rest)[3][:3,3]
H=mats(qpark)[3][:3,3]
DT=15.+BETA
FLOOR=-24.50
x0=-108.;y0=-20.
UWRIST=33.706535117738
SALT='#b9c6cf'; COAL='#344552'; TEAL='#008c84'; SAND='#e8ae49'; BLUE='#2669b4'; STEEL='#778693'; MINT='#a8e6df'; WHITE='#eef8ff'; RED='#df5836'
def xyz(x,y,z):return (float(x),float(y),float(z))
def box(x,y,z,a,b,c,r=0):
    v=cq.Workplane('XY',origin=(x,y,z)).box(a,b,c,centered=(True,True,False))
    if r:v=v.edges('|Z').fillet(r)
    return v.val()
def cyl(x,y,z,d,h):
    return cq.Solid.makeCylinder(d/2,h,xyz(x,y,z))
def slot(x,y,z,length,d,h,angle=0):
    return cq.Workplane('XY',origin=(x,y,z)).slot2D(length,d,angle).extrude(h).val()
def yzprism(poly,lo,hi):
    # XZ section extruded along Y
    return cq.Workplane('XZ',origin=(0,hi,0)).polyline(poly).close().extrude(hi-lo).val()
def local(p,a=DT):
    return p.rotate((0,0,0),(0,1,0),a).translate(tuple(H))
def point(u,v,w,a=DT):
    return R.from_euler('y',a,degrees=True).apply([u,v,w])+H
def screws(body,points,z,d,length):
    for x,y in points:body=body.cut(cyl(x,y,z,d,length))
    return body
def head(name,x,y,base,d,height,key,rot=0):
    a=cyl(x,y,base,d,height)
    socket=cq.Workplane('XY',origin=(x,y,base+height*.40)).polygon(6,key*2/math.sqrt(3)).extrude(height*.72).val()
    return a.cut(socket)
def bolt_up(x,y,seat,diam,stem,hd,hh,key):
    return head('',x,y,seat,hd,hh,key).fuse(cyl(x,y,seat-stem,diam,stem))
@dataclass
class Part:
    name:str
    zone:str
    color:str
    geo:object
    attach:int=-1
    kind:str='metal'
    split:tuple=(0,0,0)
def layout():
    data=[]
    def add(n,group,col,body,attach=-1,kind='metal',split=(0,0,0)):
        assert not any(p.name==n for p in data)
        data.append(Part(n,group,col,body,attach,kind,split))
    def A(n,col,body,kind='metal',s=0):
        add(n,'A',col,body,-1,kind,(0,0,s))
    # A: independent bench foot, backed from below; does not raise the robot base.
    # Four attachment slots to the user's rigid platen. Central holes mount the tower.
    foot=box(x0,y0,FLOOR,64,56,8,5)
    for dx in [-25,25]:
        for dy in [-16,16]:
            foot=foot.cut(slot(x0+dx,y0+dy,FLOOR-1,14,5.5,10,90))
    seat=[(x0+i,y0) for i in (-10,10)]
    foot=screws(foot,seat,FLOOR-1,5.5,10)
    foot=screws(foot,seat,FLOOR-1,9.4,6.5)
    A('A01_Foot',COAL,foot)
    for i,(x,y) in enumerate(seat):
        A('A02_%d_M5x14'%(i+1),STEEL,bolt_up(x,y,-(FLOOR+5.5),4.97,14,8.5,5,4).rotate((0,y,0),(1,y,0),180),'fastener',-12)
    topseat=[(x0+i,y0+j) for i in (-11,11) for j in (-10,10)]
    post=box(x0,y0,-16.5,34,29,110,2)
    # Thru-relief in post below blind holes. Threaded areas are represented by minor diameters.
    for zz,hh in [(9,25),(44,25)]:
        cut=cq.Workplane('XZ',origin=(x0,0,zz+hh/2)).slot2D(hh,16,90).extrude(45).val()
        post=post.cut(cut)
    post=screws(post,seat,-17,4.2,16)
    post=screws(post,topseat,74.5,3.3,20)
    A('A03_Pillar',SALT,post,'metal',10)
    # Use ground spacer packs for fit-up. Replace by a single spacer when measured.
    pack=box(x0,y0,93.5,34,29,8.5,2)
    A('A04_Spacer_8p5',TEAL,screws(pack,topseat,93,4.5,10),'metal',23)
    # Working deck is parallel to the original J23 bearing plane. Pads stand 3 mm proud.
    def top(x,w=-26.5):
        return H[2]+w/math.cos(math.radians(DT))-(x-H[0])*math.tan(math.radians(DT))
    low=x0-22;high=x0+22
    wedge=yzprism([(low,102),(high,102),(high,top(high)),(low,top(low))],-35,-5)
    wedge=screws(wedge,topseat,101,4.5,50)
    wedge=screws(wedge,topseat,110,8.,40)
    # Two shallow, keyed seats keep the 6 mm contact strips centred on the 9 mm rail.
    # Nominal 0.10 mm side clearance. No allowance for uncontrolled adhesive thickness.
    for u0 in [-6.5,11.5]:
        wedge=wedge.cut(local(box(u0,-20,-27.30,7.2,6.2,1.25,1.0)))
    A('A05_AngleHead',COAL,wedge,'metal',32)
    for i,(x,y) in enumerate(topseat):
        A('A06_%d_M4x25'%(i+1),STEEL,bolt_up(x,y,110,3.97,25,7,4,3),'fastener',55)
    # u along J3->J2, v parallel to J2, w perpendicular to J23 metal face.
    for k,u0 in enumerate([-6.5,11.5]):
        A('A07_%d_HardPad'%(k+1),SAND,local(box(u0,-20,-27.3,7,6,3.8,1.05)),'wear',43)
    # Probe envelope only. Hard pads carry the static load, not the film.
    fsr=cyl(2.5,-20,-26.5,7.9,.30).fuse(box(2.5,-37.0,-26.5,6.4,34.0,.30)).clean()
    add('C01_FilmEnvelope','S',RED,local(fsr),-1,'sensor',(0,-10,50))
    add('C02_FlexButton','S',SAND,local(cyl(2.5,-20,-26.2,3.8,2.7)),-1,'wear',(0,-10,60))
    # Two distinct return levels. Coupled to a two-tone witness on J23, not an absolute encoder.
    add('C03_OptoCarrier','S',TEAL,local(box(19,-20,-26.5,7.5,9,1.,.5)),-1,'sensor',(9,0,42))
    for no,v in enumerate([-21.65,-18.35]):
        add('C04_%d_VCNT2020'%(no+1),'S',COAL,local(box(19,v,-25.5,2.5,2,.8)),-1,'sensor',(9,0,45))
        add('C05_%d_Datum'%(no+1),'S',WHITE if no==0 else '#14171f',local(box(19,v,-23.6,5.6,3.30,.10)),2,'target',(12,0,54))
    # B optional removable abutment referenced from a CNC-ed J23 top rail.
    # No drilling based on this file. Blind pilots in the separately exported review copy only.
    bpts=[(95.,20.),(103.,20.)]
    # Projection clears 42-40 motor. Keep narrow near roll axis.
    poly=[(91.5,15.6),(91.5,24.4),(118,24.4),(118,-2.0),(105,-2.),(105,12.6),(102,15.6)]
    bracket=cq.Workplane('XY',origin=(0,0,23.5)).polyline(poly).close().extrude(6.5).val()
    bracket=screws(bracket,bpts,22,3.35,9)
    bracket=screws(bracket,bpts,26.8,6.2,5)
    # Under the J5A web; this land is a design reference, not a shop measurement.
    def plane(u):return UWRIST/math.cos(math.radians(BETA))+u*math.tan(math.radians(BETA))
    shimH=1.5
    top1,top2=plane(106)-shimH,plane(117)-shimH
    bridge=yzprism([(106,29.5),(117,29.5),(117,top2),(106,top1)],-1.85,3.15)
    bracket=bracket.fuse(bridge).clean()
    add('B01_FoldStop','B',TEAL,local(bracket),2,'metal',(0,30,9))
    add('B02_Contact','B',SAND,local(yzprism([(106,top1),(117,top2),(117,top2+shimH),(106,top1+shimH)],-1.65,1.85)),2,'wear',(0,30,19))
    for no,(x,y) in enumerate(bpts):
        add('B03_%d_M3x10'%(no+1),'B',STEEL,local(bolt_up(x,y,26.8,2.98,10,5.5,3,2.5)),2,'fastener',(0,30,30))
    # Three micro daughtercard clearance reservations. Adhesive feet are fit-study datums only.
    # w positions are derived from original B-rep faces. Boards do not represent evaluation modules.
    for idx,attach,u0,v0,w0,ang,side,l,b,fl,fb in [
            (1,2,47,-20,-23.5,DT,-1,18,8,17,7),
            (2,4,112,8,UWRIST+37.,15,1,18,8,17,7),
            (3,5,173.2,-2,UWRIST+36.,15,1,8,18,4.6,17)]:
        def place(s):
            if side<0:s=s.rotate((0,0,0),(1,0,0),180)
            return local(s.translate((u0,v0,w0)),ang)
        offset=1.0 if idx==3 else 0.
        for sub,body,col in [
         ('Foot',box(offset,0,0,fl,fb,1.,.5),STEEL),
         ('PCB',box(0,0,1.,l,b,.8,.6),TEAL),
         ('IC',box(0,0,1.8,6,5.6,2.2,.4),COAL)]:
            add('T%d_%s'%(idx,sub),'T',col,place(body),attach,'sensor',(0,0,side*(15 if sub=='Foot' else 22 if sub=='PCB' else 30)))
    return data
def ab(s):
    b=s.BoundingBox()
    return np.array([b.xmin,b.ymin,b.zmin,b.xmax,b.ymax,b.zmax])
def export(parts,out):
    asm=cq.Assembly(name='Dummy_Dock_D1_review')
    for p in parts:
        c=tuple(int(p.color[i:i+2],16)/255 for i in (1,3,5))
        # CadQuery takes linear RGB floats.
        asm.add(p.geo,name=p.name,color=cq.Color(*(x**2.2 for x in c)))
    asm.save(str(out))
def build():
    print('q',qpark,'H',H,'targets A',point(2.5,-20,-23.5),'B',point(111.5,0.1,UWRIST,15))
    details=layout();print('parts',len(details))
    (WORK/'dock').mkdir(exist_ok=True)
    info=[]
    for p in details:
        assert p.geo.isValid() and len(p.geo.Solids())==1 and p.geo.Volume()>0,p.name
        bbox=ab(p.geo);v,t=mesh(p.geo)
        np.savez(WORK/'dock'/(p.name+'.npz'),v=v,t=t)
        p.geo.exportBrep(str(WORK/'dock'/(p.name+'.brep')))
        info.append(dict(name=p.name,zone=p.zone,color=p.color,attach=p.attach,kind=p.kind,box=bbox.tolist(),split=list(p.split),mm3=p.geo.Volume()))
    (WORK/'dock.json').write_text(json.dumps(dict(margin=BETA,pose=qpark.tolist(),center=H.tolist(),parts=info),indent=1),encoding='utf8')
    export(details,OUT/'D1-Dock-review.step')
    export([p for p in details if p.zone=='A' or p.zone=='S' and p.attach==-1],OUT/'A-Elbow-support.step')
    export([p for p in details if p.zone=='B'],OUT/'B-Fold-stop.step')
    print('Saved',flush=True)
if __name__=='__main__':build()
