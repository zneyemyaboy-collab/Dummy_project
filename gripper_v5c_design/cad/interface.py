"""Reconstruct the Mini8 input on a second unit from the existing J5 component.
Coordinates are X = opening, Y = depth, Z away from the arm. mm. Z0 at output.
"""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent/'base'))
from reuse import *
from into_arm import tf
SPACER=5.60
MOUNT=27.50+SPACER
SPAN=66.0
FLANGE=ring(6.50,(90,210,330))
BASE_BOLTS=ring(18.75,(-45,135))
# sRGB colors
graphite=(.178,.202,.231)
black=(.09,.108,.127)
silver=(.675,.715,.762)
iron=(.329,.371,.421)
scarlet=(.838,.105,.114)
soft=(.104,.118,.128)
accent=(.805,.83,.855)
pcb=(.066,.256,.21)
steel=(.474,.545,.595)
rubber=(.088,.095,.105)
@lru_cache(None)
def _bolt(r,R,h,L,cs):
 # Thread envelopes = nominal minor diameter. Socket is schematic for wrench access.
 a=fuse(cyl(r,-L,-h if cs else 0.),cone(r,R,-h,0.) if cs else cyl(R,0.,h))
 z=0. if cs else h
 size=1.3 if R<2.1 else 1.5 if R<2.52 else 2. if cs else 2.5
 key=cq.Workplane('XY').polygon(6,size/math.cos(math.pi/6)).extrude(h).translate((0,0,z-h*.58)).val()
 return cut(a,key)
def screw(x,y,z,t,L,r1,r2,h,cs=False,reverse=False):
 a=_bolt(r1,r2,h,L,cs)
 if t<0:a=a.rotate((0,0,0),(1,0,0),180)
 return shift(a,x,y,z)
def axis_x(r,x,X,y,z):
 return cq.Solid.makeCylinder(r,X-x,cq.Vector(x,y,z),cq.Vector(1,0,0))
def axis_y(r,y,Y,x,z):
 return cq.Solid.makeCylinder(r,Y-y,cq.Vector(x,y,z),cq.Vector(0,1,0))
def cone_y(r,R,y,Y,x,z):
 return cq.Solid.makeCone(r,R,Y-y,cq.Vector(x,y,z),cq.Vector(0,1,0))
def swing(a,x,z,d):
 return a.rotate((x,0,z),(x,1,z),d)
def facing(a):
 return a.rotate((0,0,0),(1,0,0),90)
def xzbox(x,X,z,Z,y,Y,r=0):
 return facing(box(x,X,z,Z,-Y,-y,r))
def xzslot(x,z,y,Y,w,l,deg=90):
 return facing(slot(x,z,-Y,w,l,-y,deg))
def turn(a,d,x=0,y=0):
 return a.rotate((x,y,0),(x,y,1),d)
def sym(a,plane='YZ'):
 return a.mirror(plane)
def pair(a):return [a,sym(a)]
def trim(a,z,t):
 ed=[e for e in a.Edges() if max(abs(getattr(e.BoundingBox(),k)-z) for k in ('zmin','zmax'))<.0001]
 return a.fillet(t,ed)
def mirror_y(a):return a.mirror('XZ')
def qround(a):
 return tuple(round(float(i),4) for i in a)
def write(n,j):
 (ROOT/'reports'/n).write_text(json.dumps(j,ensure_ascii=False,indent=2,default=float),encoding='utf-8')
@lru_cache(None)
def j6parts():
 mat=old.invert(tf())
 return tuple(old.xform(old.load_brep(str(old.BASE/(n+'.brep'))),mat) for n in ['motor','housing'])
@lru_cache(None)
def mini():
 shp=old.load_brep(str(old.BASE/'mini8.brep'))
 o=np.array([-584.27,16.52,168.48])
 a=np.array([[0,1,0],[0,0,-1],[-1,0,0]],float)
 u=math.radians(15.0)
 r=np.array([[math.cos(u),-math.sin(u),0],[math.sin(u),math.cos(u),0],[0,0,1]])@a
 m=old.xform(shp,np.column_stack((r,-r@o)))
 for f in m.Faces():
  if f.geomType()=='CYLINDER':
   c=f._geomAdaptor().Cylinder()
   if abs(c.Radius()-2.5)<.0001 and abs(c.Axis().Direction().Z())>.999:
    x,y,_=c.Location().Coord()
    if abs(x)+abs(y)<.05:return shift(m,-x,-y,-m.BoundingBox().zmax)
 raise ValueError('Mini8 axis')
@lru_cache(None)
def spacer():
 z=-MOUNT
 b=box(-16.6,16.6,-16.6,16.6,z,-27.5,2.2)
 b=fuse(b,cyl(13,z-1.65,z))
 b=cut(b,cyl(10.75,z-2,-26),cyl(13.02,-29.25,-27))
 return cut(b,*insert_holes(BASE_BOLTS,1.8,z-1,-27))
def output_mount(b):
 # 4 mm base. Ø8.94 pilot on Ø9 register. Countersunk through holes.
 b=fuse(b,cyl(4.47,-2.4,0))
 tools=[cyl(1.5,-3,5)]
 for x,y in FLANGE:
  tools += [cyl(1.65,-.1,4.1,x,y),cone(1.65,3.2,2.45,4,x,y)]
 return cut(b,*tools)
def common():
 parts={'00-Pilot56':(spacer(),iron),'REF-Mini8-50':(mini(),silver)}
 for i,(x,y) in enumerate(BASE_BOLTS):
  parts['HW-J6-'+str(i)]=(screw(x,y,-22,1,16,1.22,2.75,3),black)
 for i,(x,y) in enumerate(FLANGE):
  parts['HW-Flange-'+str(i)]=(screw(x,y,4,1,10,1.21,3,1.5,True),black)
 return parts
def items_bounds(d):
 pairs=list(zip(*(bounds(a[0]) for a in d.values())))
 return [round((min if i%2==0 else max)(q),4) for i,q in enumerate(pairs)]
def dimensions(d):
 b=items_bounds(d);return qround(np.array(b[1::2])-np.array(b[::2]))
def collisions(d,cond=None,eps=.0005,show=True):
 b={k:np.array(bounds(v[0])) for k,v in d.items()}
 hit=[];cnt=0
 for i,j in combinations(d,2):
  if cond and not cond(i,j):continue
  if min(np.minimum(b[i][1::2],b[j][1::2])-np.maximum(b[i][::2],b[j][::2]))<1e-4:continue
  v=overlap(d[i][0],d[j][0]);cnt+=1
  if v>eps:
   hit.append([i,j,round(v,6)])
   if show:print('collision',hit[-1],flush=True)
 return hit,cnt
if __name__=='__main__':
 p=common()
 p.update(dict(zip(['motor','body'],[(s,iron) for s in j6parts()])))
 for n,(s,c) in p.items():print(n,bounds(s),round(s.Volume(),2))
 for i,s in enumerate(mini().Solids()):print('m',i,bounds(s),round(s.Volume(),2))
 print('tf',tf())
 for v in [0.,5.6]:
  print('spacer',v,'interference',*[overlap(shift(mini(),0,0,v-5.6),s) for s in j6parts()])
 print(collisions(p,lambda i,j:j!='body' or i!='motor'))
