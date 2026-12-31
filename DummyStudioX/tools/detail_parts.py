"""仅用于展示的名义夹爪、舵机与相机细节。坐标、开口和光心来自现有模型。单位 mm。"""
import math
from collections import defaultdict
import numpy as np
import trimesh as tr
import mapbox_earcut as ears

def smooth(m, angle=42.):
    return tr.graph.smooth_shade(m,angle=math.radians(angle))

def rounded(poly, r, steps=6):
    p=np.asarray(poly,dtype=np.float64)
    if sum(a[0]*b[1]-b[0]*a[1] for a,b in zip(p,np.roll(p,-1,axis=0)))<0:
        p=p[::-1]
    if not r:
        return p
    pts=[]
    for i,c in enumerate(p):
        a,b=p[i-1]-c,p[(i+1)%len(p)]-c
        da,db=np.linalg.norm(a),np.linalg.norm(b)
        a,b=a/da,b/db
        h=math.acos(np.clip(a@b,-1.,1.))/2
        size=min(r,da*.46*math.tan(h),db*.46*math.tan(h))
        mid=(a+b)/np.linalg.norm(a+b)
        eye=mid*size/math.sin(h)
        start=a*size/math.tan(h)-eye
        end=b*size/math.tan(h)-eye
        phi=math.atan2(start[1],start[0])
        arc=(math.atan2(end[1],end[0])-phi+math.pi)%(2*math.pi)-math.pi
        for t in np.linspace(phi,phi+arc,steps+1):
            pts.append(c+eye+size*np.array([math.cos(t),math.sin(t)]))
    return np.asarray(pts)

def plate(poly,x0,x1,r=.85,edge=.3,axis="x",steps=6):
    """带真实倒圆和端部滚边的板，沿局部 x 或 z 拉伸。"""
    p=rounded(poly,r,steps)
    n=len(p)
    e=np.roll(p,-1,axis=0)-p
    e=e/np.linalg.norm(e,axis=1)[:,None]
    inward=np.column_stack([-e[:,1],e[:,0]])
    bis=inward+np.roll(inward,1,axis=0)
    bis=bis/np.maximum(.1,(bis*inward).sum(1)[:,None])
    edge=min(edge,(x1-x0)*.43)
    ts=np.linspace(0,math.pi/2,5)
    levels=[(x0+edge*(1-math.cos(t)),edge*(1-math.sin(t))) for t in ts]
    levels+=[(x1-edge*(1-math.cos(t)),edge*(1-math.sin(t))) for t in ts[::-1]]
    if not edge:levels=[(x0,0),(x1,0)]
    vertices=np.vstack([np.column_stack((np.full(n,x),p+bis*h)) for x,h in levels])
    faces=[]
    for k in range(len(levels)-1):
        for i in range(n):
            a=k*n+i;b=k*n+(i+1)%n
            faces.extend([(a,b,b+n),(a,b+n,a+n)])
    cap=ears.triangulate_float64(np.ascontiguousarray(p+bis*edge),np.array([n],dtype="uint32")).reshape(-1,3)
    for face in cap:
        faces.append(tuple(face[::-1]))
        faces.append(tuple(face+n*(len(levels)-1)))
    if axis=="z":vertices=vertices[:,[1,2,0]]
    return tr.Trimesh(vertices=vertices,faces=np.array(faces),process=False)

def box(size,at,r=0.,e=.12):
    if not r:return tr.creation.box(size).apply_translation(at)
    x,y,z=np.asarray(size)*.5
    return plate([(-x,-y),(x,-y),(x,y),(-x,y)],-z,z,r,min(e,r*.7),"z",4).apply_translation(at)

def lathe(profile,at,axis=(0,0,1),n=40,smooth_angle=36):
    mesh=tr.creation.revolve(np.asarray(profile,dtype=float),sections=n)
    mesh.apply_transform(tr.geometry.align_vectors([0,0,1],axis))
    mesh.apply_translation(at)
    return smooth(mesh,smooth_angle)

def rod(r,h,at,axis=(0,0,1),n=32,b=.12):
    z=h*.5
    b=min(b,h*.4,r*.2)
    return lathe([(0,-z),(r-b,-z),(r,-z+b),(r,z-b),(r-b,z),(0,z)],at,axis,n)

def ring(r0,r1,h,at,axis=(0,0,1),n=36):
    t=h*.5
    return lathe([(r0,-t),(r1,-t),(r1,t),(r0,t),(r0,-t)],at,axis,n)

def tool_meshes():
    sets=defaultdict(list)
    def add(name,shade,m,link="tcp",motion="",side=0):
        sets[(name,shade,link,motion,side)].append(m)
    def screw(at,axis=(1,0,0),r=2.45,motion="",side=0,link="tcp"):
        o=np.asarray(at,dtype=float);a=np.asarray(axis,dtype=float)
        def put(shade,obj):
            add("pin",shade,obj,link,motion,side)
        put("washer",rod(r*1.17,.45,o,axis,32))
        put("steel",lathe([(0,0),(r*.92,0),(r,.14),(r,.95),(r*.91,1.14),(0,1.14)],o+.18*a,axis,32))
        put("socket",rod(r*.54,.075,o+1.35*a,axis,6,0))
    # 连接盘、同心车纹、法兰压圈。
    add("adapter","metal",lathe([(0,0),(14.3,0),(15,.7),(15,6.8),(14,8),(0,8)],(0,0,0),n=96))
    for z in (1.5,5.5,6.15):
        add("flange_seam","washer",ring(14.93,15.08,.28,(0,0,z),n=96))
    for z in (2.5,3.5,4.5):add("flange_shine","steel",ring(14.98,15.04,.18,(0,0,z),n=96))

    palm=[(-24,8),(24,8),(31,30),(34,52),(32,62),(26,66),(-26,66),(-32,62),(-34,52),(-31,30)]
    add("palm","pla",plate(palm,-8.95,9.,2.,.72))
    inset=[(-22,10),(22,10),(29,31),(31,47),(27,54),(18,56),(-18,56),(-27,54),(-31,47),(-29,31)]
    add("palm-lid","case",plate(inset,-9.38,-8.82,1.4,.18))
    for y in (-18,18):
        screw((-9.4,y,16),(-1,0,0),r=1.75)
        screw((9,y,16),(1,0,0),r=1.75)
    # 盖板散热槽，边缘倒圆。
    for h in range(5):
        z=23.5+h*3.45
        w=12+h*.85
        add("cooling","socket",plate([(-w,z-.83),(w,z-.83),(w,z+.83),(-w,z+.83)],-9.5,-9.32,.78,.07,steps=4))
    add("servo","servo",box((22,20,40),(20,0,38),1.5,.6))
    add("servo-mount","case",box((3,20,54),(10.5,0,38),1.1,.4))
    for z in (20.3,48.2,56.3):
        add("servo-seal","washer",box((22.12,20.12,.5),(20,0,z),1.52,.12))
    for side in (-1,1):
        for y in (-6,6):
            screw((12.05,y,38+23.4*side),(1,0,0),r=1.48)
    for j in range(6):
        add("servo-fin","case",box((.5,15,.8),(31,0,26+j*2.6),.16,.08))
    # 两侧摆杆、销轴与指尖按 workbench/gripper_model.py 的原始铰点运动。
    for side in (-1,1):
        for j,(y,z) in enumerate(((28.,58.),(18.,50.))):
            sx=1 if j==0 else -1
            x0,x1=(9.,13.) if j==0 else (-13.,-9.)
            w=4 if j==0 else 3.5
            shape=[(-w,-w),(w,-w),(w,45+w),(-w,45+w)]
            add("swing","case",plate(shape,x0,x1,w-.04,.46,steps=9),motion=f"bar{j}",side=side)
            add("swing-rib","arm_edge",plate([(-1.9,5),(1.9,5),(1.9,40),(-1.9,40)],min(13.18*sx,12.8*sx),
                  max(13.18*sx,12.8*sx),1.7,.14),motion=f"bar{j}",side=side)
            screw((sx*13.12,side*y,z),(sx,0,0),r=2.28)
            screw((sx*13.12,0 if j==0 else -10*side,0 if j==0 else -8),(sx,0,0),r=2.3,motion="finger",side=side)
            add("hinge","metal",rod(1.68,25.5,(0,0 if j==0 else -10*side,0 if j==0 else -8),(1,0,0),24),motion="finger",side=side)
        def mirror(shape):return [(side*y,z) for y,z in shape]
        body=mirror([(-12.5,-12),(3,-12),(3,18),(2,24),(-.5,29.5),(-4.5,34),(-9,37),(-12.5,37)])
        add("finger","pla",plate(body,-12,12,1.15,.65),motion="finger",side=side)
        pad=mirror([(-15.4,4),(-12.4,4),(-12.4,36),(-15.4,36)])
        add("pad","pad",plate(pad,-10,10,.65,.3),motion="finger",side=side)
        for z in np.linspace(5.,35.,16):
            add("pad-tread","rubber",box((19,.28,.58),(0,-15.36*side,z),.09,.04),motion="finger",side=side)
        for x in (-1,1):
            # 压铸外缘与把手面之间的材料差异。
            cover=mirror([(-10.8,5),(1.4,5),(.4,22),(-2.8,29),(-8,34),(-10.8,34)])
            add("finger-inset","case",plate(cover,min(x*11.8,x*12.18),max(x*11.8,x*12.18),1.1,.12),motion="finger",side=side)
            for z in [10.,25.5]:
                screw((x*12.18,-6.3*side,z),(x,0,0),1.36,"finger",side)
    for (name,shade,link,motion,side),meshes in sets.items():
        yield name,shade,link,motion,side,tr.util.concatenate(meshes)


def camera_meshes():
    """展示用 K230。以原有光心为原点，光轴 +Z。保留板厚、孔位及芯片外形尺寸。"""
    buckets=defaultdict(list)
    def put(shade,m):
        buckets[shade].append(m)
    def boardbox(mat,x,y,z,sx,sy,sz,r=.0):
        put(mat,box((sx,sy,sz),(x-42,y-4.5,z+sz*.5),r,.09))
    def disk(shade,r,h,x,y,z):
        put(shade,rod(r,h,(x-42,y-4.5,z),n=48,b=.07))
    boardbox("pcb_black",42.5,28,-7.60,85,56,1.6,2.3)
    # 阻焊面、沉金环、金属化过孔，六处安装孔的中心沿用原数据。
    for x,y in [(3,2.5),(82,2.5),(19.5,45.5),(66,45.5),(3,53.5),(82,53.5)]:
        for z in (-5.93,-7.66):
            put("gold",ring(1.48,2.36,.11,(x-42,y-4.5,z)))
            disk("socket",1.47,.09,x,y,z)
            put("metal",ring(1.3,1.47,.125,(x-42,y-4.5,z)))
    # 镜头、镜筒、压圈及柔性排线。
    boardbox("case",42,4.5,-6,8.5,8.5,2.5,.55)
    disk("plastic_black",3.65,3.35,42,4.5,-1.89)
    for z in [-2.9,-2.43,-1.96,-1.49]:
        put("washer",ring(3.62,3.78,.22,(0,0,z),n=54))
    put("metal",ring(2.54,3.53,.36,(0,0,-.15),n=62))
    disk("lens",2.55,.31,42,4.5,.07)
    disk("lens_inner",1.71,.23,42,4.5,.2)
    boardbox("flex_orange",42,11.5,-6,6.5,8,.3,.16)
    for i in range(11):
        boardbox("gold",39.5+.5*i,11.8,-5.69,.16,6.8,.03)
    for x,y,width in [(23.,2.6,15.),(61.,2.6,15.),(42.,17.,12.)]:
        boardbox("connector_white",x,y,-6,width,3.3,1.43,.28)
        boardbox("socket",x,y+.66,-4.58,width-.5,1.2,.34)
        for dx in np.arange(-width/2+.7,width/2-.3,.65):
            boardbox("gold",x+dx,y+1.9,-6,.28,.65,.32)
    for x,y,w,h,c in [(57.,27.5,13,13,"plastic_black"),(42.,27.,11,10,"plastic_black"),(29,42,11,11,"module_green")]:
        boardbox(c,x,y,-6,w,h,1.18,.42)
        boardbox("case",x,y,-4.83,w-.76,h-.76,.09,.29)
        disk("silver",.36,.05,x-w*.34,y-h*.34,-4.7)
        for d in [-1,1]:
            boardbox("arm_edge",x+w*d*.56,y,-6,.5,h,.38)
    # HDMI、RJ45、音频座和两只 Type-C 插座。
    for x,y,sx,sy,sz,mat in [(3.5,17,10.4,15,5.3,"bronze"),(5.5,32,14.6,14.5,12.3,"steel"),
                             (82.5,15,7.2,9,3.15,"silver"),(82.5,43,7.2,9,3.15,"silver")]:
        side=1 if x>42 else -1
        end=x+side*sx*.5
        boardbox(mat,x,y,-6,sx,sy,sz,.55)
        boardbox("socket",end+.04*side,y,-5.55,.14,sy-1.5,sz-.9)
        for i in range(8):
            boardbox("gold",end+.15*side,y+(i-3.5)*.77,-5.38,.2,.26,.42)
        if side>0:boardbox("washer",end+.13,y,-4.63,.15,sy-2,.55)
    put("washer",rod(3.2,12.,(-40.,40.,-2.8),(1,0,0),44))
    put("gold",ring(1.8,3.1,.34,(-46.05,40.,-2.8),(1,0,0),40))
    # 实体双排插针，背面的焊点与插针逐个对应。
    boardbox("case",54,52.5,-6,51,4.9,4.75,.38)
    for i in range(20):
        for y in (51.23,53.77):
            cx=54+(i-9.5)*2.54
            boardbox("gold",cx,y,-1.25,.62,.62,4.3)
            put("silver",rod(.68,.3,(cx-42,y-4.5,-7.73),n=12,b=.1))
    # 小型无源器件只用于视觉尺度，非真实 PCB 网络或生产资料。
    for row,(x,y,count) in enumerate([(16,11,11),(19,15,9),(37,35,14),(59,38,7),(68,9,5),(61,17,7),(19,25,7),(36,43,10)]):
        for i in range(count):
            u=x+i*1.7
            mat="ceramic" if (i+row)%3 else "case"
            boardbox(mat,u,y,-6,.83,1.5,.52)
            for d in (-.71,.71):boardbox("silver",u,y+d,-6,.87,.26,.54)
    for mat,meshes in buckets.items():
        yield "camera_"+mat,mat,"k230_camera_optical","",0,tr.util.concatenate(meshes)
