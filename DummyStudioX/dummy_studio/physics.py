"""离线接触实验。URDF 转动链与惯量、简化平移夹指、自由刚体方块。无导出或下发路径。"""
from __future__ import annotations
import json
from xml.etree import ElementTree as ET

import numpy as np
from .motion import ASSETS,JOINTS,LIMITS,MODEL,frames,solve_ik,scalar

GOAL=(195.,70.)
PAD_KG=.009
STEP=.002
CUBE=36.
CLOSE=28.
OPEN=54.
KNOTS=[0.,.35,1.95,2.58,4.18,6.12,7.72,8.35,9.95,10.3]
LABELS=["定位","下降","夹取","提升","平移","落放","松爪","撤离","复核"]

def locate(x,y):
    """合成针孔俯视图。给规划器的只有像素估计及已知的顶面高度。"""
    import cv2
    f=670.;cx=320.;cy=240.;h=480.;ox=190.
    im=np.full((480,640,3),(54,43,32),np.uint8)
    for u in range(0,640,40):cv2.line(im,(u,0),(u,479),(63,53,42),1)
    for v in range(0,480,40):cv2.line(im,(0,v),(639,v),(63,53,42),1)
    def points(z):
        return np.rint([[cx+(x+dx-ox)*f/(h-z),cy-(y+dy)*f/(h-z)] for dx,dy in
            ((-18.,18.),(18.,18.),(18.,-18.),(-18.,-18.))]).astype(np.int32)
    roof=points(CUBE)
    cv2.fillConvexPoly(im,cv2.convexHull(np.vstack([roof,points(0.)])),(125,92,30))
    cv2.fillConvexPoly(im,roof,(232,171,47))
    cv2.circle(im,(126,146),19,(55,152,242),-1)
    cv2.rectangle(im,(385,105),(426,141),(73,155,38),-1)
    noise=np.random.default_rng(621).normal(0,3,im.shape)
    im=np.clip(im.astype(float)+noise,0,255).astype(np.uint8)
    mask=cv2.inRange(im,np.array([190,120,0],np.uint8),np.array([255,216,99],np.uint8))
    n,_,stats,centers=cv2.connectedComponentsWithStats(mask,connectivity=8)
    candidates=[i for i in range(1,n) if 2100<stats[i,4]<3850]
    if len(candidates)!=1:raise ValueError("无法从合成图中唯一识别方块")
    u,v=centers[candidates[0]]
    observed=[float(ox+(u-cx)*(h-CUBE)/f),float((cy-v)*(h-CUBE)/f)]
    return dict(pixel=[float(u),float(v)],xy=observed,synthetic=True,opencv=cv2.__version__,
        error=round(float(np.linalg.norm(np.subtract(observed,(x,y)))),5),size=[640,480],
        bbox=stats[candidates[0],:4].tolist(),plane_z=CUBE,focal_px=f,center=[ox,0,h])

def values(seq):
    return " ".join(format(float(v),".12g") for v in seq)

def element(tag,parent,**attrs):
    return ET.SubElement(parent,tag,{k:values(v) if isinstance(v,(list,tuple,np.ndarray)) else str(v)
                                     for k,v in attrs.items()})

def split_wrist(mass,center,full):
    # 从原 link6 拆分中位开口下的双指。平行轴定理使中位的总质量、一阶矩、惯量保持一致。
    m=mass-2*PAD_KG
    cords=[np.array([0.,s*.02175,.1875]) for s in (-1,1)]
    c=(np.multiply(center,mass)-PAD_KG*sum(cords))/m
    xx,yy,zz,xy,xz,yz=full
    I=np.array([[xx,xy,xz],[xy,yy,yz],[xz,yz,zz]])
    def shift(r):
        return (r@r)*np.eye(3)-np.outer(r,r)
    axes=np.square([.024,.0185,.049])
    pad_I=PAD_KG*(sum(axes)-axes)/12.
    for p in cords:I-=np.diag(pad_I)+PAD_KG*shift(p-center)
    I-=m*shift(c-center)
    if min(np.linalg.eigvalsh(I))<=0:raise ValueError("简化夹指惯量不成立")
    return m,c,I[[0,1,2,0,0,1],[0,1,2,1,2,2]],pad_I

def model_xml(x,y,grams,mu):
    import mujoco as mj
    raw=json.loads((ASSETS/"inertials.json").read_text(encoding="utf8"))
    if raw["urdf_sha256"]!=MODEL["urdf"]:raise ValueError("动力学数据与当前机械臂模型不匹配")
    root=ET.Element("mujoco",model="Dummy V2B · virtual pickup")
    element("compiler",root,angle="radian",inertiafromgeom="false",balanceinertia="true",autolimits="true")
    element("option",root,timestep=STEP,gravity=[0,0,-9.81],integrator="implicitfast",cone="elliptic",
            impratio=15,iterations=50,tolerance="1e-10")
    assets=element("asset",root)
    world=element("worldbody",root)
    actuators=element("actuator",root)
    contact=element("contact",root)
    element("geom",world,type="plane",name="table",size=[.55,.55,.02],contype=2,conaffinity=4|8,solref=[.005,1])
    bodies={"base":element("body",world,name="base")}
    for parent,child,index,origin in JOINTS:
        if index<0:continue
        quat=np.empty(4)
        mj.mju_mat2Quat(quat,origin[:3,:3].flatten())
        link=element("body",bodies[parent],name=child,pos=origin[:3,3]/1000,quat=quat)
        bodies[child]=link
        j=f"j{index+1}"
        element("joint",link,name=j,type="hinge",axis="0 0 1",range=np.deg2rad(LIMITS[index]),
            armature=[.018,.015,.012,.005,.004,.003][index],damping=.3)
        element("position",actuators,joint=j,kp=[700,700,600,360,330,260][index],
            kv=[17,16,10,4,3,2][index],forcerange=[-10,10])
    with np.load(ASSETS/"hulls.npz",allow_pickle=False) as hulls:
        for k in hulls.files:
            if k in ("link6_2","link6_3"):continue
            name=k.split("_")[0]
            element("mesh",assets,name=k,vertex=hulls[k].ravel()/1000)
            element("geom",bodies[name],name=k,type="mesh",mesh=k,contype=1,
                    conaffinity=1|8|(0 if name in ("base","link1") else 2))
    for name,d in raw["links"].items():
        m,c,I=d["mass"],d["center"],d["full"]
        if name=="link6":m,c,I,padI=split_wrist(m,c,I)
        element("inertial",bodies[name],mass=m,pos=c,fullinertia=I)
    for a,b in MODEL["skip"]:
        if a in bodies and b in bodies:element("exclude",contact,body1=a,body2=b)
    for side,name in [(-1,"left"),(1,"right")]:
        body=element("body",bodies["link6"],name=name,pos=[0,.00925*side,.1875])
        element("inertial",body,pos=[0,0,0],mass=PAD_KG,diaginertia=padI)
        element("joint",body,name=name,type="slide",axis=[0,side,0],range=[0,.03],damping=.25)
        element("geom",body,name=name,type="box",size=[.012,.00925,.0245],contype=4,conaffinity=1|2|8,
               condim=4,friction=[mu,.001,.0001],solref=[.004,1])
        element("position",actuators,joint=name,kp=920,kv=4.8,forcerange=[-8,8])
        for other in ("link5","link4"):element("exclude",contact,body1=other,body2=name)
    cube=element("body",world,name="cube",pos=[x/1000,y/1000,.01801])
    element("freejoint",cube,name="free_cube")
    element("inertial",cube,pos=[0,0,0],mass=grams/1000,diaginertia=[grams/1000*.036**2/6]*3)
    element("geom",cube,name="block",type="box",size=[.018]*3,contype=8,conaffinity=1|2|4,
            condim=4,friction=[mu,.001,.0001],solref=[.004,1])
    return ET.tostring(root,encoding="unicode")

def clearance(x,y):
    # 延伸到工作区边缘时按完整运动链试解，给 J3 留至少 5°，不裁剪关节目标。
    for height in (101.,91.,81.,71.):
        try:
            q=solve_ik([0.,10.,120.,0.,50.,0.],[x,y,height],[180.,0.,180.])
        except ValueError:
            continue
        if q[2]>=LIMITS[2,0]+5.:return height
    raise ValueError("该位置未找到可用的垂直抓取高度，请将合成方块移近基座")

def reference(x,y,mode,top=None):
    if top is None:top=clearance(x,y)
    grip=OPEN if mode=="open" else CLOSE
    source=[x,y,top,OPEN]
    a=[x,y,21.,OPEN];b=[x,y,21.,grip];c=[x,y,top,grip]
    d=[*GOAL,top,grip];e=[*GOAL,21.,grip];f=[*GOAL,21.,OPEN];g=[*GOAL,top,OPEN]
    poses=np.array([source,source,a,b,c,d,e,f,g,g])
    def sample(t):
        idx=max(0,min(len(KNOTS)-2,int(np.searchsorted(KNOTS,t,side="right")-1)))
        u=(t-KNOTS[idx])/(KNOTS[idx+1]-KNOTS[idx])
        return poses[idx]+(poses[idx+1]-poses[idx])*(u*u*u*(10+u*(-15+6*u)))
    cmd=[]
    q=[0.,10.,120.,0.,50.,0.]
    prev=None
    for t in np.linspace(0,KNOTS[-1],round(KNOTS[-1]/.04)+1):
        p=sample(t)
        if prev is None or np.linalg.norm(p[:3]-prev)>.0001:
            q=solve_ik(q,p[:3],[180.,0.,180.])
            prev=p[:3]
        cmd.append([t,*q,p[3]])
    cmd=np.array(cmd)
    ts=np.linspace(0,KNOTS[-1],round(KNOTS[-1]/STEP)+1)
    return np.column_stack([np.interp(ts,cmd[:,0],col) for col in cmd[:,1:].T])

def experiment(opts):
    import mujoco as mj
    if set(opts)-{"x","y","grams","mode"}:raise ValueError("只能指定仿真方块位置、质量和实验组")
    x=scalar(opts.get("x",195),"X",158.,230.)
    y=scalar(opts.get("y",-55),"Y",-92.,-20.)
    grams=scalar(opts.get("grams",35),"虚拟方块质量",20.,120.)
    mode=opts.get("mode","grip")
    if mode not in ("grip","open","slip"):raise ValueError("未知的仿真对照组")
    mu=.012 if mode=="slip" else .9
    vision=locate(x,y)
    top=clearance(*vision["xy"])
    commands=reference(*vision["xy"],mode,top)
    xml=model_xml(x,y,grams,mu)
    m=mj.MjModel.from_xml_string(xml)
    data=mj.MjData(m)
    data.qpos[:6]=np.deg2rad(commands[0,:6])
    data.qpos[6:8]=OPEN/2000.
    mj.mj_forward(m,data)
    check=frames(commands[0,:6])["link6"]
    if not np.allclose(data.body("link6").xpos*1000,check[:3,3],atol=1e-5) or not np.allclose(
            data.body("link6").xmat.reshape(3,3),check[:3,:3],atol=1e-6):
        raise ValueError("动力学与运动学坐标系不符")
    rows=[];both=0;max_z=18.;peak=0.;unintended=set();max_grip=0.
    names=[m.geom(i).name for i in range(m.ngeom)]
    force=np.zeros(6)
    for i,c in enumerate(commands):
        t=i*STEP
        if i:
            # 只驱动六个转轴和两片夹指。自由方块的位姿和受力始终交给物理引擎。
            data.ctrl[:6]=np.deg2rad(c[:6])
            data.ctrl[6:8]=c[6]/2000
            data.qfrc_applied[:6]=data.qfrc_bias[:6]
            mj.mj_step(m,data)
        q=np.rad2deg(data.qpos[:6])
        pos=data.qpos[8:11]*1000
        normals=[0.,0.]
        for j,con in enumerate(data.contact):
            pair={names[con.geom1],names[con.geom2]}
            if "block" in pair and ("left" in pair or "right" in pair):
                mj.mj_contactForce(m,data,j,force)
                normals[int("right" in pair)]+=max(0.,float(force[0]))
            elif pair!={"block","table"}:unintended.add(" / ".join(sorted(pair)))
        if min(normals)>.05:both+=1
        max_grip=max(max_grip,*normals)
        max_z=max(float(pos[2]),max_z)
        peak=max(float(np.max(np.abs(q-c[:6]))),peak)
        if i%10==0:
            stage=min(len(LABELS)-1,int(np.searchsorted(KNOTS,t,side="right"))-1)
            rows.append([round(t,4),*np.round(np.r_[c[:6],q,c[6],data.qpos[6:8].sum()*1000,pos,
                                        data.qpos[11:15],normals],6).tolist(),stage])
    if any(w.number for w in data.warning) or not np.isfinite(rows).all():
        raise ValueError("动力学未收敛")
    error=float(np.linalg.norm(pos[:2]-GOAL))
    placed=error<4 and max_z-18>max(CUBE,.8*(top-21)) and abs(pos[2]-18)<.7 and not unintended and max(normals)<.05 and both*STEP>=2.
    return dict(engine="MuJoCo",version=mj.__version__,dt=STEP,steps=len(commands)-1,simulated=True,execution_allowed=False,
        mode=mode,start=[x,y],goal=list(GOAL),lift_goal=top-21.,grams=grams,friction=mu,side=CUBE,vision=vision,stages=LABELS,times=KNOTS,
        metrics=dict(placed=bool(placed),lift=round(max_z-18,4),error=round(error,4),peak=round(peak,4),
                     peak_N=round(max_grip,4),bilateral_ms=round(both*STEP*1000),unexpected=sorted(unintended)),
        rows=rows)
