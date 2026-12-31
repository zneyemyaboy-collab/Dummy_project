"""Dummy V2B 的本地运动学。角度用度，长度用毫米，臂的基座为参考系。"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

ASSETS = Path(__file__).resolve().parent / "assets"
MODEL = json.loads((ASSETS / "model.json").read_text(encoding="utf-8"))
LIMITS = np.asarray(MODEL["limits"])
PRESETS = MODEL["presets"]
JOINTS = [(j["parent"], j["child"], j["index"], np.asarray(j["origin"], float).reshape(4,4))
          for j in MODEL["joints"]]
FRAMES = ("tcp", "gripper_center")
IDENTITY = np.eye(4)
MAX_POINTS = 48
MAX_SAMPLES = 16000
MAX_VEL = 20.
MAX_ACC = 80.


def scalar(v, title, lo, hi):
    if isinstance(v, bool) or not isinstance(v, (int, float, np.number)) or not math.isfinite(v) or v < lo or v > hi:
        raise ValueError(f"{title}应在 {lo:g} 到 {hi:g} 之间")
    return float(v)


def vector(values, n, title, bound=10000.):
    if not isinstance(values, (list, tuple, np.ndarray)) or len(values) != n:
        raise ValueError(f"{title}应包含 {n} 个数值")
    return np.array([scalar(v, title, -bound, bound) for v in values])


def angles(values):
    q = vector(values, 6, "六轴关节角")
    for i in np.flatnonzero((q < LIMITS[:,0]-1.e-7) | (q > LIMITS[:,1]+1.e-7)):
        raise ValueError(f"J{i+1} 超出范围 {LIMITS[i,0]:g}° 至 {LIMITS[i,1]:g}°")
    return np.clip(q, LIMITS[:,0], LIMITS[:,1])


def waypoint(obj, i=0):
    if not isinstance(obj, dict):
        raise ValueError("点位格式有误")
    q = angles(obj.get("q"))
    gap = scalar(obj.get("gap",25), "夹爪开口", 0, 60)
    name = obj.get("name", f"点位 {i+1:02}")
    if not isinstance(name,str) or not name.strip() or len(name)>40:
        raise ValueError("点位名称需为 1 到 40 个字符")
    return dict(name=name.strip(), q=q.tolist(), gap=gap)


def boxes(items):
    if not isinstance(items,list) or len(items)>12:
        raise ValueError("最多支持 12 个长方体障碍物")
    result=[]
    for i,item in enumerate(items):
        if not isinstance(item,dict):
            raise ValueError("障碍物格式有误")
        name=item.get("name", f"方块 {i+1}")
        if not isinstance(name,str) or not name.strip() or len(name)>40:
            raise ValueError("障碍物名称无效")
        center=vector(item.get("center"),3,"障碍物中心",2000.)
        size=vector(item.get("size"),3,"障碍物尺寸",1500.)
        if min(size)<1:
            raise ValueError("障碍物边长必须至少为 1 毫米")
        result.append(dict(name=name.strip(),center=center.tolist(),size=size.tolist()))
    return result


def task(payload, minimum=2):
    if not isinstance(payload,dict):
        raise ValueError("参数格式有误")
    points=payload.get("points")
    if not isinstance(points,list) or not minimum <= len(points) <= MAX_POINTS:
        raise ValueError(f"请选择 {minimum} 到 {MAX_POINTS} 个点位")
    engine=payload.get("engine","local")
    if engine not in ("local","moveit"):
        raise ValueError("只支持离线插值或 MoveIt 2 规划")
    speed=scalar(payload.get("speed",15),"关节速度",1,MAX_VEL)
    return dict(points=[waypoint(p,i) for i,p in enumerate(points)], boxes=boxes(payload.get("boxes",[])),
                speed=speed,engine=engine)


def frames(q):
    out={"base": IDENTITY}
    for parent, child, i, base in JOINTS:
        t=out[parent] @ base
        if i>=0:
            c,s=math.cos(math.radians(q[i])),math.sin(math.radians(q[i]))
            x,y=t[:3,0].copy(),t[:3,1].copy()
            t[:3,0]=c*x+s*y
            t[:3,1]=-s*x+c*y
        out[child]=t
    return out


def rpy_matrix(rpy):
    r,p,y=map(math.radians,rpy)
    a,b,c,d,e,f=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
    return np.array([[e*c, e*d*b-f*a, e*d*a+f*b],
                     [f*c, f*d*b+e*a, f*d*a-e*b],
                     [-d,c*b,c*a]])


def as_rpy(r):
    h=math.hypot(r[0,0],r[1,0])
    angles_=(math.atan2(r[2,1],r[2,2]),math.atan2(-r[2,0],h),math.atan2(r[1,0],r[0,0])) if h>1.e-7 else (
        math.atan2(-r[1,2],r[1,1]),math.atan2(-r[2,0],h),0.)
    return np.rad2deg(angles_)


def pose(q,tool="gripper_center"):
    if tool not in FRAMES:
        raise ValueError("请指定夹爪中心或法兰")
    f=frames(angles(q))[tool]
    return dict(xyz=f[:3,3].round(6).tolist(), rpy=as_rpy(f[:3,:3]).round(6).tolist())


def rotation_error(r):
    v=np.array([r[2,1]-r[1,2],r[0,2]-r[2,0],r[1,0]-r[0,1]])*.5
    s=np.linalg.norm(v)
    a=math.atan2(s,(np.trace(r)-1)*.5)
    if s>1.e-7:
        return v*(a/s)
    if a<.001:
        return v
    # 180° 附近按最大特征值选转轴，避免把反向视为零误差。
    axis=np.linalg.eigh((r+r.T)*.5)[1][:,-1]
    return axis*(a if axis@v>=0 else -a)


def solve_ik(seed, xyz, rpy=None, tool="gripper_center", quick=False):
    """阻尼最小二乘，固定方向可选。拖拽只在当前分支上小步求解。"""
    if tool not in FRAMES:
        raise ValueError("控制点无效")
    start=angles(seed)
    target=vector(xyz,3,"目标坐标",2000)
    orientation=None if rpy is None else rpy_matrix(vector(rpy,3,"目标姿态",3600))
    if np.linalg.norm(target-[0,0,109])>510:
        raise ValueError("目标超出机械臂可达范围")
    tries=[start]
    if not quick:
        yaw=math.degrees(math.atan2(target[1],target[0]))
        tries+= [np.array([max(-169,min(yaw,169)),b,c,d,e,start[5]]) for b,c,d,e in
                 ((-12,95,0,50),(22,78,0,-25),(-32,136,40,55),(15,105,-90,25))]
    bias=90.
    for initial in tries:
        q=initial.copy()
        for _ in range(32 if quick else 86):
            chain=frames(q)
            f=chain[tool]
            dp=target-f[:3,3]
            dr=np.zeros(3) if orientation is None else rotation_error(orientation@f[:3,:3].T)
            pos_error,rot_error=float(np.linalg.norm(dp)),float(np.linalg.norm(dr))
            if pos_error<.025 and rot_error<.00035:
                return q.round(7).tolist()
            joints=[chain[f"link{i}"] for i in range(1,7)]
            axes=np.asarray([j[:3,2] for j in joints])
            points=np.asarray([j[:3,3] for j in joints])
            jac=np.cross(axes,f[:3,3]-points).T
            err=dp
            if orientation is not None:
                jac=np.vstack((jac,bias*axes.T))
                err=np.concatenate((dp,bias*dr))
            damping=min(12.,max(.45,np.linalg.norm(err)*.065))
            inv=np.linalg.solve(jac@jac.T+np.eye(len(err))*damping**2,err)
            step=np.rad2deg(jac.T@inv)
            step/=max(np.max(np.abs(step))/12.,1.)
            next_q=np.clip(q+step,LIMITS[:,0],LIMITS[:,1])
            if np.linalg.norm(next_q-q)<1.e-6:
                break
            q=next_q
    raise ValueError("当前方向或限位下未找到逆解，请挪近目标或解锁姿态")


def segment_seconds(a,b,speed):
    distance=max(abs(x-y) for x,y in zip(a["q"],b["q"]))
    # 五次曲线 s(t)=10t³-15t⁴+6t⁵，两端的速度和加速度均为零。
    return max(.25,1.875*distance/speed,math.sqrt(5.774*distance/MAX_ACC),
               1.875*abs(b["gap"]-a["gap"])/50.)


def interpolate(points,speed):
    rows=[]
    marks=[0.]
    for i,(a,b) in enumerate(zip(points,points[1:])):
        span=segment_seconds(a,b,speed)
        first=np.asarray([*a["q"],a["gap"]])
        delta=np.asarray([*b["q"],b["gap"]])-first
        n=max(12,math.ceil(max(abs(delta)) * 1.875),min(600,math.ceil(span*30)))
        if len(rows)+n+1>MAX_SAMPLES:
            raise ValueError("轨迹过长，请拆分示教序列")
        for k in range(1 if i else 0,n+1):
            t=k/n
            s=t*t*t*(10.+t*(-15.+6.*t))
            rows.append([round(marks[-1]+span*t,7),*(first+delta*s).round(7).tolist()])
        marks.append(marks[-1]+span)
    return dict(rows=rows,marks=[round(t,7) for t in marks],source="local")
