"""REF 专用离线预检。保留路径，不改变任何物理驱动限制或启动标定。"""
from __future__ import annotations
import hashlib
import json
import math
from pathlib import Path

from .motion import ASSETS, PRESETS, LIMITS, MAX_SAMPLES, angles, task, interpolate, scalar, vector
from .collision import Scene
from .planner import validate_result
from .observation import actual_pose
from .refsim import ref_motion as driver
from .refsim.checks import bounds, delta_deg, in_range, NAMES, REST
from .refsim.ref_native import VMAX, AMAX, WATCHDOG_MS

SIMDIR=Path(__file__).resolve().parent/"refsim"
CAPS=dict(excursion=driver.MAX_EXCURSION,velocity=VMAX,acceleration=AMAX,duration=driver.MAX_DURATION,
          start=driver.START_TOL,period_ms=driver.PERIOD*1000,deadline_ms=driver.MAX_GAP*1000,
          watchdog_ms=WATCHDOG_MS,max_points=1000,goal=.25,path=2.,settle_s=2.,soft=2.)
LIMIT_LABELS=dict(excursion="相对起点位移",velocity="相邻点速度",acceleration="关节加速度",soft="流式软限位",
    hard="关节硬限位",duration="轨迹时长",count="轨迹点数",gripper="夹爪开口变化",collision="碰撞包络重叠",
    startup="起点偏离",unchanged="无有效位移",driver="驱动拒绝",unsupported="不支持的指令")
UNITS=dict(excursion="°",velocity="°/s",acceleration="°/s²",soft="°",hard="°",duration="s",count="点",
           gripper="mm",collision="",startup="°",unchanged="",driver="",unsupported="")

def fingerprint(data):
    raw=json.dumps(data,ensure_ascii=False,sort_keys=True,allow_nan=False,separators=(",",":")).encode("utf8")
    return hashlib.sha256(raw).hexdigest()[:24]

def at_rest_case():
    latest=json.loads((ASSETS/"bench_reference.json").read_text(encoding="utf-8"))
    return {**latest,**actual_pose(latest["q"]),"historical":True,"usable_as_start":False}

def make_fixture(key):
    """四条隔离样本只使用自带的虚拟输入，永不导入实时快照。"""
    if key=="moveit":
        fixture=json.loads((SIMDIR/"moveit_fixture.json").read_text(encoding="utf-8"))
        plan=driver.Plan.from_dict(fixture)
        rows=[[t,*q,25.] for t,q in zip(plan.times,plan.positions)]
        return rows,[],"MoveIt 六轴小行程"
    if key in ("cycle","fast"):
        a=[0,-22,98,-15,63,68]
        b=[2,-23.5,99.4,-14.1,62,69.8]
        c=[-1.6,-21,96.8,-15.9,63.8,66.5]
        pts=[dict(q=q,gap=25.) for q in (a,b,c,a)]
        data=interpolate(pts,3. if key=="cycle" else 15.)
        return data["rows"],[],"六轴往返" if key=="cycle" else "小行程超速样例"
    if key=="detour":
        record=json.loads((ASSETS/"detour.json").read_text(encoding="utf8"))
        req=task(record["request"])
        return validate_result(record["result"],req)["rows"],req["boxes"],"绕障记录"
    raise ValueError("未识别的检查来源")

def read_path(payload):
    key=payload.get("source","program")
    if key!="program":
        return make_fixture(key)
    request=task(payload.get("program"))
    if request["engine"]=="local":
        result=interpolate(request["points"],request["speed"])
        name="当前示教 · 本地插值"
    else:
        if not payload.get("plan"):
            raise ValueError("请先在示教页完成 MoveIt 规划，或选用自带的台架样例")
        result=validate_result(payload["plan"],request)
        name="当前示教 · MoveIt"
    return result["rows"],request["boxes"],name


def safe_rows(raw):
    if not isinstance(raw,list) or not 2<=len(raw)<=MAX_SAMPLES:
        raise ValueError("轨迹需要至少 2 个采样点，最多 16000 个点")
    rows=[]
    prev=-1.
    for r in raw:
        if not isinstance(r,list) or len(r)!=8:
            raise ValueError("每个采样点应包含秒、六轴角度和开口")
        t=scalar(r[0],"轨迹时间",0.,3600.)
        if (prev<0 and t!=0.) or (prev>=0 and t-prev<1.e-6):
            raise ValueError("轨迹须从 0 秒开始并以有效间隔递增")
        prev=t
        q=vector(r[1:7],6,"轨迹角度",1000)
        gap=scalar(r[7],"开口",0.,60.)
        rows.append([t,*q.tolist(),gap])
    return rows

def as_plan(rows):
    return driver.Plan.from_dict(dict(names=list(NAMES),seconds=[v[0] for v in rows],
        degrees=[v[1:7] for v in rows],path_deg=[CAPS["path"]]*6,goal_deg=[CAPS["goal"]]*6,settle_s=CAPS["settle_s"]))

def _num(v):return round(float(v),7) if v is not None else None

def scan(raw,obstacles,title="当前轨迹",*,timing=1.):
    rows=safe_rows(raw)
    if timing!=1.:
        rows=[[v[0]*timing,*v[1:]] for v in rows]
    t=[s[0] for s in rows]
    q=[s[1:7] for s in rows]
    groups={};last_hit={}
    def fail(kind,j,i,value=None,limit=None,detail="",moment=None,serial=None):
        when=t[i] if moment is None else moment
        key=(kind,j,detail if kind=="collision" else "")
        magnitude=abs(value) if value is not None else 0.
        item=groups.setdefault(key,dict(code=kind,axis=j+1 if j>=0 else None,label=LIMIT_LABELS[kind],
            unit=UNITS[kind],first=_num(when),index=i,first_value=_num(value),limit=_num(limit),
            peak=_num(magnitude),peak_time=_num(when),hits=0,detail=detail,windows=[]))
        item["last"]=_num(when);item["hits"]+=1
        n=i if serial is None else serial
        if last_hit.get(key,-2)<n-1:
            item["windows"].append([_num(when),_num(when)])
        item["windows"][-1][1]=_num(t[-1] if kind in ("count","duration") else when)
        if kind in ("count","duration"):item["last"]=_num(t[-1])
        last_hit[key]=n
        if magnitude>item["peak"]:
            item["peak"]=_num(magnitude);item["peak_time"]=_num(when)
    if len(rows)>1000:fail("count",-1,1000,len(rows),1000)
    if t[-1]>driver.MAX_DURATION:
        idx=next(i for i,x in enumerate(t) if x>driver.MAX_DURATION)
        fail("duration",-1,idx,t[-1],driver.MAX_DURATION)
    info=[dict(axis=j+1,travel=0.,velocity=0.,acceleration=0.,travel_time=0.,velocity_time=0.,acceleration_time=0.) for j in range(6)]
    window=bounds(q[0]) if in_range(q[0]) else None
    last_velocity=None
    last_dt=0.
    def peak(j,code,value,i):
        v=abs(value)
        d=info[j]
        if v>d[code]:
            d[code]=v;d[code+"_time"]=t[i]
    for i,(r,pos) in enumerate(zip(rows,q)):
        if abs(r[7]-rows[0][7])>1e-6:
            fail("gripper",-1,i,r[7],rows[0][7],"REF 流式协议只传六轴，请保持固定开口。夹爪动作可在物理实验里验证")
        for j,a in enumerate(pos):
            travel=abs(a-q[0][j])
            peak(j,"travel",travel,i)
            if travel>driver.MAX_EXCURSION:fail("excursion",j,i,travel,driver.MAX_EXCURSION)
            lo,hi=LIMITS[j]
            if not lo-1.e-6<=a<=hi+1.e-6:
                fail("hard",j,i,a,hi if a>hi else lo,f"行程 {lo:g}° ～ {hi:g}°")
            if window:
                low,high=window[j]
                if not low-1.e-6<=a<=high+1.e-6:
                    fail("soft",j,i,a,high if a>high else low,f"本次范围 {low:g}° ～ {high:g}°")
        if not i:continue
        dt=t[i]-t[i-1]
        vel=[(b-a)/dt for a,b in zip(q[i-1],pos)]
        for j,v in enumerate(vel):
            peak(j,"velocity",v,i)
            if abs(v)>VMAX+1.e-5:fail("velocity",j,i,abs(v),VMAX)
            acc=2*abs(v-(last_velocity[j] if last_velocity else 0.))/(dt+last_dt)
            peak(j,"acceleration",acc,i)
            tol=1.e-5 if last_velocity else 1.e-6/(dt**2)
            if acc>AMAX+tol:fail("acceleration",j,i,acc,AMAX)
            if i==len(rows)-1:
                braking=2*abs(v)/dt
                peak(j,"acceleration",braking,i)
                if braking>AMAX+1.e-6/dt**2:fail("acceleration",j,i,braking,AMAX)
        last_velocity,last_dt=vel,dt

    if all(a["travel"]<1e-5 for a in info):fail("unchanged",-1,0,detail="六轴位置没有变化")
    scene=Scene(obstacles)
    checked=0
    last=rows[0]
    for i,row in enumerate(rows):
        steps=max(1,math.ceil(max(abs(a-b) for a,b in zip(row[1:],last[1:]))))
        if checked+steps>32000:raise ValueError("碰撞检查采样过多，请减少无效跳变")
        for k in range(1,steps+1):
            p=row if k==steps else [x+(y-x)*k/steps for x,y in zip(last,row)]
            checked+=1
            hit=scene.check(p[1:7],p[7])
            if hit:
                j=int(hit[0][-1])-1 if hit[0].startswith("连杆 ") else 5 if hit[0]=="夹爪" else -1
                fail("collision",j,i,detail=hit[0]+" 与 "+hit[1],moment=p[0],serial=checked)
        last=row
    driver_reason=""
    try:as_plan(rows)
    except ValueError as ex:
        driver_reason=str(ex)
        if not groups:fail("driver",-1,0,detail=driver_reason)
    issues=sorted(groups.values(),key=lambda x:(x["first"],x["axis"] or 0,x["code"]))
    codes={v["code"] for v in issues}
    peak_speed=max(v["velocity"] for v in info)
    peak_accel=max(v["acceleration"] for v in info)
    factor=max(1.,peak_speed/VMAX, math.sqrt(peak_accel/AMAX))
    scale=math.ceil(factor*1001)/1000 if factor>1. else 1.
    retime_ok=bool(codes) and not codes-{"velocity","acceleration"} and scale*t[-1]<=driver.MAX_DURATION
    axes=[{k:(_num(v) if k!="axis" else v) for k,v in a.items()} for a in info]
    return dict(id=fingerprint(dict(rows=rows,boxes=obstacles)),name=title,rows=rows,boxes=obstacles,axes=axes,
        issues=issues,ok=not issues and not driver_reason,first=issues[0] if issues else None,
        duration=t[-1],count=len(t),checked=checked,limits=CAPS,simulated=True,execution_allowed=False,
        speed=_num(peak_speed),accel=_num(peak_accel),travel=_num(max(x["travel"] for x in info)),
        driver_reason=driver_reason,scale=timing,retime=scale if retime_ok else None,
        candidate_seconds=_num(scale*t[-1]) if scale>1 else None)

def analyze(payload):
    if not isinstance(payload,dict) or set(payload)-{"program","plan","source","retime"}:
        raise ValueError("检查参数无效")
    rows,obstacles,title=read_path(payload)
    result=scan(rows,obstacles,title)
    if payload.get("retime") is True:
        if result["retime"] is None:raise ValueError("此路径不能只靠延长时间通过，未改动轨迹")
        fixed=scan(rows,obstacles,title+" · 已降速",timing=result["retime"])
        if not fixed["ok"]:raise ValueError("重定时复核未通过，已保留原始路径")
        fixed["before"]=dict(seconds=result["duration"],speed=result["speed"],accel=result["accel"])
        return fixed
    return result
