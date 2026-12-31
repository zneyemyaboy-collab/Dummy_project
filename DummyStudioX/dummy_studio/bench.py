"""单窗口、可取消的虚拟 REF 台架。所有“动作”处理只接在内存模型上。"""
from __future__ import annotations
from collections import deque
import math
import secrets
import threading
import time

from .audit import CAPS, as_plan, analyze, driver, scan, at_rest_case
from .collision import Scene
from .motion import PRESETS, LIMITS, interpolate, scalar
from .refsim.checks import REST, delta_deg, validate_points, in_range
from .refsim.twin import Model, library

FAULTS=("none","delay","stale","freeze","bad_ack","watchdog")
IN_FLIGHT=("running","stopping")

class ProgressWatch:
    """仅在本地虚拟设备上检查有持续位移要求、但读数不变的轴。"""
    def __init__(self):
        self.buffer=deque(maxlen=12)
    def inspect(self,seconds,goal,feedback):
        self.buffer.append((seconds,goal,feedback))
        if len(self.buffer)<10 or seconds-self.buffer[0][0]<.19:return
        for i in range(6):
            requested=[r[1][i] for r in self.buffer]
            if max(requested)-min(requested)<.04:continue
            measured=[r[2][i] for r in self.buffer]
            if max(measured)-min(measured)<.002 and max(abs(r[1][i]-r[2][i]) for r in self.buffer)>.035:
                raise driver.RefError(f"J{i+1} 目标变化但反馈停滞")

def only(data,fields):
    if not isinstance(data,dict) or not set(data)<=set(fields):
        raise ValueError("不支持的离线台架参数")

def pack_step(elapsed,ref,q,flags=0,state=0):
    return [round(float(elapsed),6),*[round(float(x),6) for x in ref],
            *[round(float(x),6) for x in q],int(flags),int(state)]

def step_move(q,target,gap,boxes,title):
    plan=interpolate([dict(q=q,gap=gap),dict(q=target,gap=gap)],2.)
    return scan(plan["rows"],boxes,title)

class Desk:
    def __init__(self):
        self.lock=threading.RLock()
        self.phase="sleep"
        self.q=list(REST)
        self.gap=25.
        self.trace_gap=25.
        self.planned=0.
        self.generation=0
        self.origin=self.q.copy()
        self.boxes=[]
        self.problem=""
        self.events=deque(maxlen=40)
        self.touched=time.monotonic()
        self.report=None
        self.trace=[]
        self.run_id=0
        self.receipt=None
        self.job=None
        self.stop=threading.Event()
        self.intent="stop"
        self.stopped=threading.Event()
        self.stopped.set()
        self.closed=False
        self.log("虚拟台架待命，未接入设备")
    def log(self,message):
        self.events.append(dict(at=time.strftime("%H:%M:%S"),message=message))
    def require(self,*phases):
        if self.phase not in phases or self.closed:raise ValueError("虚拟台架当前状态不允许这项操作")
    def gates(self,report):
        reasons=[]
        if self.phase!="ready":reasons.append("请唤醒并使能虚拟台架")
        if not report:
            reasons.append("请先检查轨迹")
            return reasons
        if not report["ok"]:reasons.append("当前轨迹未通过静态检查")
        if abs(report["rows"][0][7]-self.gap)>.0001:reasons.append("模拟夹爪开口与起点不符")
        deviation=delta_deg(self.q,report["rows"][0][1:7])
        if deviation>CAPS["start"]:
            reasons.append(f"模型与起点相差 {deviation:.3f}°，允许 {CAPS['start']:.1f}°")
        if any(delta_deg(row[1:7],self.origin)>CAPS["excursion"]+1.e-7 for row in report["rows"]):
            reasons.append("超过本次模型装载时的 3° 范围")
        return reasons
    def snapshot(self,data=None):
        data=data or {}
        with self.lock:
            since=data.get("since",0)
            if type(since) is not int or not 0<=since<=len(self.trace) or data.get("run_id")!=self.run_id:
                since=0
            return dict(phase=self.phase,q=self.q.copy(),origin=self.origin.copy(),gap=self.gap,
                boxes=self.boxes,trace_gap=self.trace_gap,planned=self.planned,
                enabled=self.phase in ("ready","running","stopping"),simulated=True,execution_allowed=False,
                run_id=self.run_id,trace_start=since,trace=self.trace[since:],total=len(self.trace),
                receipt=self.receipt,events=list(self.events),problem=self.problem,
                report_id=self.report["id"] if self.report else None,blockers=self.gates(self.report))

    def check(self,payload):
        with self.lock:
            self.require("sleep","idle","ready","fault","locked")
            self.generation+=1
            generation=self.generation
            self.report=None
        report=analyze(payload)
        with self.lock:
            self.require("sleep","idle","ready","fault","locked")
            if self.generation!=generation:raise ValueError("已有较新的预检请求")
            self.report=report
            self.log(report["name"]+(" · 静态通过" if report["ok"] else f" · {len(report['issues'])} 项拦截"))
            return report

    def action(self,data,*,immediate=False):
        op=data.get("op")
        if op not in ("stop","disable","halt","wake","sleep","enable","reset","load","run","jog","rest","home","origin","grip"):
            raise ValueError("不支持的虚拟台架操作")
        fields={"load":["id"],"run":["id","fault"],"jog":["axis","step"],"grip":["gap"]}
        only(data,["op",*fields.get(op,[])])
        with self.lock:
            if self.closed:raise RuntimeError("台架会话已结束")
            if op in ("stop","disable","halt"):
                if self.phase in IN_FLIGHT:
                    if self.intent!="halt" and (op=="halt" or self.intent!="disable"):self.intent=op
                    self.phase="stopping"
                    self.stop.set()
                    self.log({"halt":"急停锁定请求","stop":"停止请求","disable":"停止后失能请求"}[op])
                elif op=="halt":
                    self.phase="locked";self.problem="虚拟急停已锁定，需复核后复位"
                    self.log(self.problem)
                elif op=="disable" and self.phase=="ready":
                    self.phase="idle";self.log("模拟失能")
                elif op=="stop":self.log("当前没有台架动作")
                return self.snapshot()
            self.require("sleep","idle","ready","fault","locked")
            if op=="reset":
                self.require("locked","fault")
                self.phase="idle";self.problem=""
                self.log("已复位，仍为模拟失能")
            elif op=="sleep":
                self.require("idle");self.phase="sleep";self.log("模型进入休眠")
            elif op=="wake":
                self.require("sleep");self.phase="idle";self.log("模型已唤醒，保持失能")
            elif op=="load":
                self.require("idle","sleep")
                if self.report is None or data.get("id")!=self.report["id"] or not self.report["ok"]:
                    raise ValueError("需使用检查通过的虚拟起点")
                self.q=self.report["rows"][0][1:7]
                self.gap=self.report["rows"][0][7]
                self.origin=self.q.copy()
                self.boxes=self.report["boxes"]
                self.receipt=None;self.trace=[];self.run_id+=1;self.planned=0.
                self.log("已重建虚拟初始条件，未使能")
            elif op=="enable":
                self.require("idle")
                library()
                if not in_range(self.q) or Scene(self.boxes).check(self.q,self.gap):
                    raise ValueError("虚拟起点存在限位或碰撞问题")
                self.phase="ready"
                self.log("仅虚拟模型已使能")
            elif op=="grip":
                self.require("ready")
                goal=scalar(data.get("gap"),"模拟开口",0,60)
                for d in range(int(math.ceil(abs(goal-self.gap)))+1):
                    v=self.gap+math.copysign(min(abs(goal-self.gap),d),goal-self.gap)
                    if Scene(self.boxes).check(self.q,v):raise ValueError("模拟开口变化发生碰撞")
                self.gap=goal
                self.log(f"虚拟夹爪 {goal:g} mm，未发送夹爪指令")
            else:
                self.require("ready")
                fault=data.get("fault","none")
                if fault not in FAULTS:raise ValueError("不支持的故障类型")
                if op=="run":
                    if self.report is None or self.report["id"]!=data.get("id"):
                        raise ValueError("轨迹已变化，请重新检查")
                    selected=self.report
                else:
                    if op=="jog":
                        j=data.get("axis")
                        if type(j) is not int or j not in range(1,7):
                            raise ValueError("轴号应为 1 至 6")
                        step=scalar(data.get("step"),"点动幅度",-1,1)
                        if abs(step) not in (.1,.5,1.):raise ValueError("点动步长仅允许 0.1°、0.5°、1°")
                        target=self.q.copy();target[j-1]+=step
                        title=f"J{j} 点动 {step:+g}°"
                    else:
                        target={"home":PRESETS["home"],"rest":PRESETS["resting"],"origin":self.origin}[op]
                        title={"home":"原点","rest":"收纳位","origin":"台架起点"}[op]
                    if not in_range(target):raise ValueError("目标超过关节硬限位")
                    if delta_deg(target,self.q)<.001:raise ValueError("虚拟模型已在目标位")
                    if delta_deg(target,self.q)>CAPS["excursion"] or delta_deg(target,self.origin)>CAPS["excursion"]:
                        raise ValueError("超出台架 3° 调试范围，未移动。大行程请在调姿页预演")
                    selected=step_move(self.q,target,self.gap,self.boxes,title)
                blocked=self.gates(selected)
                if blocked:
                    why=(selected["driver_reason"] or selected["issues"][0]["label"]) if not selected["ok"] else blocked[0]
                    raise ValueError(why)
                # 以此刻模型位置复核，不依赖浏览器的颜色、验收标记或入参中的通过结论。
                plan=as_plan(selected["rows"])
                validate_points(plan.times,plan.positions,self.q,driver.START_TOL,driver.VMAX,driver.AMAX)
                if Scene(selected["boxes"]).check(self.q,self.gap):
                    raise ValueError("模型起点碰撞")
                self.boxes=selected["boxes"]
                self.trace_gap=self.gap
                self.planned=plan.times[-1]
                self.run_id+=1;self.trace=[];self.receipt=None;self.problem=""
                self.phase="running"
                self.intent="stop";self.stop.clear();self.stopped.clear()
                self.log(selected["name"]+" · 模拟开始")
                if immediate:
                    self._run(plan,selected["name"],fault,True)
                else:
                    self.job=threading.Thread(target=self._run,args=(plan,selected["name"],fault,False),
                        name="studio-in-memory-ref",daemon=True)
                    self.job.start()
            return self.snapshot()

    def _run(self,plan,title,fault,immediate):
        start_q=self.q.copy()
        scene=Scene(self.boxes)
        model=None;unit=None
        begin=None
        reason="";outcome="success";injected=False
        stats=None
        elapsed=0.
        previous_tick=None
        peak=0.
        final_confirmed=False
        watch=ProgressWatch()
        def check_stop():
            if self.stop.is_set():raise driver.Cancelled("收到模拟停止请求")
        def record(n,sec,frame,target):
            nonlocal begin,injected,elapsed,peak,previous_tick
            if begin is None:begin=time.perf_counter()
            if not immediate and n>0:self.stop.wait(max(0.,begin+sec-time.perf_counter()))
            elapsed=sec
            previous_tick=frame.tick
            err=delta_deg(target,frame.q)
            peak=max(peak,err)
            with self.lock:
                self.q=list(frame.q)
                self.trace.append(pack_step(sec,target,frame.q,frame.flags,frame.state))
            check_stop()
            watch.inspect(sec,target,frame.q)
            if scene.check(frame.q,self.gap):
                raise driver.RefError("模拟反馈与场景碰撞")
            if n==6 and not injected and fault!="none":
                injected=True
                if fault=="delay":model.sleep(.175)
                elif fault=="watchdog":model.sleep(.32)
                elif fault=="freeze":model.freeze=True
                elif fault=="stale":model.age_us=34000
                elif fault=="bad_ack":
                    model.intercept=lambda ep,ack: (b"\x00\x00"+ack[2:]) if ep==342 else ack
        try:
            model=Model(start_q)
            unit=model.device()
            stats=driver.run(unit,plan,record,before_step=check_stop)
            final_confirmed=bool(unit.stop_confirmed)
        except driver.Cancelled:
            outcome="cancelled";reason="已停止，未续跑"
        except Exception as e:
            outcome="fault";reason=str(e)[:220] or type(e).__name__
        finally:
            counters=None
            if unit is not None:
                final_confirmed=bool(unit.stop_confirmed)
                if not unit.broken:
                    try:
                        last=unit.snapshot()
                        counters=unit.counters()
                        if in_range(last.q):
                            with self.lock:
                                self.q=list(last.q)
                                if self.trace:
                                    end_gap=((last.tick-previous_tick)&0xffffffff)/1.e6
                                    last_t=elapsed+min(2.,max(.0001,end_gap))
                                    self.trace.append(pack_step(last_t,self.trace[-1][1:7],last.q,last.flags,last.state))
                    except Exception as ex:
                        outcome="fault";reason="停止复核失败："+str(ex)[:140];final_confirmed=False
                elif outcome=="success":
                    outcome="fault";reason="反馈失效"
            if model is not None:model.close()
            with self.lock:
                if outcome=="success" and injected:
                    outcome="fault";reason="已注入故障，台架不报告正常通过"
                if self.stop.is_set() and outcome=="success":outcome="cancelled"
                if self.intent=="halt":outcome="locked";reason="虚拟急停已锁定"
                if outcome=="success" and (not final_confirmed or not stats):
                    outcome="fault";reason="未确认停止"
                if outcome=="cancelled" and unit is not None and unit.attempted and not final_confirmed and unit.sent:
                    outcome="fault";reason="停止未获确认"
                if outcome=="fault":self.phase="fault"
                elif outcome=="locked":self.phase="locked"
                elif self.intent=="disable":self.phase="idle"
                else:self.phase="ready"
                why=reason or "连续到位且已退出流式"
                self.problem=reason if outcome in ("locked","fault") else ""
                self.receipt=dict(name=title,status=outcome,reason=why,confirmed=final_confirmed,
                   commands=unit.sent if unit else 0,stop_requests=model.calls.count(341) if model else 0,
                   peak=round(peak,6),final=self.q.copy(),summary=stats,counters=counters,scenario=fault,
                   injected=injected,duration=round(elapsed,6),simulated=True,execution_allowed=False)
                self.log(why);self.stopped.set()

    def close(self):
        with self.lock:
            self.closed=True;self.stop.set()
        self.stopped.wait(timeout=3.)

class Bench:
    def __init__(self):
        self.lock=threading.Lock()
        self.clients={}
        self.workers=threading.BoundedSemaphore(2)
        self.closed=False
    def handle(self,route,data):
        with self.lock:
            if self.closed:raise RuntimeError("仿真台架已退出")
            for token,desk in list(self.clients.items()):
                if time.monotonic()-desk.touched>900 and desk.stopped.is_set():
                    self.clients.pop(token);desk.close()
            if route=="open":
                only(data,[])
                if len(self.clients)>=12:raise RuntimeError("同时打开的台架过多")
                token=secrets.token_hex(16);desk=Desk();self.clients[token]=desk
                return dict(key=token,state=desk.snapshot(),limits=CAPS,last_record=at_rest_case(),execution_allowed=False)
            token=data.get("key")
            if not isinstance(token,str) or token not in self.clients:raise ValueError("虚拟台架会话无效，请重新进入")
            desk=self.clients[token];desk.touched=time.monotonic()
            body={k:v for k,v in data.items() if k!="key"}
            if route=="close":
                only(body,[])
                self.clients.pop(token)
                desk.close()
                return dict(closed=True,execution_allowed=False)
        if route=="status":
            only(body,["since","run_id"])
            return desk.snapshot(body)
        if route=="command":return desk.action(body)
        if route=="inspect":
            if not self.workers.acquire(timeout=.5):raise RuntimeError("已有轨迹正在检查，请稍后重试")
            try:return desk.check(body)
            finally:self.workers.release()
        raise ValueError("仅支持虚拟台架操作")
    def close(self):
        with self.lock:
            self.closed=True
            cases=list(self.clients.values())
            self.clients.clear()
        for case in cases:case.close()
