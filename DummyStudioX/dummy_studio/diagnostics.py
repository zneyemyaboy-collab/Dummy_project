"""在当前进程的新内存模型上复跑固定用例。没有设备、文件写入和子进程路径。"""
from __future__ import annotations
import datetime
import hashlib
import json
import time

from . import __version__
from .audit import analyze
from .bench import Desk
from .motion import ASSETS,MODEL
from .refsim.twin import HERE,LIB,library

def selfcheck():
    began=time.perf_counter()
    entries=[]
    def record(name,check):
        start=time.perf_counter()
        try:
            ok,message=check()
            ok=bool(ok)
        except Exception as e:
            ok=False
            message=str(e)[:146] or type(e).__name__
        entries.append(dict(name=name,ok=ok,detail=message,ms=round((time.perf_counter()-start)*1000)))
    def image():
        manifest=json.loads((HERE/"manifest.json").read_text(encoding="utf8"))
        if manifest.get("hardware") is not False:raise ValueError("控制器标识不匹配")
        if hashlib.sha256(LIB.read_bytes()).hexdigest()!=(HERE/(LIB.name+".sha256")).read_text("ascii").strip():
            raise ValueError("台架库校验失败")
        for name in ("moveit_fixture.json","offline_descriptor.json"):
            if hashlib.sha256((HERE/name).read_bytes()).hexdigest()!=manifest["files"][name]:
                raise ValueError("模拟数据与模型版本不符")
        library()
        return True,"本机控制器、描述与小行程记录一致"
    def path():
        neg=analyze(dict(source="detour"))
        fast=analyze(dict(source="fast",retime=True))
        return (not neg["ok"] and neg["retime"] is None and fast["ok"] and fast["scale"]>1,
                f"拦住 {len(neg['issues'])} 项，降速副本峰速 {fast['speed']:.3f}°/s")
    def motion(source,fault="none"):
        desk=Desk()
        try:
            r=desk.check({"source":source})
            desk.action(dict(op="load",id=r["id"]))
            desk.action(dict(op="wake"));desk.action(dict(op="enable"))
            s=desk.action(dict(op="run",id=r["id"],fault=fault),immediate=True)
            rec=s["receipt"]
            proof=rec["stop_requests"]==1 and not s["execution_allowed"] and rec["simulated"]
            if fault=="none":
                return (proof and rec["confirmed"] and rec["status"]=="success" and rec["counters"]==(0,0),
                        f"{rec['commands']} 帧 · 峰差 {rec['peak']:.3f}° · "+("退出已确认" if rec["confirmed"] else "未确认退出"))
            found=proof and rec["injected"] and rec["status"]=="fault" and rec["commands"]<32 and not s["enabled"]
            if fault=="watchdog":found=found and rec["counters"][0]>0
            if fault=="freeze":found=found and "反馈停滞" in rec["reason"]
            if fault=="bad_ack":found=found and not rec["confirmed"]
            return found,f"第 {rec['commands']} 帧中止 · "+("退出已确认" if rec["confirmed"] else "未确认退出，保持锁定")
        finally:desk.close()
    def archive():
        def load(f):return json.loads((ASSETS/f).read_text(encoding="utf8"))
        home=load("return_case.json");g=load("gate.json");board=load("plane_validation.json")
        cases=load("grasp.json")["cases"]
        policies=load("policy.json")
        valid=(len(cases)==5 and cases[0]["metrics"]["placed"] and not cases[1]["metrics"]["placed"]
               and not cases[2]["metrics"]["placed"] and len(board["frames"])==8 and board["n"]==224
               and len(home["rows"])==g["traces"]==369 and g["refused"]==g["checked"]==141
               and len(policies["episodes"])==9 and policies["n"]==sum(len(r["rows"]) for r in policies["episodes"])
               and load("inertials.json")["urdf_sha256"]==MODEL["urdf"])
        return valid,"5 组接触、8 张标定、9 段策略及回位数据" if valid else "实验记录数量或关键结果不匹配"
    record("模拟库校验",image)
    record("轨迹约束",path)
    record("六轴往返",lambda:motion("cycle"))
    record("MoveIt 存档",lambda:motion("moveit"))
    for label,kind in [("反馈冻结","freeze"),("确认延迟","delay"),("反馈过期","stale"),("错误应答","bad_ack"),("看门狗","watchdog")]:
        record(label,lambda:motion("cycle",kind))
    record("实验记录",archive)
    return dict(simulated=True,execution_allowed=False,scope="local-only",version=__version__,
        ran_at=datetime.datetime.now().astimezone().isoformat(timespec="seconds"),passed=sum(t["ok"] for t in entries),
        count=len(entries),items=entries,elapsed=round(time.perf_counter()-began,3))
