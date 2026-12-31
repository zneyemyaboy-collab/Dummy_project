"""Separate enable/disable session for this REF. Never called by a ROS callback."""
from dataclasses import asdict
import time

from .checks import REST, delta_deg, six, within
from .ref_motion import arrived
from .ref_native import RefError


def check_target(proof, on, current):
    """Compare fresh, read-only SWD snapshots with the live Fibre state."""
    if not isinstance(proof,list) or len(proof)<2:
        raise RefError("缺少主控实际目标复核")
    for r in proof:
        if (r["mode"]!=2 or r["enabled"]!=int(not on) or r["stream"]
                or r["fault"] or r["watchdog"] or r["standby"]):
            raise RefError("主控模式不符合切换条件")
        if delta_deg(r["target"],REST)>.01:
            raise RefError("目标不是已确认的 Resting")
        if on and any(not 0 < v <= cap for v,cap in zip(six(r["speed"]),(.5,.5,.5,1.5,1.5,1.5))):
            raise RefError("首拍限速异常")
        if delta_deg(r["actual"],current)>.05:
            raise RefError("SWD 与 USB 姿态不一致")
        axes=r["diag"]
        if len(axes)!=6 or any(not a[5] or a[6] or a[3]>=25000 for a in axes):
            raise RefError("SWD 反馈无效")
    for a,b in zip(proof[-2]["diag"],proof[-1]["diag"]):
        if a[4]!=b[4] or a[2]>=b[2]:
            raise RefError("关节反馈中断")
    if on:
        # Only the small observed backstop sag. Never use this exception in trajectory checks.
        if not (-78.2<=current[1]<=-74.95 and 179.95<=current[2]<=183.1 and
                within(current,REST,(.1,3.2,3.1,.15,.15,.5))):
            raise RefError("超出本机已复核的下垂范围")
    elif delta_deg(current,REST)>.25:
        raise RefError("非稳定 Resting，禁止常规失能")


def transition_once(dev, on, proof, *, confirmed, log):
    if (confirmed is not True or type(on) is not bool or dev.transition is not on or
            dev.writable or not dev.verified or dev.attempted or dev.broken):
        raise RefError("授权或会话类型不符")
    dev.attempted=True
    if dev.power() or dev.counters()[0]:
        raise RefError("主控待机或看门狗已有记录")
    previous=None
    for i in range(6):
        dev.sleep(.04)
        state=dev.snapshot()
        dev.fresh(state)
        state.validate(previous)
        if bool(state.flags&1)==on or (not on and not arrived(state)):
            raise RefError("使能位不符合预期或尚未到位")
        if previous and delta_deg(state.q,previous.q)>.02:
            raise RefError("尚未停稳")
        check_target(proof,on,state.q)
        previous=state
    log["before"]=asdict(state)
    # One typed parameter and one trigger. Do not retry a missing ACK.
    dev._rpc(304,bytes([on]))
    log["trigger_attempted"]=True
    dev._rpc(303)
    log["ack"]=True
    start=dev.clock()
    history=log["feedback"]=[]
    stable=0
    while dev.clock()-start<24.:
        dev.sleep(.04)
        s=dev.snapshot()
        history.append(asdict(s))
        if s.state or s.fault or s.flags&0x81fe or bool(s.flags&1)!=on:
            raise RefError("主控状态或使能位异常，请现场核对")
        if not 0<((s.tick-previous.tick)&0xffffffff)<500000:
            raise RefError("反馈时钟异常")
        if s.age_ms>=25:
            raise RefError("CAN 反馈超时")
        if on and any(not min(q,t)-.25<=a<=max(q,t)+.25 for q,t,a in zip(state.q,REST,s.q)):
            raise RefError("姿态偏离预期，请现场核对")
        settled=(arrived(s) and delta_deg(s.q,REST)<.1) if on else True
        if settled and delta_deg(s.q,previous.q)<.03 and s.age_ms+dev.rtt_ms<25:
            stable+=1
        else:
            stable=0
        previous=s
        if stable>=6 and dev.clock()-start>=1.5:
            log["confirmed"]=True
            return s
    raise RefError("未确认稳定状态，请现场核对，不重发")
