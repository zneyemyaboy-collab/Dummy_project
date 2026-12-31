"""两块 K230 的独立时钟电源管理。保持主控原状态，不包含运动、使能、复位和灯光命令。"""
from __future__ import annotations
import argparse
import ast
from datetime import datetime
import json
import time
import uuid

import serial
from serial.tools import list_ports

from tools.imitation.config import ROOT, CAM_TOP_OTG_VID_PID, detect_hardware_ports
from workbench import wrist_stream as ws

# 与单板电源验收一致，降频由板上的 standby_power 保存原始时钟及调速器。
# 查询主控仅用于确认运动关闭。俯视板、腕部板独立操作，不作主控联动。
_CODE = r"""
def _camera_clock_only(wrist,mode):
    import sys,os,standby_power as power
    from mpp import pm
    def clocks():
        return tuple((d.get_profile(),d.get_governor(),d.get_freq()) for d in (pm.cpu,pm.kpu))
    def gate():
        if globals().get('_CW_STATE') is not None or globals().get('_HUD') is not None:
            raise RuntimeError('camera occupied')
        names=os.listdir('/sdcard')
        if 'offline_motion_test.enable' in names or 'offline_motion_test.running' in names:
            raise RuntimeError('standalone task present')
        service=sys.modules.get('vision_service')
        if service:
            v=service.get_service().status(False)
            if v.get('state')!='STOPPED' or v.get('thread_running') is not False:
                raise RuntimeError('vision occupied')
        if not wrist:
            if globals().get('_LP_TOP_CLOSED') is not True:
                raise RuntimeError('camera not released')
            return None
        import dummy_controller as dc,dummy_stream as ds
        ctl=dc.get_controller()
        if ctl.state!='READY' or ctl.protocol.profile not in ('stream_power','stream_power_rgb') or not ctl.protocol.descriptor_verified:
            raise RuntimeError('controller not ready')
        a=ctl.authorization_status(False)
        s=ds.read_state(dc.robot())
        if a.get('motion_armed') is not False or a.get('maintenance_armed') is not False or s.flags&511 or s.state or s.fault:
            raise RuntimeError('controller not locked and idle')
        return (s.timestamp_us,s.flags,s.reply_age_ms,a['motion_armed'],a['maintenance_armed'])
    if mode not in ('status','sleep','wake'):
        return 'DENIED'
    try:
        st=gate()
        if mode=='sleep' and power._profiles is None:
            power.set_low_power(True,True)
        if mode=='wake' and power._profiles is not None:
            power.set_low_power(False,True)
        if mode!='status':
            st=gate()
        low=power._profiles is not None and power._profiles.confirmed()
        if power._profiles is not None and not low:
            return 'UNCONFIRMED'
        return repr((clocks(),low,st))
    except Exception as e:
        return 'NOT_READY '+str(e)[:60]
"""


def read_board(which, op):
    if op not in ("status","sleep","wake") or which not in ("top","wrist"):
        raise ValueError("无效的设备或操作")
    ports=list(list_ports.comports())
    hw=detect_hardware_ports(ports)
    if (not hw.cam_wrist_ctrl or not hw.cam_wrist_repl or not hw.cam_top_ctrl or not hw.cam_top_otg
            or sum((x.vid,x.pid)==CAM_TOP_OTG_VID_PID for x in ports)!=1):
        raise RuntimeError("未确认两块 K230 的身份")
    wrist=which=="wrist"
    name=hw.cam_wrist_repl if wrist else hw.cam_top_otg
    with serial.Serial(port=None,baudrate=115200,timeout=.08,write_timeout=1.5) as port:
        port.dtr=port.rts=False
        port.port=name
        port.open()
        time.sleep(.22)
        if port.in_waiting:
            raise RuntimeError(f"{name} 有活动，未打断现有任务")
        with ws._borrowed(port,uuid.uuid4().hex) as repl:
            res=ws._call(repl,_CODE,f"_camera_clock_only({wrist},{op!r})")
    if not res.startswith("("):
        raise RuntimeError(f"{which} {op} 未通过检查 {res[:80]}")
    clocks,low,state=ast.literal_eval(res)
    if (len(clocks)!=2 or any(len(d)!=3 or d[2]<=0 for d in clocks) or type(low)!=bool
            or (wrist and (not state or state[1]&511 or state[3] or state[4]))):
        raise RuntimeError("回读失败或主控状态变化")
    if op!="status" and low!=(op=="sleep"):
        raise RuntimeError(f"{which} 未确认目标时钟档")
    return dict(board=which,port=name,op=op,time=datetime.now().astimezone().isoformat(timespec="seconds"),
                cpu_hz=clocks[0][2],kpu_hz=clocks[1][2],clocks=clocks,low=low,
                controller=state,camera_closed=True)


def manage(mode="status"):
    if mode not in ("status","sleep","wake"):
        raise ValueError("不支持的状态")
    path=ROOT/"build"/"camera_power"/(datetime.now().strftime("%Y%m%d_%H%M%S_")+mode+".jsonl")
    path.parent.mkdir(exist_ok=True,parents=True)
    print("记录",path,flush=True)
    def query(board, op="status"):
        row=read_board(board,op)
        line=json.dumps(row,ensure_ascii=False)
        with path.open("a",encoding="utf8") as f:
            f.write(line+"\n")
        print(line,flush=True)
        return row
    first={k:query(k) for k in ("wrist","top")}
    if mode=="status":
        return first
    target=(mode=="sleep")
    for k in (("top","wrist") if target else ("wrist","top")):
        if first[k]["low"]!=target:
            query(k,mode)
    for delay in (1.,4.):
        time.sleep(delay)
        check={k:query(k) for k in ("wrist","top")}
        if not all(v["low"]==target for v in check.values()):
            raise RuntimeError("状态不一致，请查看回读记录")
    print("两块 K230 均已确认"+("低功耗" if target else "工作档")+"，主控仍失能并锁定。")
    return check


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode",choices=["status","sleep","wake"],default="status",nargs="?")
    manage(p.parse_args().mode)

