"""Windows 原生 USB 观察子进程。只读 REF，纯相机双 CDC，不接受任何可执行输入。
父进程只可通过关闭输入管道通知退出。设备释放完毕后才送出完成事件。
"""
from __future__ import annotations
import argparse
import ast
import collections
from contextlib import contextmanager
from datetime import datetime
import json
import math
import os
from pathlib import Path
import queue
import struct
import sys
import threading
import time
import uuid

os.environ["OPENBLAS_NUM_THREADS"]="1"
os.environ["OMP_NUM_THREADS"]="1"

class ObserveError(RuntimeError):
    pass

def require(check,message):
    if not check:
        raise ObserveError(message)

def project_paths(root):
    paths=[root/"ros2_ws/idle_300",root/"ros2_ws/native_ref",root/"ros2_ws/src/dummy_driver",
           root/"K230_Dummy_USB",Path(__file__).resolve().parent]
    require(all(f.is_dir() for f in paths),"缺少本机只读驱动，请使用 Dummy 工程的桌面入口")
    sys.path[:0]=[str(d) for d in paths]

def now_text():
    return datetime.now().astimezone().isoformat(timespec="milliseconds")

def header_bytes(data):
    return json.dumps(data,ensure_ascii=False,separators=(",",":"),allow_nan=False).encode("utf-8")

def send(message,one=b"",two=b""):
    raw=header_bytes(message)
    require(len(raw)<=16384 and len(one)<=1048576 and len(two)<=1048576,"观察数据长度异常")
    wire=sys.stdout.buffer
    wire.write(struct.pack("<III",len(raw),len(one),len(two)))
    wire.write(raw)
    if one:wire.write(one)
    if two:wire.write(two)
    wire.flush()

def active_guard(guard):
    busy,reason=guard.detect_robot_activity()
    require(not busy,"请先释放其他工作台、图传或调试程序。"+reason)
    paths=guard.DEFAULT_PATHS
    require(not paths.paused_flag.exists() and not paths.stop_signal.exists(),"三机守护已暂停或正在退出，请检查守护状态")

def guard_thread(guard,stopped,conflict):
    while not stopped.wait(1.8):
        try:
            active_guard(guard)
        except Exception:
            conflict.set()
            return

def camera_preflight():
    from idle_guard import _run_cdc_probe
    from cdc_health import probe_cdc_ports
    try:
        _run_cdc_probe(probe_cdc_ports)
    except Exception as e:
        raise ObserveError("双 USB 体检未通过。请检查两块 K230 的 OTG 接口和其他串口占用") from e

def board_readings():
    """双 CDC 端口身份匹配后，在启动或停止相机时读取时钟和温度。无改频请求。"""
    from tools.imitation import direct_boards as direct
    from tools.imitation.usb_roles import detect_dual_ports
    from workbench import wrist_stream as ws
    roles=detect_dual_ports()
    info={}
    with direct.Boards() as boards:
        require(boards.dual_usb,"需要双 USB 专用相机镜像")
        for which in ("top","wrist"):
            data=boards.read(which,"status")
            require(data["port"]==getattr(roles,"cam_"+which+"_otg"),"相机身份发生变化")
            require(data["camera_closed"] is True or data.get("cold_top_readonly") is True,
                    "相机资源未释放")
            temp=None
            with ws._borrowed(boards._ports[which],uuid.uuid4().hex) as repl:
                reply=ws._call(repl,
                    "def _dsx_sensor():\n import machine\n try:\n  return machine.temperature()\n except Exception:\n  return None",
                    "repr(_dsx_sensor())")
            try:
                value=ast.literal_eval(reply)
                if type(value) in (int,float) and math.isfinite(value) and -30<value<150:
                    temp=round(value,2)
            except (ValueError,SyntaxError):
                pass
            info[which]=dict(low=data["low"],port=data["port"],closed=data["camera_closed"],
                         cpu_mhz=data["cpu_hz"]//1000000,kpu_mhz=data["kpu_hz"]//1000000,
                         temp_c=temp,at=now_text(),camera_only=data["camera_only"])
    return roles,info

def read_sample(dev,power,previous,initial=None):
    actual_power=dev.power()
    require(actual_power==power,"主控电源状态发生变化，已停止观察")
    f=dev.snapshot()
    received=time.perf_counter_ns()
    rtt=dev.rtt_ms
    require(not (f.flags & 1),"检测到电机已使能，只读观察已停止")
    require(not f.fault and not f.state and not (f.flags&0x81fe),"主控正在工作或存在故障，只读观察已停止")
    require(len(f.q)==6 and all(math.isfinite(x) and abs(x)<=1000 for x in f.q),"关节反馈格式异常")
    if initial is not None:
        require(max(abs(x-y) for x,y in zip(f.q,initial))<=.25,"双相机观察期间姿态变化超过 0.25°，已停止")
    if previous is not None:
        require(0<((f.tick-previous)&0xffffffff)<1000000,"主控时钟停滞、回退或间隔过长")
    require(math.isfinite(rtt) and rtt>=0,"USB 响应耗时无效")
    if f.age_ms+rtt>=25:
        return None,f.tick
    row=dict(q=list(f.q),tick=f.tick,seq=f.seq,age_ms=f.age_ms,rtt_ms=round(rtt,5),received_ns=received,
             flags=f.flags,enabled=bool(f.flags&1),fault=f.fault,state=f.state,power=power,at=now_text(),
             arrived=[bool(f.flags&(1<<(9+i))) for i in range(6)])
    return row,f.tick

def emit_pair(hub,previous,emit):
    top,wrist=hub.fresh_pair(previous=previous,timeout_ms=0)
    if top is None or wrist is None:
        return previous
    def camera(frame,client):
        value=getattr(client,"fps",0.) or 0.
        return dict(seq=int(frame.seq),sent_ns=frame.sent_ns,received_ns=frame.received_ns,
                    fps=round(float(value),2) if math.isfinite(value) else 0.)
    emit(dict(event="pair",top=camera(top,hub.top_client),wrist=camera(wrist,hub.wrist_client)),
         top.jpeg,wrist.jpeg)
    return top.seq,wrist.seq

def monitor(dev,hub,power,initial,stop,conflict,emit):
    tick=None
    last=None
    stats={"ref":0,"dropped":0,"pairs":0}
    period=1/(10 if power else 30)
    now=time.perf_counter()
    next_sample=now
    next_diag=now
    stale_deadline=now+.5
    frame_time=now
    temp=None
    when=None
    while not stop.is_set():
        require(not conflict.is_set(),"检测到其他设备程序或守护状态变化，已释放观察会话")
        now=time.perf_counter()
        if now>=next_diag:
            require(dev.counters()==(0,0),"主控看门狗或限幅计数异常")
            temp=dev.temperature()
            when=now_text()
            next_diag=now+3
        if now>=next_sample:
            row,tick=read_sample(dev,power,tick,initial)
            next_sample=max(next_sample+period,now+period*.35)
            if row:
                stats["ref"]+=1
                stale_deadline=now+.5
                emit(dict(event="sample",**row,number=stats["ref"]+stats["dropped"],
                          dropped=stats["dropped"],temperature_c=temp,temperature_at=when))
            else:
                stats["dropped"]+=1
        require(time.perf_counter()<=stale_deadline,"关节反馈超时，已停止观察")
        if hub:
            pair=emit_pair(hub,last,emit)
            if pair!=last:
                last=pair
                frame_time=time.perf_counter()
                stats["pairs"]+=1
            require(time.perf_counter()-frame_time<3.,"双相机未返回新鲜配对画面，已停止")
        stop.wait(max(.0005,min(.004 if hub else .025,next_sample-time.perf_counter())))
    return stats

def run(root,dual,stop,emit=send):
    project_paths(root)
    import idle_guard as guard
    from ref_reader import open_sensor,ReadError
    import live_feed
    emit(dict(event="phase",phase="checking"))
    active_guard(guard)
    conflict=threading.Event()
    stats={}
    final={}
    with guard.file_lock(guard.DEFAULT_PATHS.switch_lock,blocking=False):
        active_guard(guard)
        if dual:camera_preflight()
        if stop.is_set():return
        dev=None
        hub=None
        try:
            with open_sensor() as dev:
                power=dev.power()
                require(dev.counters()==(0,0),"主控保护计数非零，已停止")
                # 在切入相机前独立核对主控。即使初始角在行程外，观测也不钳位。
                before,_=read_sample(dev,power,None)
                if before is not None:
                    emit(dict(event="sample",**before,number=0,dropped=0,temperature_c=dev.temperature(),temperature_at=now_text()))
                if stop.is_set():return
                seed=None
                if dual:
                    emit(dict(event="phase",phase="identity"))
                    roles,boards=board_readings()
                    emit(dict(event="boards",boards=boards))
                    if power or any(b["low"] for b in boards.values()):
                        emit(dict(event="phase",phase="sleep" if power else "watch",message="相机需要工作时钟。请先断开，再用项目的三机唤醒入口"))
                    else:
                        active_guard(guard)
                        require(live_feed.validate_hardware_ports(roles,wrist_transport="usb"),"双 USB 角色未通过验证")
                        error,was_enabled,seed,last_tick=live_feed._precheck_arm(
                            dev,observe_stationary_enabled=False,period_s=1/30,sleep_fn=time.sleep)
                        require(error is None,"相机启动前，主控未通过失能、静止和反馈时效检查")
                        if stop.is_set():return
                        from tools.imitation.dual_usb import DualUsbHub
                        hub=DualUsbHub(log=lambda _:None,wrist_skip=1,top_data_port=roles.cam_top_otg,
                                       wrist_data_port=roles.cam_wrist_otg)
                        emit(dict(event="phase",phase="starting"))
                        try:
                            hub.start()
                            if stop.is_set():return
                            error,_=live_feed._recheck_arm_post_start(dev,observe_stationary_enabled=False,
                                initial_enabled=was_enabled,initial_q=seed,prev_tick=last_tick)
                            require(error is None,"相机启动后主控状态或时效异常")
                        except ObserveError:
                            raise
                        except Exception as e:
                            safe=live_feed._safe_startup_failure(hub) or {}
                            raise ObserveError("双相机启动未通过，阶段 "+str(safe.get("stage","检查设备"))) from e
                        emit(dict(event="phase",phase="dual"))
                else:
                    emit(dict(event="phase",phase="sleep" if power else "watch"))
                active_guard(guard)
                if stop.is_set():return
                threading.Thread(target=guard_thread,args=(guard,stop,conflict),daemon=True).start()
                stats=monitor(dev,hub,power,seed,stop,conflict,emit)
                require(dev.power()==power and dev.counters()==(0,0),"主控结束状态发生变化")
        except ReadError as e:
            raise ObserveError(str(e)) from e
        finally:
            if hub is not None:
                clients=[hub.top_client,hub.wrist_client]
                hub.stop(stop_wrist_board=True)
                require(not any(getattr(c,"_thread",None) and c._thread.is_alive() for c in clients if c),
                        "相机线程尚未确认释放，请先检查 K230 状态")
                camera_preflight()
                _,boards=board_readings()
                require(all(x["closed"] is True for x in boards.values()),"相机停止未确认，请复核板端状态")
                final["boards"]=boards
            if dev is not None:final["reads"]=dev.counts
            emit(dict(event="released",stats=stats,**final))

def main():
    parser=argparse.ArgumentParser(description="Dummy Studio X 设备观察子进程")
    parser.add_argument("--root",type=Path,required=True)
    parser.add_argument("--observe",choices=["ref","dual"],required=True)
    args=parser.parse_args()
    require(sys.platform=="win32","本机 USB 驱动需要 Windows")
    stop=threading.Event()
    def cancelled():
        try:os.read(sys.stdin.fileno(),1)
        finally:stop.set()
    threading.Thread(target=cancelled,name="studio-lease",daemon=True).start()
    try:
        run(args.root.resolve(),args.observe=="dual",stop)
    except Exception as exc:
        kind=type(exc).__name__
        message=str(exc) if isinstance(exc,ObserveError) else {
            "LockBusyError":"正在执行三机电源检查，请稍后重试",
            "USBError":"USB 通信失败或接口被占用，请检查 REF 连接",
            "NoBackendError":"未找到 Windows 的 libusb 支持",
            "ModuleNotFoundError":"当前 Python 缺少相机或 USB 驱动依赖",
            "SerialException":"相机端口已被占用或不可访问",
        }.get(kind,"观察预检或设备通信失败，请确认主控及相机未被占用")
        send(dict(event="error",message=message,reason=kind))
        return 2
    finally:stop.set()
    return 0

if __name__=="__main__":
    raise SystemExit(main())
