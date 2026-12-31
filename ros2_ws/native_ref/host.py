"""Windows supervisor. No device is opened without an explicit operating mode."""
import argparse
from contextlib import contextmanager
from dataclasses import asdict
import json
import os
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0,str(HERE))
sys.path.insert(0,str(HERE.parent/"src/dummy_driver"))
from dummy_driver.ref_native import usb_device, SERIAL, CRC, RefError
from dummy_driver.ref_motion import run, Plan, GoalTimeout, Cancelled, idle_errors, MAX_GAP

SSH = ["ssh","-o","BatchMode=yes","-o","ServerAliveInterval=4",
       "-o","ServerAliveCountMax=2","-o","ConnectTimeout=15",
       "-o","StrictHostKeyChecking=yes","-o","IdentitiesOnly=yes",
       "-p","6022","-i",str(Path.home()/".ssh"/"dummy_vm"),"liyq@127.0.0.1"]
ENV = ("cd ~/dummy_ros2_1230 && source /opt/ros/humble/setup.bash && "
       "source install/setup.bash && export ROS_DOMAIN_ID=72 ROS_LOCALHOST_ONLY=1 "
       "OPENBLAS_NUM_THREADS=1 RCUTILS_LOGGING_USE_STDOUT=0 && ")


class Peer:
    """One outstanding request and no replay. All guest commands are fixed locally."""
    def __init__(self,mode,demo,local=False):
        if demo and mode!="simulate":
            raise ValueError("不能在实机调用测试客户端")
        args=["-u","-m","dummy_driver.ref_action","--mode",mode]
        if demo:
            args+=["--demo",demo]
        env=os.environ.copy()
        if local:
            env.update(ROS_LOCALHOST_ONLY="1",ROS_DOMAIN_ID="72",OPENBLAS_NUM_THREADS="1",
                       RCUTILS_LOGGING_USE_STDOUT="0")
            env["PYTHONPATH"]=os.pathsep.join([str(HERE.parent/"src/dummy_driver"),env.get("PYTHONPATH","")])
            command=[sys.executable]+args
        else:
            # The only SSH arguments are fixed, locally checked choices.
            if mode not in ("simulate","live","preview") or demo not in (None,"success","cancel","stall","moveit"):
                raise ValueError("未知模式")
            command=SSH+[ENV+"exec python3 "+" ".join(args)]
        self.proc=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                   cwd=HERE,env=env)
        self.latencies=[]
        self.inbox=queue.Queue(2)
        self._on_inbox=None
        threading.Thread(target=self._read,daemon=True).start()

    def set_inbox_callback(self,callback):
        self._on_inbox=callback

    def _read(self):
        try:
            while True:
                line=self.proc.stdout.readline(300000)
                if not line or not line.endswith(b"\n"):
                    return
                msg=json.loads(line)
                if not isinstance(msg,dict):
                    return
                self.inbox.put(msg,timeout=.5)
                cb=self._on_inbox
                if cb is not None:
                    cb()
        except (ValueError,IOError,queue.Full):
            pass
        finally:
            try:
                self.inbox.put(None,timeout=.5)
                cb=self._on_inbox
                if cb is not None:
                    cb()
            except queue.Full:
                pass

    def recv(self,seconds):
        try:
            obj=self.inbox.get(timeout=seconds)
        except queue.Empty:
            raise TimeoutError("ROS 进程没有按时确认") from None
        if obj is None:
            raise EOFError("ROS 通道已断开或响应无效")
        return obj

    def send(self,**message):
        payload=(json.dumps(message,allow_nan=False,separators=(',',':'))+"\n").encode()
        self.proc.stdin.write(payload)
        self.proc.stdin.flush()

    def ack(self,index,elapsed,frame,target):
        if self.proc.poll() is not None:
            raise EOFError("ROS 进程已结束")
        start=time.perf_counter()
        self.send(kind="feedback",index=index,elapsed=elapsed,actual=frame.q,target=target)
        answer=self.recv(MAX_GAP if index else .8)
        if index:
            self.latencies.append((time.perf_counter()-start)*1000)
        if answer==dict(kind="cancel",index=index):
            raise Cancelled()
        if answer!=dict(kind="next",index=index):
            raise RefError("ROS 确认顺序不符")

    def close(self):
        try:
            self.proc.stdin.close()
        except OSError:
            pass
        try:
            return self.proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            self.proc.terminate()
            self.proc.wait(timeout=5)
            raise RuntimeError("ROS 进程未正常退出")


@contextmanager
def endpoint(mode):
    if mode=="simulate":
        from twin import Model
        model=Model(realtime=True)
        try:
            yield model.device()
        finally:
            model.close()
    elif mode=="live":
        with usb_device(writable=True) as dev:
            yield dev
    else:
        raise ValueError("无效端口类型")


def inspection():
    with usb_device() as dev:
        power=dev.power()
        counts=dev.counters()
        frames=[]
        for _ in range(12):
            frame=dev.snapshot()
            frames.append(dict(**asdict(frame),rtt_ms=round(dev.rtt_ms,3),
                               blocked=idle_errors(frame,dev.rtt_ms)))
            if frame.state or frame.fault:
                break
            dev.sleep(.04)
        return dict(mode="只读",serial=f"{SERIAL:012X}",crc=f"{CRC:04X}",
                    power=power,counters=counts,samples=frames,commands=dev.sent)


def supervise(mode, demo, preview_file=None, reviewed=None,*,local=False,paced=False):
    if paced and mode!="simulate":
        raise RefError("低抖动模式仅允许 simulate")
    if mode=="live" and reviewed is None:
        raise RefError("无本机核准轨迹")
    if mode=="preview" and (not preview_file or preview_file.exists()):
        raise RefError("预览输出需指定新文件")
    if mode=="preview":
        return _connected(mode,demo,preview_file,None,None,local=local)
    with endpoint(mode) as unit:
        if mode=="live":
            from dummy_driver.ref_motion import preflight
            preflight(unit, reviewed)
        return _connected(mode,demo,preview_file,reviewed,unit,local=local,paced=paced)


def _connected(mode,demo,preview_file,reviewed,unit,*,local=False,paced=False):
    if paced and mode!="simulate":
        raise RefError("低抖动模式仅允许 simulate")
    peer=Peer(mode,demo,local)
    record={"mode":mode,"demo":demo,"link":"local" if local else "ssh"}
    if paced:
        record["paced"]=True
    try:
        ready=peer.recv(40)
        if ready.get("kind")!="ready" or ready.get("mode")!=mode:
            raise RefError("ROS 会话类型不符")
        print("ROS 2",ready["action"],flush=True)
        supervisor=None
        try:
            # Verify the actual device before receiving a goal. No delayed
            # goal may be delivered after an extended directory transfer.
            if mode=="preview":
                msg=peer.recv(90)
                if msg.get("kind")!="goal":
                    raise RefError("等待预览时会话已结束")
                plan=Plan.from_dict(msg["plan"])
                with preview_file.open("x",encoding="utf8") as f:
                    json.dump(plan.as_dict(),f,indent=2)
                record.update(status="preview",detail="已保存预览，不执行")
            else:
                msg=peer.recv(90)
                if msg.get("kind")=="cancel_before_start":
                    raise Cancelled()
                if msg.get("kind")!="goal":
                    raise RefError("ROS 请求类型不符")
                plan=Plan.from_dict(msg["plan"])
                if mode=="live" and plan!=reviewed:
                    raise RefError("与本机审核记录不一致")
                if paced:
                    from paced import PacedSupervisor
                    supervisor=PacedSupervisor(peer,mode=mode,unit=unit)
                    try:
                        metrics=run(unit,plan,supervisor.ack,before_step=supervisor.check_active)
                        supervisor.finalize()
                    finally:
                        supervisor.close()
                    record.update(status="ok",detail="经异步反馈确认到位并退出流式",**metrics)
                else:
                    metrics=run(unit,plan,peer.ack)
                    record.update(status="ok",detail="经反馈确认到位并退出流式",**metrics)
        except Cancelled:
            record.update(status="cancel",detail="运动请求已取消")
        except GoalTimeout as exc:
            record.update(status="deadline",detail=str(exc))
        except Exception as exc:
            record.update(status="fault",detail=f"{type(exc).__name__}: {exc}")
        if unit is not None:
            record.update(transmitted=unit.sent,stopped_and_confirmed=unit.stop_confirmed)
        if supervisor is not None:
            record.update(supervisor.metrics())
            record["timing_trace"]=supervisor.timing_trace()
            if supervisor.discarded_late_ack is not None:
                record["discarded_late_ack"]=supervisor.discarded_late_ack
        elif paced:
            record["timing_trace"]={
                "clock":"perf_counter",
                "steps":[],
                "feedbacks":[],
                "anomalies":[],
                "last_before_step_rel_ms":None,
                "terminal_error":{"type":record.get("status"),"message":record.get("detail",""),"t_rel_ms":None},
            }
        if getattr(peer,"latencies",None):
            times=sorted(peer.latencies)
            record.update(ack_median_ms=round(times[len(times)//2],3),
                          ack_max_ms=round(max(times),3))
        peer.send(kind="result",status=record["status"],detail=record["detail"])
        if demo:
            result=peer.recv(8)
            # After a timeout the last in-flight ack can still arrive. It can
            # only be discarded during teardown; it never releases a command.
            if result.get("kind") in ("next","cancel") and (
                    record["status"]=="fault" or (paced and record["status"] in ("deadline","cancel"))):
                record["discarded_late_ack"]=result.get("index")
                result=peer.recv(8)
            record["ros_result"]=result
            expected={"cancel":5,"stall":6}.get(demo,4)
            stall_ok=(record["status"]=="fault" and record.get("discarded_late_ack")==5 and (
                (record.get("feedbacks_sent")==6 and record.get("feedbacks_acked")==5 and
                 unit.sent>=max(5,record.get("last_sent_step",0)) and
                 unit.sent-record.get("last_sent_step",0)<=7 and unit.sent<45)
                if paced else unit.sent==5))
            record["test_passed"]=(result.get("kind")=="verified" and
                result.get("status")==expected and unit.stop_confirmed and
                (not paced or record["status"]=={"cancel":"cancel","stall":"fault"}.get(demo,"ok")) and
                (demo!="stall" or stall_ok))
        return record
    finally:
        try:
            rc=peer.close()
            if rc:
                raise RuntimeError("ROS 节点非正常退出，禁止重试运动")
        except RuntimeError:
            print("退出前的最后状态",record,file=sys.stderr)
            raise


def main():
    ap=argparse.ArgumentParser(description="Dummy REF 直连。无默认写入，模拟完全隔离。")
    opts=ap.add_mutually_exclusive_group()
    opts.add_argument("--simulate",action="store_true",help="只连接固件模型")
    opts.add_argument("--inspect",action="store_true",help="只读 USB 身份、状态及计数")
    opts.add_argument("--preview",type=Path,help="只保存规范化轨迹，不连接设备")
    opts.add_argument("--execute-reviewed",type=Path,help="仅一次已复核轨迹，需要现场本机确认")
    ap.add_argument("--demo",choices=["success","cancel","moveit","stall"],help="模拟专用 ROS 测试客户端")
    ap.add_argument("--paced",action="store_true",help="仅模拟模式：本地 20ms 低抖动定时，异步合并 ROS 反馈与监督")
    ap.add_argument("--report",type=Path)
    ap.add_argument("--ros-local",action="store_true",help="在已加载 ROS 的同台主机启动节点，不经过 SSH")
    a=ap.parse_args()
    if a.demo and not a.simulate:
        ap.error("demo 仅支持 simulate")
    if a.paced and not a.simulate:
        ap.error("paced 仅支持 simulate")
    if a.report and a.report.exists():
        ap.error("报告文件已存在，请指定新文件")
    if a.inspect:
        record=inspection()
    elif a.simulate:
        record=supervise("simulate",a.demo,local=a.ros_local,paced=a.paced)
    elif a.preview:
        record=supervise("preview",None,preview_file=a.preview,local=a.ros_local)
    elif a.execute_reviewed:
        plan=Plan.from_dict(json.loads(a.execute_reviewed.read_text(encoding="utf8")))
        print("将接收一条与已审核文件完全一致的轨迹。驱动不使能电机。")
        print("起点",plan.positions[0],"终点",plan.positions[-1],"时长",plan.times[-1])
        if not sys.stdin.isatty() or input("现场已确认防护、急停、零点和路径，输入单次执行以继续：")!="单次执行":
            raise SystemExit("未授权")
        record=supervise("live",None,reviewed=plan,local=a.ros_local)
    else:
        ap.print_help()
        return
    if a.report:
        with a.report.open("x",encoding="utf8") as f:
            json.dump(record,f,ensure_ascii=False,indent=2)
    print(json.dumps(record,ensure_ascii=False))
    if (record.get("test_passed") is False or
            (not a.demo and record.get("status") in ("fault","deadline"))):
        raise SystemExit(1)


if __name__=="__main__":
    main()
