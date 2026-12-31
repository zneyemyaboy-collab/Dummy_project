"""One bounded J1 return test using the native engine. No autonomous enable or recovery."""
import argparse, json, time, sys, datetime
from dataclasses import asdict
from pathlib import Path
from j1_plan import approved, REST
from dummy_driver.ref_motion import run,Plan,RefError,Cancelled,arrived,confirm_limit_sample
from dummy_driver.ref_native import usb_device
from dummy_driver.checks import delta_deg,in_range

def check_proof(rows):
    if len(rows)<2:
        raise RefError('missing target evidence')
    for row in rows:
        if (row['enabled']!=1 or row['mode']!=2 or row['finished']!=126 or
                row['standby'] or row['fault'] or row['watchdog'] or row['stream'] or
                delta_deg(row['actual'],REST)>.08 or delta_deg(row['target'],REST)>1e-5):
            raise RefError("实机未稳定在已核准的 Resting")
        if any(not a[5] or a[6] or a[3]>=25000 for a in row['diag']):
            raise RefError("关节回包异常")
    stamp=datetime.datetime.fromisoformat(rows[-1]['time']).timestamp()
    if not 0<=time.time()-stamp<60:
        raise RefError("当前目标复核已过期")


def trial(dev,plan,log,stop):
    if plan!=approved():
        raise RefError("轨迹与现场核准的 1 度往返不匹配")
    history=log['samples']=[]
    def monitor(index,t,s,target):
        history.append(dict(**asdict(s),index=index,t=t,goal=target,rtt=dev.rtt_ms))
        if stop.exists():
            raise Cancelled()
        if not 0<=target[0]<=1 or tuple(target[1:])!=REST[1:]:
            raise RefError("试验目标超范围")
        if not -.09<=s.q[0]<=1.09 or delta_deg((0.,*s.q[1:]),REST)>.10:
            raise RefError("反馈异常，停止发送")
    if stop.exists():raise Cancelled()
    result=run(dev,plan,monitor)
    peak=max(x['q'][0] for x in history)
    if not .91<=peak<=1.09 or not result['stream_idle']:
        raise RefError("未确认往返顶点和空闲状态")
    result["peak_j1"]=peak
    log['result']=result
    return result


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--record",type=Path,required=True)
    ap.add_argument("--proof",type=Path)
    ap.add_argument("--execute-reviewed",type=Path)
    ap.add_argument("--simulate",action="store_true")
    args=ap.parse_args()
    log={"simulated":args.simulate}
    stop=args.record.parent/"STOP"
    if args.simulate and not args.execute_reviewed:
        sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
        from twin import Model
        m=Model()
        try:print(trial(m.device(),approved(),log,stop))
        finally:m.close()
    elif args.execute_reviewed and not args.simulate and args.proof:
        plan=Plan.from_dict(json.loads(args.execute_reviewed.read_text(encoding="utf8")))
        if plan!=approved():raise RefError("禁止执行其它轨迹")
        if not sys.stdin.isatty() or input("现场核准 J1 正转 1 度并返回，输入 J1-1-REST 确认单次执行：")!="J1-1-REST":
            raise SystemExit("未授权")
        # Limit priority changes to this short-lived process. Never use realtime priority.
        if sys.platform=="win32":
            import ctypes
            from ctypes import wintypes as wt
            k=ctypes.windll.kernel32
            k.GetCurrentProcess.restype=wt.HANDLE
            k.SetPriorityClass.argtypes=(wt.HANDLE,wt.DWORD)
            log["above_normal"]=bool(k.SetPriorityClass(k.GetCurrentProcess(),0x8000))
        rows=json.loads(args.proof.read_text(encoding="utf8"))
        check_proof(rows)
        with args.record.open("x",encoding="utf8") as fp:
            try:
                with usb_device(writable=True) as dev:
                    check_proof(rows)
                    # Inspect a full stationary window before allowing any parameter write.
                    prev=None
                    log["precheck"]=[]
                    for i in range(150):
                        dev.sleep(.02)
                        s=dev.snapshot()
                        log["precheck"].append(dict(**asdict(s),rtt=dev.rtt_ms))
                        s.validate(prev,motion=True)
                        dev.fresh(s)
                        s=confirm_limit_sample(dev,s,plan)
                        if (not arrived(s) or not in_range(s.q) or
                                delta_deg(s.q,REST)>.08):
                            raise RefError("静止窗口未通过")
                        prev=s
                    check_proof(rows)
                    print("预检通过，执行一次已核准的往返",flush=True)
                    try:print(trial(dev,plan,log,stop),flush=True)
                    finally:
                        log.update(sent=dev.sent,stop_confirmed=dev.stop_confirmed,edges=[asdict(x) for x in getattr(dev,"edge_observations",[])])
            except BaseException as exc:
                log["error"]=repr(exc)
                raise
            finally:
                json.dump(log,fp,ensure_ascii=False)
    else:ap.error("选择离线模拟或提供审核文件与当前目标复核")
if __name__=="__main__":main()
