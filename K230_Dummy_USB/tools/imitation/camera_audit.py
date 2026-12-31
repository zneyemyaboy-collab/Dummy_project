"""只在失能、维护锁定、运动锁定时做双视角接收验收。无运动接口。"""
from __future__ import annotations

import argparse
import ast
from datetime import datetime
import json
from pathlib import Path
import time
import uuid

import numpy as np

from tools.imitation.cameras import DualCameraHub
from tools.imitation.config import ROOT
from tools.imitation.pairing import age_ms, pair_skew_ms, sync_idle
from workbench.wrist_stream import _borrowed, _call

_CHECK = """
import dummy_controller as dc, dummy_stream as ds, sys
def _camera_readiness():
    ctl = dc.get_controller()
    if ctl.state!='READY' or getattr(ctl.protocol,'profile',None) not in ('stream_power','stream_power_rgb') or not ctl.protocol.descriptor_verified:
        return 'NOT_READY'
    au=ctl.authorization_status(False)
    st=ds.read_state(dc.robot())
    if st.flags & 511 or st.fault or st.state or au.get('motion_armed') is not False or au.get('maintenance_armed') is not False:
        return 'ACTIVE'
    if globals().get('_CW_STATE') is not None or globals().get('_HUD') is not None or getattr(sys.modules.get('standby_power'),'_profiles',None) is not None:
        return 'BUSY'
    return repr((st.timestamp_us,st.flags,st.reply_age_ms,st.joints))
"""


def read_locked(hub):
    with hub._wrist_serial() as port, _borrowed(port, uuid.uuid4().hex) as repl:
        status = _call(repl, _CHECK, "_camera_readiness()")
        if not status.startswith("("):
            raise RuntimeError("相机验收拒绝启动，未确认主控失能、授权锁定和相机空闲")
        return ast.literal_eval(status)


def stats(x):
    if not x:
        return {}
    return {k:round(float(v),3) for k,v in zip(("min","p50","p95","p99","max"),np.percentile(x,[0,50,95,99,100]))}


def audit(seconds=60, wrist_skip=1, output=None):
    from tools.calibration import cam_top_plane as plane
    from workbench.top_camera_store import CalibrationStore
    store=CalibrationStore()
    ref=store.active("plane")
    out=output or ROOT/"build"/"camera_audit"/datetime.now().strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True,exist_ok=False)
    result={"seconds":seconds,"wrist_skip":wrist_skip,"release":False,"time":datetime.now().astimezone().isoformat()}
    hub=DualCameraHub(wrist_skip=wrist_skip,log=lambda text:None)
    result["before"]=read_locked(hub)
    print("主控失能、授权锁定。仅启动图传。",flush=True)
    raw={"top":[], "wrist":[]}
    from io import BytesIO
    from PIL import Image
    import queue
    import threading
    jobs = queue.Queue(maxsize=120)
    quality = {name:dict(decoded=0,invalid=0,black=0,skipped=0,luma=[]) for name in raw}
    def decode():
        while True:
            item=jobs.get()
            if item is None:
                return
            k,blob=item
            v=quality[k]
            try:
                with Image.open(BytesIO(blob),formats=["JPEG"]) as image:
                    if image.size!=(640,480):
                        raise ValueError("JPEG size")
                    image.draft("L",(80,60))
                    pixels=image.convert("L").tobytes()
                    avg=sum(pixels)/len(pixels)
                    v["decoded"]+=1
                    v["black"]+=int(avg<5.)
                    v["luma"].append(avg)
            except (ValueError,OSError):
                v["invalid"]+=1
    worker=threading.Thread(target=decode,daemon=True)
    worker.start()
    picks=[]
    observed=[]
    clocks=None
    try:
        hub.start()
        tc,wc=hub.top_client,hub.wrist_client
        clocks=(tc.clock,wc.clock)
        print("俯视编码",tc.encoder,"校时误差估计 ms",tc.clock.error_ms,wc.clock.error_ms,flush=True)
        result["encoder"]=tc.encoder
        result["initial_sync_error_ms"]=[tc.clock.error_ms,wc.clock.error_ms]
        time.sleep(1.0)
        start=time.perf_counter_ns()
        deadline=start+seconds*10**9
        tick=0
        waiting_since=None
        prev=None
        lastseq={}
        next_second=0
        last_pair=None
        while time.perf_counter_ns()<deadline:
            for key,client in (("top",tc),("wrist",wc)):
                frame=client.latest()
                if frame and frame.received_ns>=start and lastseq.get(key)!=frame.seq:
                    raw[key].append((frame.seq,(frame.received_ns-start)/1e6,
                                     (frame.sent_ns-start)/1e6 if frame.sent_ns is not None else None,len(frame.jpeg)))
                    lastseq[key]=frame.seq
                    try:
                        jobs.put_nowait((key,frame.jpeg))
                    except queue.Full:
                        quality[key]["skipped"]+=1
            now=time.perf_counter_ns()
            if now>=start+round(tick*1e9/15):
                if waiting_since is None:
                    waiting_since=now
                t,w=hub.fresh_pair(prev,timeout_ms=0)
                now=time.perf_counter_ns()
                if t and w:
                    prev=t.seq,w.seq
                    picks.append((tick,t.seq,w.seq,pair_skew_ms(t,w),age_ms(t,now),age_ms(w,now)))
                    last_pair=(t,w)
                    if (now-start)/1e9>=next_second:
                        observed.append(t)
                        next_second+=1
                elif now-waiting_since<25_000_000:
                    time.sleep(.001)
                    continue
                else:
                    picks.append((tick,None,None,None,None,None))
                waiting_since=None
                tick+=1
                if tick and tick%450==0:
                    print("采样秒数",tick//15,"有效新图对",sum(v[1] is not None for v in picks),"重连",tc.reconnects,wc.reconnects,flush=True)
            time.sleep(.001)
        result["counts"]={"top_invalid":tc.invalid_packets,"wrist_invalid":wc.invalid_packets,
                          "top_extra":tc.coalesced,"wrist_extra":wc.coalesced,
                          "wrist_stale":wc.expired,"top_reconnects":tc.reconnects,"wrist_reconnects":wc.reconnects}
        result["clocked"]=hub._clocked
        if not last_pair:
            raise RuntimeError("没有合格图像对")
        for f in last_pair:
            (out/(f.name+".jpg")).write_bytes(f.jpeg)
    finally:
        jobs.put(None)
        worker.join(timeout=3)
        for q in quality.values():
            q['luma']=stats(q['luma'])
        result['jpeg']=quality
        try:
            hub.stop()
            result["after"]=read_locked(hub)
            if clocks:
                # 本工具不启动遥操作，收流停止后才可再次访问腕部串口。
                with hub._wrist_serial() as p:
                    wend=sync_idle(p)
                with tc._open_repl() as p:
                    tend=sync_idle(p)
                result["clock_shift_ms"]=[round(end.pc_ms-start.pc_ms-((end.tick-start.tick+(1<<29))%(1<<30)-(1<<29)),3)
                                          for start,end in zip(clocks,(tend,wend))]
            result["release"]=True
        finally:
            (out/"samples.json").write_text(json.dumps(dict(images=raw,pairs=picks),allow_nan=False),encoding="utf8")
            (out/"results.json").write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding="utf8")
            print("证据目录",out,"释放及复核",result["release"])
    for key,samples in raw.items():
        times=np.asarray([x[1] for x in samples])
        result[key]={"seen":len(samples),"seq_rate":(samples[-1][0]-samples[0][0])*1000/(times[-1]-times[0]),
                     "missed_by_sampler":samples[-1][0]-samples[0][0]+1-len(samples),
                     "interval_ms":stats(list(np.diff(times))),"transfer_ms":stats([r-s for _,r,s,_ in samples if s is not None])}
    valid=[v for v in picks if v[1] is not None]
    result["paired"]={"valid":len(valid),"total":len(picks),"unique_top":len({p[1] for p in valid}),
                      "unique_wrist":len({p[2] for p in valid}),"target_hz":15,"new_pair_rate":len(valid)/seconds,
                      "skew_ms":stats([v[3] for v in valid]),"age_ms":stats([max(v[4:]) for v in valid])}
    obs=[plane.detect(f.jpeg,store.board) for f in observed]
    if obs:
        board=plane._board_points(store.board)
        area=store.board["board_width_mm"]*store.board["board_height_mm"]
        result["board_coverage"]=stats([plane._area(np.asarray([board[k] for k in o]))/area if o else 0 for o in obs])
        (out/"top_tags.json").write_text(json.dumps([{str(k):x.tolist() for k,x in o.items()} for o in obs]),encoding="utf8")
    result["markers"]=stats([len(o) for o in obs])
    if ref:
        result["reference"]=ref["version"]
        result["plane_offset_px"]=stats([d for o in obs if (d:=plane.drift_px(o,ref,store.board)) is not None])
    (out/"results.json").write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding="utf8")
    print(json.dumps(result,ensure_ascii=False))
    return result


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds",type=int,choices=range(5,301),metavar="5..300",default=60)
    parser.add_argument("--wrist-skip",type=int,choices=(1,2,3),default=1)
    args=parser.parse_args()
    audit(args.seconds,args.wrist_skip)

