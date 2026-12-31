"""Windows 观察会话的上位机侧。采集子进程单向供数，不提供原始命令或设备参数通道。"""
from __future__ import annotations
from collections import deque
import base64
import json
import math
import os
from pathlib import Path
import secrets
import struct
import subprocess
import sys
import threading
import time
import numpy as np

from .motion import LIMITS,PRESETS,as_rpy,frames,vector

SAMPLE_LOST_MS=300.
IMAGE_LOST_MS=200.
SKEW_MS=33.
LEASE_S=15.
CAMERAS=("top","wrist")
# 只描述相对于当前固件参考窗口的偏差，不代表获得或能够获得运动授权。
START_LIMITS=((-0.1,.1),(-78.2,-74.95),(179.95,183.1),(-.15,.15),(-.15,.15),(-.5,.5))

def installed_paths():
    package=Path(__file__).resolve().parent
    return next((p for p in package.parents if (p/"ros2_ws/native_ref/live_feed.py").is_file()
                 and (p/"K230_Dummy_USB/tools/imitation/dual_usb.py").is_file()),None)

def launch_command(root,mode):
    if mode not in ("ref","dual"):
        raise ValueError("无效的观察类型")
    if sys.platform!="win32" or root is None:
        raise RuntimeError("本机 USB 观察需使用 Windows 的完整 Dummy 工程")
    if getattr(sys,"frozen",False):
        py=Path(os.environ.get("ProgramFiles",r"C:\Program Files"))/"Python311/python.exe"
    else:
        py=Path(sys.executable).with_name("python.exe")
    worker=Path(__file__).with_name("watch_ref.py")
    if not py.is_file() or not worker.is_file():
        raise RuntimeError("未找到本机观察所需的 Python 或采集模块")
    return [str(py),"-E","-B","-X","utf8","-u",str(worker),"--root",str(root),"--observe",mode]

def _read_exact(stream,count):
    buf=bytearray()
    while len(buf)<count:
        chunk=stream.read(count-len(buf))
        if not chunk:
            raise EOFError
        buf+=chunk
    return bytes(buf)

def get_packet(stream):
    head,first,second=struct.unpack("<III",_read_exact(stream,12))
    if not 0<head<=16384 or max(first,second)>1048576:
        raise ValueError("观察数据长度无效")
    msg=json.loads(_read_exact(stream,head))
    if not isinstance(msg,dict) or ("pair"==msg.get("event"))!=bool(first and second) or bool(first)!=bool(second):
        raise ValueError("观察消息格式异常")
    return msg,_read_exact(stream,first),_read_exact(stream,second)

def actual_pose(q):
    # 实测和编辑使用两条路径。这里使用原始角度，禁止将越限值夹到滑杆范围中。
    q=vector(q,6,"关节实测",1000).tolist()
    links=frames(q)
    result={}
    for name in ("tcp","gripper_center"):
        m=links[name]
        result[name]={"xyz":m[:3,3].round(5).tolist(),"rpy":as_rpy(m[:3,:3]).round(5).tolist()}
    return {"q":q,"pose":result,"rest_delta":[round(v-ref,5) for v,ref in zip(q,PRESETS["resting"])],
            "limit_axes":[i+1 for i,(v,(lo,hi)) in enumerate(zip(q,LIMITS)) if not lo<=v<=hi],
            "start_axes":[i+1 for i,(v,(lo,hi)) in enumerate(zip(q,START_LIMITS)) if not lo<=v<=hi]}

def image_shape(b):
    """只读 JPEG SOF。限定尺寸，避免把截断或其他格式作为有效画面。"""
    if not b.startswith(b"\xff\xd8\xff") or not b.endswith(b"\xff\xd9"):
        return None
    i=2
    while i+4<len(b):
        if b[i]!=255:return None
        while i<len(b) and b[i]==255:i+=1
        if i>=len(b):return None
        code=b[i]
        i+=1
        length=int.from_bytes(b[i:i+2],"big")
        if length<2 or i+length>len(b):return None
        if code in (0xc0,0xc1,0xc2) and length>=8:
            h,w=struct.unpack_from(">HH",b,i+3)
            return (w,h)
        if code in (0xda,0xd9):break
        i+=length
    return None

def matched_joints(history,stamp):
    older=None
    for e in history:
        t=e["received_ns"]
        if older is not None and older["received_ns"]<=stamp<=t:
            gap=t-older["received_ns"]
            if 0<gap<=80_000_000 and e["number"]==older["number"]+1:
                s=(stamp-older["received_ns"])/gap
                return [round(a+s*(b-a),5) for a,b in zip(older["q"],e["q"])]
            return None
        older=e
    return None

class StreamCache:
    """最多 12 个关节帧和 4 对 JPEG，用前后样本插值，不保存实拍图像。"""
    def __init__(self,mode):
        self.mode=mode
        self.phase="checking"
        self.message=""
        self.boards={}
        self.history=deque(maxlen=12)
        self.first_ns=None
        self.pair=None
        self.buffer=deque(maxlen=4)
        self.poses=None
        self.pairs=0
        self.rejected=0
        self.received=0
        self.release=None
        self.updated=time.monotonic()
        self.started=self.updated

    def ingest(self,data,top=b"",wrist=b""):
        event=data.get("event")
        self.updated=time.monotonic()
        if event=="phase":
            phase=data["phase"]
            if phase not in ("checking","identity","starting","watch","sleep","dual"):
                raise ValueError("未知观察状态")
            self.phase=phase
            self.message=data.get("message","")[:220]
        elif event=="boards":
            self.boards=data["boards"]
        elif event=="sample":
            if any(type(data[k]) is not int for k in ("tick","flags","state","fault","age_ms","power","number","received_ns")):
                raise ValueError("主控状态格式异常")
            delay=data["rtt_ms"]
            if (data["power"] not in (0,1) or data["flags"]&0x81ff or data["state"] or data["enabled"] is not False
                    or data["fault"] or not 0<=data["age_ms"]<25 or not math.isfinite(delay)
                    or not 0<=delay<25-data["age_ms"]):
                raise ValueError("主控状态、使能或反馈时间检查失败")
            if self.history:
                last=self.history[-1]
                if (data["received_ns"]<=last["received_ns"] or data["power"]!=last["power"]
                      or data["number"]<=last["number"] or not 0<((data["tick"]-last["tick"])&0xffffffff)<0x80000000):
                    raise ValueError("主控时序或电源状态不连续")
            if self.poses is None or data["q"]!=self.poses["q"]:
                self.poses=actual_pose(data["q"])
            if data["number"]>0:
                self.received+=1
                if self.first_ns is None:self.first_ns=data["received_ns"]
            self.history.append(data)
        elif event=="pair" and self.mode=="dual" and self.phase=="dual":
            meta=[data[k] for k in CAMERAS]
            if not all(type(m.get(k)) is int for m in meta for k in ("sent_ns","received_ns","seq")):
                self.rejected+=1
                return
            skew=abs(meta[0]["sent_ns"]-meta[1]["sent_ns"])/1e6
            if (skew>SKEW_MS or image_shape(top)!=(640,480) or image_shape(wrist)!=(640,480)
                or any(not 0<m["sent_ns"]<=m["received_ns"]+5_000_000 or m["seq"]<0
                       or not math.isfinite(m.get("fps",0.)) for m in meta)
                or (self.pair and any(data[k]["seq"]<=self.pair[0][k]["seq"] for k in CAMERAS))):
                self.rejected+=1
                return
            self.pairs+=1
            self.pair=(data,top,wrist)
            self.buffer.append((self.pairs,data,top,wrist))
        elif event=="released":
            self.clear()
            self.phase="closing"
            self.release=data
        elif event=="error":
            self.phase="error"
            self.message=str(data.get("message","设备观察失败"))[:240]
            self.clear()
        else:raise ValueError("采集子进程返回了未识别的消息")

    def clear(self):
        self.history.clear()
        self.pair=None
        self.buffer.clear()
        self.poses=None

    def snapshot(self,want_images=False,after=-1,now_ns=None,*,synchronized=False):
        now=time.perf_counter_ns() if now_ns is None else now_ns
        output=dict(phase=self.phase,mode=self.mode,message=self.message,source="ref_usb",
            sample=None,pair=None,boards=self.boards,received=self.received,pairs=self.pairs,
            rejected=self.rejected,execution_allowed=False)
        if not self.history:
            return output
        f=self.history[-1]
        age=(now-f["received_ns"])/1.e6
        ready=self.phase in ("watch","sleep","dual")
        if not 0<=age<SAMPLE_LOST_MS:
            if ready:output.update(phase="stale",message="关节反馈已过期，实测模型与视频已隐藏")
            return output
        if not ready:return output
        hz=(self.received-1)*1.e9/(f["received_ns"]-self.first_ns) if self.received>1 else 0.
        output["sample"]={**f,**self.poses,"host_age_ms":round(age,1),"hz":round(hz,1),
            "source":"ref_sleep" if f["power"] else "ref_live","grip_mm":None,"motor_temp_c":[None]*6}
        if self.phase!="dual" or self.pair is None:return output
        for number,data,top,wrist in reversed(self.buffer):
            a,b=[data[k]["sent_ns"] for k in CAMERAS]
            camera_age=(now-min(a,b))/1.e6
            if not -5<=camera_age<=IMAGE_LOST_MS:continue
            skew=abs(a-b)/1.e6
            pose_q=matched_joints(self.history,(a+b)//2)
            if synchronized and pose_q is None:continue
            output["pair"]={**data,"id":number,"age_ms":round(max(0,camera_age),2),
                            "skew_ms":round(skew,3),"q":pose_q,"basis":"board_send","mid_ns":(a+b)//2}
            if want_images and number!=after:
                output["images"]={k:base64.b64encode(v).decode("ascii") for k,v in zip(CAMERAS,(top,wrist))}
            break
        return output

class Observation:
    """一次硬件会话，多路只读订阅。失去订阅后关闭管道并等待相机释放。"""
    def __init__(self,root=None,launcher=None):
        self.root=root or installed_paths()
        self.launcher=launcher
        self.lock=threading.RLock()
        self.proc=None
        self.cache=None
        self.clients={}
        self.closing=False
        self.ended=threading.Event()
        self.ended.set()
        self.last_release=None
        self.final=False

    def available(self):
        return bool(self.launcher or (sys.platform=="win32" and self.root))

    def indicator(self):
        """仅返回占用标志，供未加入采集的窗口提示。此操作不维持会话。"""
        with self.lock:
            if self.proc is None:return None
            return dict(mode=self.cache.mode,phase=self.cache.phase)

    def mirror_pair(self, number, midpoint):
        """返回指定图对的不可变引用。绝不建立订阅、刷新租期或从 USB 再取一帧。"""
        if type(number) is not int or type(midpoint) is not int:
            return None
        with self.lock:
            cache = self.cache
            if self.closing or not self.proc or cache.phase != "dual" or not cache.history:
                return None
            now = time.perf_counter_ns()
            if not 0 <= now-cache.history[-1]["received_ns"] < SAMPLE_LOST_MS*1e6:
                return None
            for seq, meta, top, wrist in reversed(cache.buffer):
                if seq != number:
                    continue
                a, b = (meta[k]["sent_ns"] for k in CAMERAS)
                stamp = min(a, b)
                # 浏览器对较大的纳秒整数可能舍入到相邻的 IEEE 754 值。
                if float((a+b)//2) == float(midpoint) and -5e6 <= now-stamp < IMAGE_LOST_MS*1e6:
                    return stamp/1e6, seq, top, wrist
            return None

    def _launch(self,mode):
        if self.launcher:return self.launcher(mode)
        return subprocess.Popen(launch_command(self.root,mode),cwd=self.root,stdin=subprocess.PIPE,
           stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,creationflags=getattr(subprocess,"CREATE_NO_WINDOW",0))

    def start(self,mode):
        if mode not in ("ref","dual"):
            raise ValueError("请选择六轴或双相机观察")
        with self.lock:
            if self.final or self.closing:raise RuntimeError("正在释放上次会话，请稍后重试")
            if not self.available():raise RuntimeError("本机没有 Windows 设备驱动，请在 Windows 桌面端连接")
            if self.proc is not None and mode=="dual" and self.cache.mode!="dual":
                raise RuntimeError("请先断开已有的主控观察，再打开双相机")
            if len(self.clients)>=12:raise RuntimeError("观察客户端过多")
            ticket=secrets.token_hex(20)
            if self.proc is None:
                self.clients.clear()
                self.cache=StreamCache(mode)
                self.last_release=None
                self.proc=self._launch(mode)
                self.ended.clear()
                self.clients[ticket]=(mode,time.monotonic())
                threading.Thread(target=self._reader,args=(self.proc,self.cache),name="ref-telemetry",daemon=True).start()
                threading.Thread(target=self._lease,args=(self.proc,),name="ref-timeout",daemon=True).start()
            else:
                self.clients[ticket]=(mode,time.monotonic())
            return dict(ticket=ticket,mode=mode,lease_s=LEASE_S)

    def _reader(self,proc,cache):
        error=""
        try:
            while True:
                packet=get_packet(proc.stdout)
                with self.lock:
                    if self.proc is not proc:break
                    if not self.closing or packet[0].get("event") in ("released","error"):
                        cache.ingest(*packet)
        except EOFError:
            pass
        except Exception:
            error="收到无效反馈，已关闭本次观察"
            with self.lock:self._signal()
        finally:
            try:
                if proc.stdin and not proc.stdin.closed:proc.stdin.close()
                proc.stdout.close()
                rc=proc.wait(timeout=12)
            except Exception:
                rc=-1
            with self.lock:
                if self.proc is proc:
                    if not self.closing or rc or error:
                        cache.phase="error"
                        cache.message=error or cache.message or "采集进程意外中断，设备状态未知"
                    else:cache.phase="off"
                    cache.clear()
                    self.last_release=cache.release
                    self.closing=False
                    self.proc=None
                    self.ended.set()

    def _signal(self):
        if self.proc and not self.closing:
            self.closing=True
            self.cache.clear()
            self.cache.phase="closing"
            try:self.proc.stdin.close()
            except OSError:pass

    def _expire(self,now):
        for k,(_,last) in list(self.clients.items()):
            if now-last>=LEASE_S:self.clients.pop(k,None)
        if self.proc and (not self.clients or (self.cache.mode=="dual" and not any(
               mode=="dual" for mode,_ in self.clients.values()))):
            self._signal()

    def _lease(self,proc):
        while not self.ended.wait(.4):
            with self.lock:
                if self.proc is not proc:return
                now=time.monotonic()
                self._expire(now)
                if now-self.cache.updated>80 and not self.closing:
                    self.cache.message="观察超时，正在退出"
                    self._signal()
                if self.closing and now-self.cache.updated>110:
                    if proc.poll() is None:proc.terminate()
                    return

    def _client(self,token):
        if not isinstance(token,str) or token not in self.clients:
            raise ValueError("观察会话已结束，请重新连接")
        return self.clients[token][0]

    def poll(self,token,images=False,after=-1,synchronized=False):
        with self.lock:
            self._expire(time.monotonic())
            mode=self._client(token)
            self.clients[token]=(mode,time.monotonic())
            state=self.cache.snapshot(images and mode=="dual",after,synchronized=synchronized)
            if mode=="ref":
                state["pair"]=None
            return state

    def release(self,token):
        with self.lock:
            if isinstance(token,str) and len(token)==40 and token not in self.clients:
                return dict(connected=self.proc is not None,released=None,message="会话已结束")
            self._client(token)
            self.clients.pop(token)
            self._expire(time.monotonic())
            closing=self.closing
        if closing and not self.ended.wait(72):
            raise RuntimeError("相机还未确认退出，请等待并检查守护状态")
        with self.lock:
            error=self.cache.message if self.cache and self.cache.phase=="error" else ""
            return dict(connected=self.proc is not None,released=self.last_release,message=error)

    def handle(self,op,body):
        if op=="start":
            return self.start(body.get("mode"))
        if op=="poll":
            last=body.get("after",-1)
            if type(last) is not int or last< -1:raise ValueError("无效的图像序号")
            return self.poll(body.get("ticket"),body.get("images") is True,last,body.get("synchronized") is True)
        if op=="stop":
            return self.release(body.get("ticket"))
        raise ValueError("观察接口只支持连接、取数和断开")

    def close(self):
        with self.lock:
            self.final=True
            self.clients.clear()
            self._signal()
        self.ended.wait(80)
