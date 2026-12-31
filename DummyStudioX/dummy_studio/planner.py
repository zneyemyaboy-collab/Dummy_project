"""Windows 走已登记的 VirtualBox + SSH；Ubuntu 直接使用本机工作区。"""
from __future__ import annotations
import json
import os
from pathlib import Path
import queue
import re
import shlex
import shutil
import subprocess
import sys
import threading
import time
from collections import deque

from .motion import MODEL, MAX_SAMPLES, angles, scalar, interpolate
from .collision import Scene

QUIET={"creationflags":getattr(subprocess,"CREATE_NO_WINDOW",0)}
VM_BOOT_TIMEOUT=420.
VM="SwitchPi_dummy"
DEFAULT_WS="dummy_ros2_1230"
WORKER=Path(__file__).with_name("ros_worker.py")
ENV_SETUP="export ROS_DOMAIN_ID=83 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 RCUTILS_LOGGING_USE_STDOUT=0 PYTHONUNBUFFERED=1"
VM_PREFIX="cd ~/dummy_ros2_1230 && source /opt/ros/humble/setup.bash && source install/setup.bash && "+ENV_SETUP+" && "
SSH=["ssh","-T","-o","BatchMode=yes","-o","ServerAliveInterval=5","-o","ServerAliveCountMax=3",
     "-o","ConnectTimeout=4","-o","StrictHostKeyChecking=yes","-o","IdentitiesOnly=yes","-o","LogLevel=ERROR",
     "-p","6022","-i",str(Path.home()/".ssh"/"dummy_vm"),"liyq@127.0.0.1"]

def vbox(*args,timeout=12):
    program=Path(os.environ.get("ProgramFiles",r"C:\Program Files"))/"Oracle/VirtualBox/VBoxManage.exe"
    exe=str(program) if program.exists() else shutil.which("VBoxManage")
    if not exe:
        raise RuntimeError("没有找到 VirtualBox，可继续使用本地预演")
    p=subprocess.run([exe,*args],stdin=subprocess.DEVNULL,capture_output=True,timeout=timeout,**QUIET)
    if p.returncode:
        if b"E_ACCESSDENIED" in p.stderr or b"0x80070005" in p.stderr:
            raise RuntimeError("当前进程无权管理 VirtualBox。可连接已启动的 Ubuntu，或用桌面快捷方式自动启动")
        raise RuntimeError("VirtualBox 无法访问 SwitchPi_dummy，请检查虚拟机是否可用")
    return p.stdout.decode("utf8","replace")

def vm_info():
    text=vbox("showvminfo",VM,"--machinereadable")
    return {k:v for k,v in re.findall(r'^([^\s=]+)="(.*?)"\s*$',text,flags=re.M)}

def check_vm(settings):
    if settings.get("VMState") not in ("running","poweroff"):
        raise RuntimeError("Ubuntu 未处于正常开机或关机状态，请检查 VirtualBox")
    if any(k.startswith("USBFilterActive") and v!="off" for k,v in settings.items()):
        raise RuntimeError("Ubuntu 配有活动的 USB 自动接管规则，已阻止自动启动")
    if not any(k.startswith("Forwarding(") and v.endswith(",tcp,127.0.0.1,6022,,22") for k,v in settings.items()):
        raise RuntimeError("SwitchPi_dummy 的本机 SSH 转发配置有变，请检查 6022 端口")


def validate_result(plan,request):
    if not isinstance(plan,dict) or plan.get("source")!="moveit":
        raise ValueError("规划结果来源有误")
    rows=plan.get("rows")
    marks=plan.get("marks")
    pts=request["points"]
    if not isinstance(rows,list) or not 2<=len(rows)<=MAX_SAMPLES or not isinstance(marks,list) or len(marks)!=len(pts):
        raise ValueError("规划轨迹长度无效")
    previous=-1.
    for row in rows:
        if not isinstance(row,list) or len(row)!=8 or row[7]!=25:
            raise ValueError("规划采样点格式有误")
        t=scalar(row[0],"轨迹时间",0,3600)
        if t<=previous:
            raise ValueError("轨迹时间必须严格递增")
        previous=t
        row[1:7]=angles(row[1:7]).tolist()
    if rows[0][0]!=0 or marks[0]!=0 or marks[-1]!=rows[-1][0]:
        raise ValueError("轨迹时间与点位时间不匹配")
    by_time={r[0]:r for r in rows}
    previous=-1.
    for t,pt in zip(marks,pts):
        scalar(t,"点位时间",0,3600)
        if t<=previous or t not in by_time or max(abs(x-y) for x,y in zip(by_time[t][1:7],pt["q"]))>.025:
            raise ValueError("MoveIt 轨迹未经过指定点位")
        previous=t
    return plan


class Planner:
    def __init__(self):
        self.lock=threading.RLock()
        self.proc=None
        self.phase="idle"
        self.note=""
        self.started_vm=None
        self.attach_only=False
        self.remote=sys.platform=="win32"
        self.log=deque(maxlen=12)
        self.cancelled=threading.Event()

    def status(self):
        if self.proc and self.proc.poll() is not None and self.phase=="ready":
            self.phase="idle"
        return dict(phase=self.phase,note=self.note,backend="vm" if self.remote else "ubuntu",
                    owned=self.started_vm is not None,attached=self.attach_only)

    def _prepare_vm(self):
        if not Path(SSH[-2]).is_file() or not shutil.which("ssh"):
            raise RuntimeError("缺少已配置的 dummy_vm SSH 身份或 OpenSSH")
        if self.attach_only:
            if self.started_vm is not None:raise RuntimeError("请先断开本窗口启动的 Ubuntu")
            self._wait_for_workspace(14.)
            return
        settings=vm_info()
        check_vm(settings)
        if settings["VMState"]=="poweroff":
            self.phase="boot"
            vbox("startvm",VM,"--type","headless",timeout=55)
            now=vm_info()
            self.started_vm=(now.get("UUID"),now.get("VMStateChangeTime"))
        self._wait_for_workspace(VM_BOOT_TIMEOUT)

    def _wait_for_workspace(self,timeout):
        # 已有后台只经固定的 SSH 连接访问。永不启动、恢复或关闭其宿主机。
        self.phase="ssh"
        began=time.monotonic()
        deadline=began+timeout
        while not self.cancelled.is_set():
            seconds=int(time.monotonic()-began)
            self.note=(f"连接已有 Ubuntu · {seconds} 秒。只使用本机 SSH，不操作虚拟机电源。" if self.attach_only else
                       f"等待 Ubuntu 的本机 SSH 服务 · {seconds} 秒。可以继续离线编辑，或在此取消。"
                       if seconds<90 else f"Ubuntu 仍在启动 · 已等 {seconds} 秒。启动较慢时请保留后台，最久等待 {int(VM_BOOT_TIMEOUT)} 秒。")
            try:
                p=subprocess.run([*SSH,"test -r ~/dummy_ros2_1230/install/setup.bash && test -r /opt/ros/humble/setup.bash"],
                                 stdin=subprocess.DEVNULL,capture_output=True,timeout=8,**QUIET)
                if p.returncode==0:
                    self.note=""
                    return
                if p.returncode==1:
                    raise RuntimeError("Ubuntu 缺少已构建的 dummy_ros2_1230 工作区")
                err=p.stderr.decode("utf8","replace")
                if any(s in err for s in ("Host key verification failed","Permission denied","REMOTE HOST IDENTIFICATION")):
                    raise RuntimeError("SSH 身份校验失败，已停止连接")
            except subprocess.TimeoutExpired:
                pass
            if time.monotonic()>deadline:
                if self.attach_only:
                    raise RuntimeError("已启动的 Ubuntu 未响应本机 SSH。请确认后台已就绪，或使用桌面快捷方式启动")
                raise RuntimeError("Ubuntu 本机 SSH 服务未在等待期内就绪。请检查 SwitchPi_dummy 启动状态。可重试连接或继续离线使用")
            self.cancelled.wait(1.5)
        raise RuntimeError("已取消启动")

    def _command(self):
        if self.remote:
            self._prepare_vm()
            # 仅发送内置的固定脚本。用户点位通过 stdin 的 JSON 数据通道传递。
            script=WORKER.read_text("utf-8")
            return [*SSH,VM_PREFIX+"exec /usr/bin/python3 -u -c "+shlex.quote(script)]
        ws=Path(os.environ.get("DUMMY_ROS_WORKSPACE",Path.home()/DEFAULT_WS)).expanduser()
        setup=ws/"install/setup.bash"
        if not setup.is_file():
            raise RuntimeError("请提供已编译工作区路径 DUMMY_ROS_WORKSPACE")
        command=('source /opt/ros/humble/setup.bash && source "$1" && '+ENV_SETUP+
                 ' && exec /usr/bin/python3 -u "$2"')
        return ["bash","-c",command,"studio",str(setup),str(WORKER)]

    def _reader(self,stream,ch,errors):
        try:
            for line in stream:
                if line.startswith(b"DSX "):
                    ch.put(json.loads(line[4:]))
                else:
                    errors.append(line.decode("utf-8","replace")[-400:].strip())
        finally:
            ch.put(None)

    def _response(self,timeout):
        end=time.monotonic()+timeout
        while not self.cancelled.is_set():
            try:
                reply=self.messages.get(timeout=.35)
            except queue.Empty:
                if time.monotonic()>end:
                    raise TimeoutError("等待 MoveIt 2 超时，已断开本次服务")
                continue
            if reply is None:
                raise RuntimeError("Ubuntu 规划进程已退出，请检查 ROS 2 工作区")
            if "error" in reply:
                raise ValueError(reply["error"])
            return reply
        raise RuntimeError("已取消规划")

    def start(self,*,attach=None):
        with self.lock:
            if attach and (not self.remote or self.started_vm is not None):
                raise ValueError("只允许在 Windows 上连接独立运行的 Ubuntu 后台")
            if self.proc and self.proc.poll() is None and self.phase=="ready":
                return self.status()
            self._close()
            if attach is not None:self.attach_only=bool(attach)
            self.cancelled.clear()
            self.log.clear()
            self.note=""
            try:
                command=self._command()
                if self.cancelled.is_set():
                    raise RuntimeError("已取消启动")
                self.phase="loading"
                self.proc=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                           stderr=subprocess.STDOUT,**QUIET)
                self.messages=queue.Queue()
                threading.Thread(target=self._reader,args=(self.proc.stdout,self.messages,self.log),
                                 name="studio-ros-response",daemon=True).start()
                info=self._response(124)
                if not info.get("ready") or info.get("domain")!="83":
                    raise RuntimeError("ROS 2 独立规划服务状态有误")
                if any(info.get(k)!=MODEL[k] for k in ("urdf","srdf")):
                    raise RuntimeError("Ubuntu 与 Studio 的 V2B 模型或语义文件版本不同，已中止规划")
                if self.attach_only:self.note="已连接现有 Ubuntu。断开只会停止本次规划进程，不会关闭虚拟机。"
                self.phase="ready"
                return self.status()
            except Exception as e:
                self._close()
                self.phase="error"
                self.note=str(e)
                raise

    def _close(self):
        proc,self.proc=self.proc,None
        if proc:
            try:
                if proc.poll() is None:
                    proc.stdin.close()
                    proc.wait(timeout=23)
            except (OSError,subprocess.TimeoutExpired):
                if proc.poll() is None:
                    proc.terminate()
                    proc.wait(timeout=7)
            finally:
                proc.stdout.close()
                if not proc.stdin.closed:
                    proc.stdin.close()
        self.phase="idle"

    def close(self,release=False):
        self.cancelled.set()
        with self.lock:
            self._close()
            self.note=""
            self.attach_only=False
            # 仅恢复由本次窗口从关机状态启动且仍未换过会话的后台。
            # ACPI 交给 Ubuntu 正常关机，绝不强制断电。
            if release and self.started_vm is not None:
                s=vm_info()
                if (s.get("VMState")=="running" and s.get("SessionName")=="headless"
                    and self.started_vm==(s.get("UUID"),s.get("VMStateChangeTime"))
                    and all(self.started_vm)):
                    vbox("controlvm",VM,"acpipowerbutton")
                    self.note="已请求 Ubuntu 正常关机"
                self.started_vm=None

    def plan(self,request,cancel=None):
        scene=Scene(request["boxes"])
        if request["engine"]=="local":
            result=interpolate(request["points"],request["speed"])
        else:
            if any(p["gap"]!=25. for p in request["points"]):
                raise ValueError("当前 ROS 2 模型的夹爪开口固定为 25 mm。请将各点开口设为 25 mm，或使用本地预演")
            for p in request["points"]:
                hit=scene.check(p["q"],p["gap"])
                if hit:
                    raise ValueError(f"{p['name']} 的{hit[0]}与{hit[1]}包络重叠")
            with self.lock:
                self.start()
                try:
                    self.phase="planning"
                    self.proc.stdin.write((json.dumps(dict(op="plan",**request))+"\n").encode("utf8"))
                    self.proc.stdin.flush()
                    result=validate_result(self._response(16+len(request["points"])*20)["result"],request)
                except ValueError:
                    raise
                except Exception:
                    self._close()
                    raise
                finally:
                    if self.proc:
                        self.phase="ready"
        result["checked"]=scene.audit(result["rows"],cancel)
        return result
