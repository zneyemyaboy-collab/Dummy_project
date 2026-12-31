"""本机 SDK 仅依赖 Python 标准库。轨迹只在仿真窗口预演。"""
from __future__ import annotations
import copy
import base64
import time
import json
import math
import urllib.request
import urllib.error

DEFAULT_PORT=8792


class StudioError(RuntimeError):
    pass


class _Gripper:
    def __init__(self, owner):
        self.owner=owner

    def set_gap(self,mm):
        return self.owner.add_point(self.owner._last()["q"],gap=mm)

    def open(self):
        return self.set_gap(55.)

    def close(self):
        return self.set_gap(0.)


class Dummy:
    """双击启动 Studio 后直接从 Python 调用。角度为度，位置和开口为毫米。"""
    def __init__(self, mode="simulation", *, port=DEFAULT_PORT, speed=15., engine="local", timeout=680):
        if mode not in ("simulation","observe"):
            raise ValueError("仅支持 simulation 和 observe")
        self.mode=mode
        self._ticket=None
        self._dual=False
        if engine not in ("local","moveit"):
            raise ValueError("engine 可选 local 或 moveit")
        if not isinstance(port,int) or not 1<=port<65536:
            raise ValueError("本机端口无效")
        self.url=f"http://127.0.0.1:{port}/api/"
        self._http=urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self.speed=speed
        self.engine=engine
        self.timeout=timeout
        self.points=[]
        self.boxes=[]
        self.gripper=_Gripper(self)

    def _request(self, route, data=None):
        body=None if data is None else json.dumps(data,allow_nan=False).encode()
        req=urllib.request.Request(self.url+route, data=body,
            headers={"Content-Type":"application/json","X-Dummy-Studio":"1"})
        try:
            with self._http.open(req, timeout=self.timeout) as r:
                return json.load(r)
        except urllib.error.HTTPError as e:
            try:
                message=json.load(e)["error"]
            except Exception:
                message=f"请求失败，HTTP {e.code}"
            raise StudioError(message) from e
        except (urllib.error.URLError,TimeoutError,ConnectionError) as e:
            raise StudioError("请确认 Dummy Studio X 已启动，且端口与上位机一致") from e

    def info(self):
        return self._request("info")

    def _simulation(self):
        if self.mode!="simulation":raise StudioError("观察会话只允许读取，请使用独立的 simulation 实例预演")

    def bench(self):
        """独立的内存 REF 台架。请使用 with 自动结束。"""
        self._simulation()
        return VirtualBench(self)

    def experiment(self,name="grasp"):
        """grasp、plane、recovery、policy、gate 仅查看本机实验数据。"""
        self._simulation()
        return self._request("lab/replay",dict(name=name))

    def selfcheck(self):
        """只在内存里跑内置用例，不启动虚拟机或设备。"""
        self._simulation()
        return self._request("lab/check",{})

    def simulate_grasp(self, *, x=195, y=-55, grams=35, mode="grip"):
        """桌面版可用。重算一次合成定位与 MuJoCo 接触，返回轨迹与统计值。"""
        self._simulation()
        return self._request("lab/grasp",dict(x=x,y=y,grams=grams,mode=mode))

    def connect(self, *, cameras=False):
        """连接本机只读观察。默认只读 REF，不唤醒和启动摄像头。"""
        if self.mode!="observe":raise StudioError("请显式使用 Dummy(mode='observe')")
        if self._ticket and (not cameras or self._dual):return self
        if self._ticket:self.close()
        status=self._request("observe/start",dict(mode="dual" if cameras else "ref"))
        self._ticket=status["ticket"]
        self._dual=bool(cameras)
        return self

    def _reading(self, *, cameras=False, timeout=65., synchronized=False):
        self.connect(cameras=cameras)
        deadline=time.monotonic()+timeout
        try:
            while True:
                state=self._request("observe/poll",dict(ticket=self._ticket,images=cameras,synchronized=bool(synchronized)))
                status=state["phase"]
                if status in ("error","closing","off"):
                    raise StudioError(state.get("message") or "观察已停止")
                if status in ("sleep","watch") and cameras:
                    raise StudioError("设备休眠，未打开相机。请在工作台外按已有流程恢复工作时钟")
                if state.get("sample") and (not cameras or (state.get("images") and state.get("pair"))):
                    return state
                if time.monotonic()>=deadline:
                    raise StudioError(state.get("message") or "暂时没有新鲜的观测数据")
                time.sleep(.045 if status in ("dual","watch") else .15)
        except Exception:
            try:self.close()
            except StudioError:pass
            raise

    def get_state(self):
        """返回完整读数。sample.source 为 ref_live 或 ref_sleep。"""
        return self._reading()

    def get_joints(self, *, allow_sleep=False):
        state=self.get_state()["sample"]
        if state["power"] and not allow_sleep:
            raise StudioError("主控休眠，仅有休眠快照。确认后可使用 allow_sleep=True")
        return state["q"]

    def get_pose(self, *, tool="gripper_center", allow_sleep=False):
        if tool not in ("tcp","gripper_center"):raise ValueError("无效的工具坐标系")
        state=self.get_state()["sample"]
        if state["power"] and not allow_sleep:
            raise StudioError("主控休眠，仅有休眠快照。确认后可使用 allow_sleep=True")
        return state["pose"][tool]

    def get_cameras(self, *, synchronized=False):
        """返回同一对 JPEG 原始字节。synchronized=True 时只返回有前后关节样本的图对。"""
        state=self._reading(cameras=True,synchronized=synchronized)
        return {**{k:base64.b64decode(state["images"][k],validate=True) for k in ("top","wrist")},
                "pair":state["pair"],"sample":state["sample"]}

    def get_camera(self, which):
        if which not in ("wrist","top"):raise ValueError("请选择 wrist 或 top")
        return self.get_cameras()[which]

    def close(self):
        if self._ticket:
            token,self._ticket=self._ticket,None
            self._dual=False
            return self._request("observe/stop",dict(ticket=token))

    def __enter__(self):
        return self

    def __exit__(self,*exc):
        self.close()

    def clear(self):
        self.points=[]
        self.boxes=[]
        return self

    def _last(self):
        if not self.points:
            raise ValueError("请用 home() 或 move_j() 指定起点")
        return self.points[-1]

    def add_point(self, joints, *, gap=None, name=None):
        self._simulation()
        if len(self.points)>=48:
            raise ValueError("单个序列最多 48 个点位")
        q=list(joints)
        if len(q)!=6 or not all(isinstance(x,(int,float)) and not isinstance(x,bool) and math.isfinite(x) for x in q):
            raise ValueError("需要六个有限的关节角度值")
        if gap is None:
            gap=self.points[-1]["gap"] if self.points else 25.
        if not 0<=gap<=60:
            raise ValueError("夹爪开口应在 0 到 60 毫米之间")
        self.points.append(dict(q=q,gap=gap,name=name or f"点位 {len(self.points)+1:02}"))
        return self

    move_j=add_point

    def home(self):
        return self.add_point([0,0,90,0,0,0],name="原点")

    def resting(self):
        return self.add_point([0,-75,180,0,0,0],name="收纳位")

    def add_box(self, center, size, name="障碍物"):
        self._simulation()
        self.boxes.append(dict(center=list(center),size=list(size),name=name))
        return self

    def fk(self,joints=None,*,tool="gripper_center"):
        q=self._last()["q"] if joints is None else list(joints)
        return self._request("fk",dict(q=q,tool=tool))

    def ik(self,xyz,*,rpy=None,seed=None,tool="gripper_center"):
        q=self._last()["q"] if seed is None else list(seed)
        return self._request("ik",dict(q=q,tool=tool,xyz=list(xyz),rpy=rpy))["q"]

    def move_l(self,x,y,z,*,tool="gripper_center",step_mm=5.):
        """按固定方向采样直线，依次求解中间关节点，仅本地仿真。不可达时保持原序列。"""
        if self.engine!="local":
            raise ValueError("MoveIt 关节点规划不能保证直线，请使用 local 或显式指定关节点")
        last=self._last()
        pose=self.fk(tool=tool)
        start=pose["xyz"]
        end=[x,y,z]
        if not 1<=step_mm<=10:
            raise ValueError("直线采样间距应为 1 到 10 毫米")
        count=max(1,math.ceil(math.dist(start,end)/step_mm))
        if count+len(self.points)>48:
            raise ValueError("直线采样超过点位上限，请分段编排")
        samples=[]
        seed=last["q"]
        for i in range(1,count+1):
            target=[a+(b-a)*i/count for a,b in zip(start,end)]
            q=self.ik(target,seed=seed,tool=tool,rpy=pose["rpy"])
            if max(abs(a-b) for a,b in zip(q,seed))>18.:
                raise StudioError("直线附近出现较大关节跳变，请调整起始姿态")
            samples.append(q)
            seed=q
        for q in samples:
            self.add_point(q)
        return self

    def snapshot(self):
        return copy.deepcopy(dict(points=self.points,boxes=self.boxes,engine=self.engine,speed=self.speed))

    def plan(self):
        self._simulation()
        return self._request("plan",self.snapshot())

    def connect_planner(self,*,existing_ubuntu=False):
        """只连接规划服务。existing_ubuntu=True 不管理虚拟机电源。"""
        self._simulation()
        return self._request("ros/attach" if existing_ubuntu else "ros/start",{})

    def disconnect_planner(self,*,release_owned=False):
        """断开本窗口的规划进程。可选项只用于正常关闭本窗口亲自启动的虚拟机。"""
        self._simulation()
        return self._request("ros/stop",dict(release=release_owned is True))

    def preview(self, *, play=True):
        """发布到本机仿真窗口。返回的是发布结果，不代表硬件执行。"""
        self._simulation()
        return self._request("preview",dict(**self.snapshot(),play=bool(play)))

class VirtualBench:
    """和界面使用相同的审查、状态机和内存固件模型，不持有任何设备。"""
    def __init__(self,dummy):
        dummy._simulation()
        self.dummy=dummy
        self.report=None
        self.session=dummy._request("bench/open",{})
        self.key=self.session["key"]

    def _call(self,route,**kwargs):
        if self.key is None:raise StudioError("台架会话已结束")
        response=self.dummy._request("bench/"+route,dict(key=self.key,**kwargs))
        if response.get("execution_allowed") is not False:
            raise StudioError("虚拟台架身份不符")
        return response

    def inspect(self,source="program",*,retime=False,plan=None):
        opts=dict(source=source,retime=retime)
        if source=="program":
            opts["program"]=self.dummy.snapshot()
            if plan is not None:opts["plan"]=plan
        self.report=None
        self.report=self._call("inspect",**opts)
        return self.report

    def command(self,op,**kwargs):
        if op in ("load","run"):
            if not self.report or not self.report["ok"]:raise StudioError("请先检查轨迹")
            kwargs["id"]=self.report["id"]
        return self._call("command",op=op,**kwargs)

    def status(self):
        return self._call("status")

    def wait(self,timeout=30.):
        end=time.monotonic()+timeout
        while True:
            state=self.status()
            if state["phase"] not in ("running","stopping"):return state
            if time.monotonic()>=end:
                self.command("stop")
                raise StudioError("等待台架超时，已请求停止")
            time.sleep(.06)

    def close(self):
        if self.key is not None:
            try:self._call("close")
            finally:self.key=None

    def __enter__(self):
        return self

    def __exit__(self,*exc):
        self.close()
