"""可移植的离线实验回放以及本机支持时的接触重算。"""
from __future__ import annotations

from importlib.util import find_spec
import json
import threading

from .motion import ASSETS

LIBRARY={"grasp":"grasp.json","plane":"plane_validation.json",
         "recovery":"return_case.json","policy":"policy.json","gate":"gate.json"}

class Lab:
    def __init__(self):
        self.busy=threading.Lock()
    def handle(self,route,data):
        live=all(find_spec(name) is not None for name in ("cv2","mujoco"))
        if route=="check":
            if data:raise ValueError("离线自检只使用内置的固定用例")
            if not self.busy.acquire(blocking=False):raise RuntimeError("请等待当前实验结束")
            try:
                from .diagnostics import selfcheck
                return selfcheck()
            finally:self.busy.release()
        if route=="replay":
            name=data.get("name")
            if set(data)!={"name"} or not isinstance(name,str) or name not in LIBRARY:
                raise ValueError("请选择已有的离线实验")
            file=ASSETS/LIBRARY[name]
            if not file.is_file():raise RuntimeError("本机缺少这份实验记录")
            result=json.loads(file.read_text(encoding="utf8"))
            return {**result,"replay":True,"can_compute":live,"execution_allowed":False}
        if route=="grasp":
            if not live:raise RuntimeError("此版本提供五组物理回放。自定义实验请使用带 MuJoCo 与 OpenCV 的桌面入口")
            if not self.busy.acquire(blocking=False):raise RuntimeError("已有接触实验正在计算")
            try:
                from .physics import experiment
                return {**experiment(data),"replay":False}
            except ImportError as ex:
                raise RuntimeError("本地物理依赖未能加载，可继续使用存档回放") from ex
            finally:
                self.busy.release()
        raise ValueError("未知的离线实验")
