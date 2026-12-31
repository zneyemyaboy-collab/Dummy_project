"""俯视相机采集与复核。独立于腕部视觉和机械臂通信，不接收运动指令。"""

from __future__ import annotations

import json
import time
from uuid import uuid4

import numpy as np
from serial.tools import list_ports

from tools.calibration import cam_top_plane as plane
from tools.calibration.cam_top_intrinsics import solve_intrinsics
from tools.imitation.cameras import CamTopClient
from tools.imitation.config import CAM_TOP_OTG_VID_PID, detect_hardware_ports
from workbench.top_camera_store import CalibrationStore


FIT, VERIFY = 16, 8
MAX_AGE_S = 0.55
MAX_DRIFT_PX = plane.LIMITS["max_drift_px"]


def camera_client():
    ports = list(list_ports.comports())
    found = detect_hardware_ports(ports)
    if sum((p.vid, p.pid) == CAM_TOP_OTG_VID_PID for p in ports) != 1:
        raise ValueError("请接入唯一一台俯视 K230 的 USB OTG 数据线，再打开预览。")
    # 不猜测控制串口。只允许驱动使用按俯视板 CH342 序列号识别出的控制通道。
    return CamTopClient(found.cam_top_otg, ctrl_port=found.cam_top_ctrl, skip=1, legacy_jpeg=True)


class TopCameraSession:
    """串行处理一条俯视图像流。标定只生成候选，启用前再核对当前画面。"""

    def __init__(self, store=None):
        self.store = store or CalibrationStore()
        self.board = self.store.board
        self.active = {k: self.store.active(k) for k in ("plane", "intrinsics")}
        self.views = []
        self.batch = None
        self.reset_stream()

    def reset_stream(self):
        self.frame = None
        self.observation = {}
        self.drift = None
        self.batch = None
        self.views.clear()
        self.auto = False
        self._stable = []
        self._draft = None
        self.tip = ""

    @property
    def fresh(self):
        return self.frame is not None and 0 <= time.monotonic() - self.frame.mono_time <= MAX_AGE_S

    def _require_frame(self):
        if not self.fresh or len(self.observation) < plane.MIN_MARKERS:
            raise ValueError("请检查实时画面，至少需要 8 个清晰的标签。")

    def begin(self):
        if self.auto:
            raise ValueError("请暂停多角度采集，先把板平放回工作台。")
        self._require_frame()
        if self.batch is not None:
            raise ValueError("正在采集，请稍候。")
        self.batch = []
        self.started = time.monotonic()

    def update(self, frame):
        """返回新生成的平面版本号。跳过重复帧，采集与验证之间留出间隔。"""
        if frame is None or not 0 <= time.monotonic() - frame.mono_time <= MAX_AGE_S:
            self._stable.clear()
            self.frame = self.drift = None
            self.observation = {}
            if self.batch is not None:
                self.batch = None
                raise ValueError("采集中断，恢复实时画面后请重试。")
            return
        if self.frame and frame.seq == self.frame.seq:
            return
        try:
            self.observation = plane.detect(frame.jpeg, self.board)
        except ValueError:
            self.frame = self.drift = self.batch = None
            self.observation = {}
            raise
        self.frame = frame
        result = self.active["plane"]
        self.drift = plane.drift_px(self.observation, result, self.board) if result else None
        if self.auto:
            self._sample_if_still()
            return
        if self.batch is None:
            return
        if time.monotonic() - self.started > 16:
            self.batch = None
            raise ValueError("合格帧不足，请清空标定板并保持静止后重新采集。")
        gap = 1.0 if len(self.batch) == FIT else 0.16
        if self.batch and frame.mono_time - self.batch[-1][0].mono_time < gap:
            return
        if len(self.observation) < plane.MIN_MARKERS:
            return
        self.batch.append((frame, self.observation))
        if len(self.batch) < FIT + VERIFY:
            return
        samples, self.batch = self.batch, None
        frames, obs = zip(*samples)
        report = plane.solve_plane(list(obs[:FIT]), list(obs[FIT:]), self.board)
        intrinsics = self.active["intrinsics"]
        if intrinsics and report["quality"]["accepted"]:
            # 外参只对当前板成立，不合并旧的机械臂基座变换。
            report["intrinsics_version"] = intrinsics["version"]
            try:
                from tools.calibration.cam_top_pose_check import solve_checked_pose
                report["pose"] = solve_checked_pose(list(obs[:FIT]), list(obs[FIT:]), self.board, intrinsics)
            except ValueError as exc:
                report["pose"] = {"quality": {"accepted": False, "reason": str(exc)}}
        return self._save("plane", report, {"fit": list(frames[:FIT]), "verify": list(frames[FIT:])})

    def toggle_auto(self):
        if self.batch is not None or not self.fresh and not self.auto:
            raise ValueError("请先打开实时画面并完成当前采集。")
        self._stable.clear()
        self.auto = not self.auto
        self.tip = "每个姿态停稳约 1 秒" if self.auto else ""

    def _sample_if_still(self):
        # 必须是新帧，且角点在一小段时间内保持稳定。不能把连拍帧当成不同视角。
        frame, obs = self.frame, self.observation
        if len(obs) < 8:
            self.tip = "请露出至少 8 个标签"
            self._stable.clear()
            return
        if len(self.views) >= 40:
            self.auto = False
            self.tip = "已满 40 张，请先求解"
            return
        if self._stable:
            first, reference = self._stable[0]
            ids = obs.keys() & reference.keys()
            if (frame.mono_time - self._stable[-1][0].mono_time > .4 or len(ids) < 8 or
                    np.median(np.linalg.norm([obs[i] - reference[i] for i in ids], axis=-1)) > 2.5):
                self._stable.clear()
        self._stable.append((frame, obs))
        if len(self._stable) < 3 or frame.mono_time - self._stable[0][0].mono_time < .32:
            if not self.tip or self.tip == "请露出至少 8 个标签":
                self.tip = "请稳住标定板"
            return
        self._stable.clear()
        try:
            self.add_view(min_change=17)
        except ValueError:
            self.tip = "换角度或移到画面边缘"
        else:
            self.tip = "已采入，请换姿态"

    def add_view(self, min_change=8):
        self._require_frame()
        if len(self.views) >= 40:
            raise ValueError("已采集 40 张，请先求解或撤回不合适的样本。")
        for _, prev in self.views:
            shared = self.observation.keys() & prev.keys()
            if len(shared) >= 4:
                differences = [self.observation[i] - prev[i] for i in shared]
                if np.median(np.linalg.norm(differences, axis=-1)) < min_change:
                    raise ValueError("这个角度已采过。请改变硬质板的倾角或位置再拍。")
        # 保留此次镜头采集的原片，意外掉线后仍可离线复算。
        if self._draft is None:
            self._draft = self.store.root / "captures" / uuid4().hex
            self._draft.mkdir(parents=True)
        f = self.frame
        image = self._draft / f"{len(self.views):02d}_{f.seq}_{f.board_ms}.jpg"
        image.write_bytes(f.jpeg)
        image.with_suffix(".json").write_text(json.dumps(
            dict(seq=f.seq, board_ms=f.board_ms, pc_time=f.pc_time, markers=len(self.observation)),
            allow_nan=False), encoding="utf-8")
        self.views.append((self.frame, self.observation))

    def solve_views(self):
        self.auto = False
        report = solve_intrinsics([o for _, o in self.views], self.board)
        return self._save("intrinsics", report, {"views": [f for f, _ in self.views]})

    def _save(self, kind, report, batches):
        if not report["quality"]["accepted"]:
            raise ValueError(report["quality"]["reason"])
        return self.store.save(kind, report, batches)

    def activate(self, kind, version):
        if kind == "plane":
            self._require_frame()
            result = self.store.load(version)
            if result["kind"] != kind:
                raise ValueError("请选择俯视平面标定版本。")
            drift = plane.drift_px(self.observation, result, self.board)
            if drift is None or drift > MAX_DRIFT_PX:
                raise ValueError("当前图像与所选版本不符。请重新采集平面。")
        self.active[kind] = self.store.activate(kind, version)
        if kind == "plane":
            self.drift = drift

    def read_point(self, uv):
        if (not self.fresh or self.drift is None or self.drift > MAX_DRIFT_PX
                or len(self.observation) < plane.MIN_MARKERS):
            return None
        return plane.pixel_to_board(uv, self.active["plane"], self.board)
