#!/usr/bin/env python3
"""挪动机械臂或标定纸之后，重新求纸面在 Base 下的位姿 ``T_base_board``，同时核对 J4 零点。

相机内参、相机相对手腕的安装外参（随 J5 线性变化）、夹爪 TCP、伺服参考帧都属于机械臂本身，
挪动摆放不影响；只有 ``T_base_board`` 失效。它同时写在两份文件里（必须一致）：
``vision_calibration_active.json`` 与 ``board_in_base_vision_active.json``。

子命令（在 K230_Dummy_USB 下用 .venv-workbench 的 Python 运行）：

  snapshot  不动臂：当前位置静止拍一张标定纸，单帧估计纸面位置变化（粗估，用于后续规划）
  capture   动臂：用粗估纸面检查每个姿态的可见标签数与 50 mm 纸面净空，依次移到这些姿态
            静止拍纸，最后回 resting。必须带 --execute I_UNDERSTAND_MOTION
  solve     离线：拟合“纸面移动”（6 参数）与“纸面移动 + J4 零点”（7 参数），按姿态留一验证
  apply     备份并写入候选 T_base_board（仓库两份文件；--installed 同时写安装版的那两份）
  capture --poses observation   在当前抓取观察位拍纸（新会话），用于 check
  check     离线：活动纸面在每张照片里的预测误差（px），并换算成该视角能看到的标签格上的定位偏差（mm）

数据保存在 calibration_data/board_relocalize/<时间>/，``latest`` 文本文件指向最近一次会话。
"""

from __future__ import annotations

import argparse
import ast
import json
import os
import shutil
import sys
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

SESSIONS = ROOT / "calibration_data" / "board_relocalize"
RESULTS = ROOT / "calibration_data" / "results"
TARGET_FILES = ("vision_calibration_active.json", "board_in_base_vision_active.json")
INSTALLED_RESULTS = Path(os.environ.get("LOCALAPPDATA", "")) / "Programs" / \
    "Dummy K230 Studio" / "_internal" / "calibration_data" / "results"
SPEED_DEG_S = 5.0
CLEARANCE_MM = 50.0
MIN_VISIBLE_TAGS = 10          # 规划：按粗估纸面预测完整落在画面内的标签数
MIN_DETECTED_TAGS = 8          # 拟合：实际检测到的标签数
MAX_PNP_RMS_PX = 1.5           # 单帧 PnP 重投影误差超过即视为检测不可靠
ACCEPT_FIT_RMS_PX = 3.0
ACCEPT_LOO_WORST_PX = 4.0
J4_SIGNIFICANT_DEG = 1.0
# 采集姿态：4 个抓取观察位 + 10-05 标定用过的 6 个高位视角（J4 −6～+10°、J5 5～20°，
# 能把 J4 零点与纸面移动区分开）。贴近纸面的低位视角不用：纸面挪过之后净空与可见性都没把握。
CAPTURE_POSES = (
    ("观察位1（主）", (0.0, -45.0, 150.0, 2.742609, 10.0, 0.0)),
    ("高位A", (-3.0, -35.0, 150.0, 1.0, 12.0, 0.0)),
    ("高位B", (4.0, -35.0, 150.0, 10.0, 5.0, 0.0)),
    ("高位C", (-4.0, -30.0, 145.0, -6.0, 20.0, 0.0)),
    ("高位D", (0.0, -25.0, 140.0, 2.742609, 10.0, 0.0)),
    ("高位E", (2.0, -20.0, 135.0, 7.0, 15.0, 0.0)),
    ("高位F", (0.0, -10.0, 125.0, 3.0, 20.0, 0.0)),
    ("观察位2", (-10.0, -55.0, 165.0, 2.742609, 10.0, 0.0)),
    ("观察位3", (0.0, -65.0, 165.0, 2.742609, 10.0, 0.0)),
    ("观察位4", (15.0, -55.0, 165.0, 2.742609, 10.0, 0.0)),
)
IMAGE_W, IMAGE_H, MARGIN_PX = 400, 240, 3.0


# ---------------------------------------------------------------- 会话目录
def new_session():
    folder = SESSIONS / datetime.now().strftime("%Y%m%d_%H%M%S")
    folder.mkdir(parents=True, exist_ok=True)
    (SESSIONS / "latest").write_text(folder.name, encoding="utf-8")
    return folder


def latest_session():
    pointer = SESSIONS / "latest"
    if not pointer.exists():
        raise SystemExit("还没有会话：先运行 snapshot")
    return SESSIONS / pointer.read_text(encoding="utf-8").strip()


def _load_json(path, default=None):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return default


def _write_json(path, data):
    Path(path).write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")


# ---------------------------------------------------------------- 几何（纯计算，可离线测试）
def rough_board(session):
    """snapshot 得到的单帧粗估纸面；没有时用当前活动纸面。"""
    data = _load_json(session / "snapshot.json", {})
    if data.get("T_base_board_implied"):
        return np.asarray(data["T_base_board_implied"], float), "snapshot"
    model = _load_json(RESULTS / TARGET_FILES[0])
    return np.asarray(model["T_base_board"], float), "active"


def visible_tags(replay, joints, board):
    """按相机模型预测：四角都在画面内（留 3 px）且在相机前方的标签数。"""
    from tools.calibration.replay_board_alignment import _camera_transform

    T_camera_board = np.linalg.inv(_camera_transform(np.asarray(joints, float),
                                                     replay.model)) @ board
    count = 0
    for corners in replay.points.values():
        corners = np.asarray(corners, float)
        in_camera = (T_camera_board[:3, :3] @ corners.T).T + T_camera_board[:3, 3]
        if np.any(in_camera[:, 2] <= 20.0):
            continue
        pixels = replay.project(T_camera_board, corners)
        if (np.all(pixels[:, 0] >= MARGIN_PX) and np.all(pixels[:, 0] <= IMAGE_W - MARGIN_PX)
                and np.all(pixels[:, 1] >= MARGIN_PX)
                and np.all(pixels[:, 1] <= IMAGE_H - MARGIN_PX)):
            count += 1
    return count


def board_change(old, new):
    """新旧纸面差异：原点平移（mm）、转角（度）、纸面中部一点的平移（mm）。"""
    from scipy.spatial.transform import Rotation

    centre = np.array([95.0, 114.0, 0.0, 1.0])      # 纸面中部（5×6 格 A4 标签板）
    rotation = Rotation.from_matrix(old[:3, :3].T @ new[:3, :3]).as_rotvec()
    return {"origin_shift_mm": (new[:3, 3] - old[:3, 3]).round(2).tolist(),
            "centre_shift_mm": ((new @ centre)[:3] - (old @ centre)[:3]).round(2).tolist(),
            "rotation_deg": round(float(np.degrees(np.linalg.norm(rotation))), 3)}


def fit_session(replay, samples, reference=None):
    """拟合两种假设并按姿态留一；返回报告（纯计算）。

    ``reference``：迭代起点（纸面转动很大时用快照粗估值，否则从活动纸面起步可能收敛不到）。
    报告里的 change 始终相对活动纸面。
    """
    active = replay.T_base_board.copy()
    if reference is not None:
        replay.T_base_board = np.asarray(reference, float)
    try:
        return _fit_session(replay, samples, active)
    finally:
        replay.T_base_board = active


def _fit_session(replay, samples, active):
    from scipy.optimize import least_squares

    from tools.calibration.replay_board_alignment import _pose_delta, _residuals, _rms, pose_key

    def build(params):
        kwargs = {"board_delta": _pose_delta(params[:6])}
        if len(params) > 6:
            kwargs["joint_offsets"] = np.r_[0.0, 0.0, 0.0, params[6], 0.0, 0.0]
        return kwargs

    def solve(subset, size):
        result = least_squares(lambda p: _residuals(replay, subset, **build(p)),
                               np.zeros(size), method="lm")
        return result.x

    groups = {}
    for sample in samples:
        groups.setdefault(pose_key(sample), []).append(sample)
    report = {}
    for name, size in (("board_moved", 6), ("board_moved_J4", 7)):
        params = solve(samples, size)
        per_image = {s["name"]: _rms(_residuals(replay, [s], **build(params))) for s in samples}
        loo = {}
        if len(groups) >= 3:
            for key, held in groups.items():
                train = [s for s in samples if pose_key(s) != key]
                held_params = solve(train, size)
                for sample in held:
                    loo[sample["name"]] = _rms(_residuals(replay, [sample], **build(held_params)))
        board = replay.T_base_board @ _pose_delta(params[:6])
        report[name] = {
            "T_base_board": board.tolist(),
            "dJ4_deg": float(params[6]) if size > 6 else 0.0,
            "fit_rms_px": _rms(_residuals(replay, samples, **build(params))),
            "fit_worst_image_px": max(per_image.values()),
            "loo_worst_image_px": max(loo.values()) if loo else None,
            "per_image_px": per_image,
            "loo_px": loo,
            "change": board_change(active, board),
        }
    return report


def verdict(report):
    """判断能否直接采用“纸面移动”的结果；J4 显著时不采用。"""
    moved, with_j4 = report["board_moved"], report["board_moved_J4"]
    reasons = []
    if abs(with_j4["dJ4_deg"]) >= J4_SIGNIFICANT_DEG and (
            with_j4["loo_worst_image_px"] or 0) < 0.8 * (moved["loo_worst_image_px"] or 1e9):
        reasons.append("J4 零点疑似偏移 %+.2f°（加入 J4 后留一误差明显变小），先处理 J4 再定纸面"
                       % with_j4["dJ4_deg"])
    if moved["fit_rms_px"] > ACCEPT_FIT_RMS_PX:
        reasons.append("拟合误差 %.2f px > %.1f px" % (moved["fit_rms_px"], ACCEPT_FIT_RMS_PX))
    if moved["loo_worst_image_px"] is None:
        reasons.append("可用姿态不足 3 组，无法留一验证")
    elif moved["loo_worst_image_px"] > ACCEPT_LOO_WORST_PX:
        reasons.append("留一最差 %.2f px > %.1f px" % (moved["loo_worst_image_px"],
                                                    ACCEPT_LOO_WORST_PX))
    return ("accept" if not reasons else "reject"), reasons


# ---------------------------------------------------------------- 串口与拍照
class Rig:
    """K230 串口会话：读关节、静止拍纸、动臂（复用正式抓取的 GraspRunner 与安全检查）。"""

    def __init__(self, port_name):
        import serial

        from tools.grasp import auto_grasp as ag
        from tools.upload_canmv_files import BAUDRATE, find_k230_port

        self.ag = ag
        self.port = serial.Serial(port=None, baudrate=BAUDRATE, timeout=.1, write_timeout=2)
        self.port.dtr, self.port.rts = False, False
        self.port.port = find_k230_port(port_name)
        self.port.open()
        self.runner = ag.GraspRunner(self.port, emit=print)
        self.capturing = False

    def prepare(self):
        from tools.upload_canmv_files import enter_friendly_repl, prepare_hot_deploy

        enter_friendly_repl(self.port)
        state = self.runner.value("__import__('dummy_controller').get_controller().state")
        if state != "READY":
            raise RuntimeError("Dummy 未就绪：%s" % state)
        prepare_hot_deploy(self.port, stop_vision=True)

    def raw_joints(self):
        from tools.calibration.execute_joint_path import _remote

        return np.asarray(ast.literal_eval(_remote(
            self.port, "repr(__import__('dummy_controller').joint_angles(True,60))",
            "__RELOC__")), float)

    def still_raw_joints(self):
        """不做软件限位检查的静止读数：断电后电机失能下垂（J2≈−78°、J3≈182°）时也能拍快照。"""
        readings = np.array([self.raw_joints() for _ in range(3)])
        if np.ptp(readings, axis=0).max() > 0.1:
            raise RuntimeError("机械臂没有静止：三次读数相差 %.2f°" % np.ptp(readings, axis=0).max())
        return readings.mean(axis=0)

    def photo(self, folder, label, purpose, *, raw=False):
        from tools.calibration.capture_client import (download_capture, request_capture,
                                                      start_capture)

        read = self.still_raw_joints if raw else (lambda: self.ag._stable_joints(self.port))
        if not self.capturing:
            start_capture(self.port, 30)
            self.capturing = True
        before = read()
        remote = request_capture(self.port, label, 95)
        after = read()
        image, metadata = download_capture(self.port, remote, folder)
        data = _load_json(metadata, {})
        data.update(joints_deg=((before + after) / 2).tolist(), joints_before=before.tolist(),
                    joints_after=after.tolist(), camera_mount="eye_in_hand",
                    camera_mount_frame="wrist_before_j6", board_fixed_in_base=True,
                    capture_purpose=purpose)
        _write_json(metadata, data)
        return Path(image), np.abs(after - before).max()

    def move(self, goal, label, board, profile):
        self.stop_photos()
        current = self.ag._stable_joints(self.port)
        clearance = self.ag._board_clear_path(current, np.asarray(goal, float), profile,
                                              board, CLEARANCE_MM)
        self.runner.arm()
        self.runner.value("__import__('dummy_controller').robot_enable(True)")
        self.runner.move(goal, SPEED_DEG_S, label)
        self.runner.lock()
        return clearance

    def stop_photos(self):
        from tools.calibration.capture_client import stop_capture

        if self.capturing:
            stop_capture(self.port)
            self.capturing = False

    def close(self, error=None):
        try:
            if error is not None and (self.runner.motion_may_be_active or self.runner.armed):
                self.runner.recover()
            self.stop_photos()
        finally:
            self.port.close()


def _sample(replay, image):
    sample = replay.sample(Path(image))
    if not sample:
        return None
    return sample


def _sample_summary(sample):
    return {"name": sample["name"], "tags": sample["tags"],
            "pnp_rms_px": round(sample["pnp_rms_px"], 3),
            "model_rms_px_old_board": round(sample["model_rms_px"], 2),
            "joints_deg": np.round(sample["joints"], 3).tolist(),
            "T_base_board_implied": sample["T_base_board_implied"].tolist()}


# ---------------------------------------------------------------- 子命令
def cmd_snapshot(args):
    from tools.calibration.replay_board_alignment import Replay

    session = new_session()
    rig = Rig(args.port)
    report = {"time": session.name}
    error = None
    try:
        rig.prepare()
        joints = rig.raw_joints()
        report["joints_deg"] = joints.tolist()
        if joints[1] < -75.25 or joints[2] > 180.25:
            report["warning"] = "电机失能下垂；capture 会先使能（臂会自己抬回 resting）"
        image, drift = rig.photo(session, "reloc_snapshot", "board relocalization snapshot",
                                 raw=True)
        report["image"] = image.name
        report["joint_drift_during_capture_deg"] = float(drift)
    except BaseException as caught:
        error = caught
        report["error"] = "%s: %s" % (type(caught).__name__, caught)
        raise
    finally:
        rig.close(error)
        replay = Replay()
        sample = _sample(replay, session / report["image"]) if "image" in report else None
        if sample:
            report.update(_sample_summary(sample))
            report["change_vs_active"] = board_change(replay.T_base_board,
                                                      sample["T_base_board_implied"])
        _write_json(session / "snapshot.json", report)
    if not sample:
        print("[SNAPSHOT] 当前位置画面里没有足够的标签（%s），capture 将用当前活动纸面规划；"
              "请确认相机能看到标定纸" % report.get("image"))
        return 1
    change = report["change_vs_active"]
    print("[SNAPSHOT] 标签 %d 个，单帧 PnP %.2f px；旧纸面下模型误差 %.1f px"
          % (sample["tags"], sample["pnp_rms_px"], sample["model_rms_px"]))
    print("[SNAPSHOT] 单帧粗估：纸面中部平移 %s mm，转动 %.2f°（只作规划用，J4 若跳变也会混在里面）"
          % (change["centre_shift_mm"], change["rotation_deg"]))
    return 0


SAFE_WAYPOINT = (0.0, -45.0, 150.0, 2.742609, 10.0, 0.0)   # 与 resting 及各高位都在 50° 以内


def pose_set(name, poses_file=None):
    if poses_file:
        data = _load_json(poses_file)
        return tuple(("候选%d" % (index + 1), tuple(float(v) for v in pose))
                     for index, pose in enumerate(data["poses"]))
    if name == "observation":
        from tools.grasp import auto_grasp as ag

        return tuple(("观察位%d" % (index + 1), tuple(pose))
                     for index, pose in enumerate(ag.BOARD_OBSERVATION_POSES))
    return CAPTURE_POSES


def plan_poses(replay, board, poses=CAPTURE_POSES):
    plan = []
    for label, joints in poses:
        plan.append({"label": label, "joints_deg": list(joints),
                     "visible_tags": visible_tags(replay, joints, board)})
    return plan


def cmd_plan(args):
    from tools.calibration.replay_board_alignment import Replay

    session = latest_session()
    replay = Replay()
    board, source = rough_board(session)
    plan = plan_poses(replay, board)
    print("按%s纸面预测（需 ≥ %d 个标签）：" % ("粗估" if source == "snapshot" else "当前活动",
                                         MIN_VISIBLE_TAGS))
    for row in plan:
        print("  %-10s %-44s 可见标签 %2d %s" % (
            row["label"], row["joints_deg"], row["visible_tags"],
            "✓" if row["visible_tags"] >= MIN_VISIBLE_TAGS else "跳过"))
    return 0


def cmd_capture(args):
    from tools.calibration.replay_board_alignment import Replay

    if args.execute != "I_UNDERSTAND_MOTION":
        print("会动臂：确认现场无人、标定纸上没有方块、能随时按实体急停后加 --execute I_UNDERSTAND_MOTION")
        return 2
    checking = args.poses == "observation" or bool(args.poses_file)
    session = new_session() if checking else latest_session()
    replay = Replay()
    board, source = rough_board(session)
    # 观察位核对不做拟合，每张照片有 4 个标签（16 个角点）就足够算定位误差
    min_tags = 4 if checking else MIN_VISIBLE_TAGS
    plan = [row for row in plan_poses(replay, board, pose_set(args.poses, args.poses_file))
            if row["visible_tags"] >= min_tags]
    if len(plan) < (1 if checking else 3):
        print("按%s纸面只有 %d 个姿态能看到足够标签，不足 3 个，不动臂" % (source, len(plan)))
        return 1
    rig = Rig(args.port)
    profile = rig.ag.require_operator_override_evidence()
    log = {"time": datetime.now().isoformat(timespec="seconds"), "board_source": source,
           "plan": plan, "captures": []}
    error = None
    try:
        rig.prepare()
        start = rig.raw_joints()
        if start[1] < -75.25 or start[2] > 180.25:
            print("[ENABLE] 电机失能下垂 %s，使能后臂会自己抬回 resting" % np.round(start, 2).tolist())
            rig.runner.arm()
            rig.runner.value("__import__('dummy_controller').robot_enable(True)")
            deadline, history = time.monotonic() + 30, []
            while time.monotonic() < deadline:
                history.append(rig.raw_joints())
                if (len(history) >= 3 and np.ptp(np.array(history[-3:]), axis=0).max() < .1
                        and history[-1][1] >= -75.25 and history[-1][2] <= 180.25):
                    break
                time.sleep(.3)
            rig.runner.lock()
        for index, row in enumerate(plan, 1):
            clearance = rig.move(row["joints_deg"], "重标定 %s" % row["label"], board, profile)
            image, drift = rig.photo(session, "reloc_%02d" % index,
                                     "board relocalization %s" % row["label"])
            sample = _sample(replay, image)
            entry = {"label": row["label"], "image": image.name, "clearance_mm": clearance,
                     "joint_drift_deg": float(drift),
                     "tags": sample["tags"] if sample else 0,
                     "pnp_rms_px": sample["pnp_rms_px"] if sample else None}
            log["captures"].append(entry)
            print("[CAPTURE] %d/%d %-8s 标签 %2s  PnP %s px  净空 %.0f mm" % (
                index, len(plan), row["label"], entry["tags"],
                "%.2f" % entry["pnp_rms_px"] if sample else "—", clearance))
        here = rig.ag._stable_joints(rig.port)
        if np.abs(here - rig.ag.RESTING_JOINTS_DEG).max() > 45.0:
            # 单段变化超过 45° 时经中间点回 resting（10-20 实机：观察位 J2=−10 直接回 resting 被拒）
            rig.move(SAFE_WAYPOINT, "回程中间点", board, profile)
        rig.move(rig.ag.RESTING_JOINTS_DEG, "重标定后回 resting", board, profile)
    except BaseException as caught:
        error = caught
        log["error"] = "%s: %s" % (type(caught).__name__, caught)
        print("[ERROR] 中止：%s" % caught)
        raise
    finally:
        rig.close(error)
        _write_json(session / "capture.json", log)
    return 0


def session_samples(replay, session):
    samples, skipped = [], []
    for image in sorted(session.glob("reloc_*.jpg")):
        sample = _sample(replay, image)
        if not sample or sample["tags"] < MIN_DETECTED_TAGS:
            skipped.append((image.name, "标签不足"))
        elif sample["pnp_rms_px"] > MAX_PNP_RMS_PX:
            skipped.append((image.name, "PnP %.2f px" % sample["pnp_rms_px"]))
        elif "snapshot" in image.name:
            continue
        else:
            samples.append(sample)
    return samples, skipped


def cmd_solve(args):
    from tools.calibration.replay_board_alignment import Replay

    session = Path(args.session) if args.session else latest_session()
    replay = Replay()
    samples, skipped = session_samples(replay, session)
    for name, reason in skipped:
        print("  跳过 %s：%s" % (name, reason))
    if len(samples) < 3:
        print("可用照片 %d 张，不足 3 张" % len(samples))
        return 1
    reference, source = rough_board(session)
    report = fit_session(replay, samples, reference if source == "snapshot" else None)
    status, reasons = verdict(report)
    for name, item in report.items():
        print("%-16s 拟合 %.2f px  最差 %.2f px  留一最差 %s  dJ4 %+.2f°  纸面中部平移 %s mm  转 %.2f°" % (
            name, item["fit_rms_px"], item["fit_worst_image_px"],
            "%.2f px" % item["loo_worst_image_px"] if item["loo_worst_image_px"] else "—",
            item["dJ4_deg"], item["change"]["centre_shift_mm"], item["change"]["rotation_deg"]))
    old_rms = [s["model_rms_px"] for s in samples]
    print("旧纸面下各照片模型误差：%s px" % [round(v, 1) for v in old_rms])
    output = {"session": session.name, "status": status, "reasons": reasons,
              "samples": [_sample_summary(s) for s in samples], "skipped": skipped,
              "fit": report, "candidate_T_base_board": report["board_moved"]["T_base_board"]}
    _write_json(session / "solve.json", output)
    print("结论：%s%s" % ("可以采用" if status == "accept" else "不采用",
                        "" if not reasons else "（" + "；".join(reasons) + "）"))
    return 0 if status == "accept" else 1


def ray_board_points(replay, joints, pixels, board):
    """像素 → 相机射线 → 与纸面（z=0）交点的纸面坐标（mm）；与方块定位同一条射线求交口径。"""
    import cv2

    from tools.calibration.replay_board_alignment import _camera_transform

    T_base_camera = _camera_transform(np.asarray(joints, float), replay.model)
    normalized = cv2.undistortPoints(np.asarray(pixels, float).reshape(-1, 1, 2),
                                     replay.k, replay.dist).reshape(-1, 2)
    rays = (T_base_camera[:3, :3] @ np.column_stack([normalized, np.ones(len(normalized))]).T).T
    origin, normal, point = T_base_camera[:3, 3], board[:3, 2], board[:3, 3]
    scale = ((point - origin) @ normal) / (rays @ normal)
    hits = origin + rays * scale[:, None]
    return (np.linalg.inv(board) @ np.column_stack([hits, np.ones(len(hits))]).T).T[:, :2]


def cmd_check(args):
    """每张照片：检测到的标签角点按射线投到活动纸面，与印刷位置之差 = 该视角在纸面上的定位误差。"""
    from tools.calibration.replay_board_alignment import Replay

    session = Path(args.session) if args.session else latest_session()
    replay = Replay()
    rows = []
    for image in sorted(session.glob("reloc_*.jpg")):
        sample = _sample(replay, image)
        if not sample:
            print("  %s：标签不足" % image.name)
            continue
        located = ray_board_points(replay, sample["joints"], sample["image_points"],
                                   replay.T_base_board)
        error = located - sample["object_points"][:, :2]
        norms = np.linalg.norm(error, axis=1)
        row = {"image": image.name, "joints_deg": np.round(sample["joints"], 3).tolist(),
               "tags": sample["tags"], "model_rms_px": round(sample["model_rms_px"], 2),
               "board_error_mm_mean_vector": error.mean(axis=0).round(2).tolist(),
               "board_error_mm_rms": round(float(np.sqrt(np.mean(norms ** 2))), 2),
               "board_error_mm_max": round(float(norms.max()), 2)}
        rows.append(row)
        print("%-18s J=%s 标签 %2d  模型 %.2f px  纸面定位误差 RMS %.2f / 最大 %.2f mm  平均偏移 %s mm" % (
            image.stem, row["joints_deg"][:5], row["tags"], row["model_rms_px"],
            row["board_error_mm_rms"], row["board_error_mm_max"], row["board_error_mm_mean_vector"]))
    _write_json(session / "check.json", {"session": session.name, "images": rows})
    return 0


def _apply_to(folder, board, session, solve, stamp):
    backup = folder / ("backup_before_relocalize_" + stamp)
    backup.mkdir(parents=True, exist_ok=True)
    for name in TARGET_FILES:
        shutil.copy2(folder / name, backup / name)
    fit = solve["fit"]["board_moved"]
    provenance = {"time": stamp, "session": str(session), "method": "board_relocalize.py board_moved",
                  "images": len(solve["samples"]), "fit_rms_px": round(fit["fit_rms_px"], 3),
                  "loo_worst_image_px": round(fit["loo_worst_image_px"], 3),
                  "dJ4_check_deg": round(solve["fit"]["board_moved_J4"]["dJ4_deg"], 3),
                  "change": fit["change"], "backup": str(backup)}
    for name in TARGET_FILES:
        data = _load_json(folder / name)
        data["T_base_board"] = board
        data["relocalization"] = provenance
        _write_json(folder / name, data)
    return backup


def cmd_apply(args):
    session = Path(args.session) if args.session else latest_session()
    solve = _load_json(session / "solve.json")
    if not solve:
        print("没有 solve.json：先运行 solve")
        return 1
    if solve["status"] != "accept" and not args.force:
        print("solve 结论为不采用：%s；确认无误后可加 --force" % "；".join(solve["reasons"]))
        return 1
    board = solve["candidate_T_base_board"]
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    folders = [RESULTS]
    if args.installed:
        if not (INSTALLED_RESULTS / TARGET_FILES[0]).exists():
            print("没找到安装版标定目录：%s" % INSTALLED_RESULTS)
            return 1
        folders.append(INSTALLED_RESULTS)
    for folder in folders:
        backup = _apply_to(folder, board, session, solve, stamp)
        print("[APPLY] 已写入 %s（旧文件备份在 %s）" % (folder, backup.name))
    print("提示：主观察位定位常量补偿（grasp_position_bias.json）是旧摆放下测的，需要用标签格真值复核")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)
    for name in ("snapshot", "capture"):
        item = sub.add_parser(name)
        item.add_argument("--port", default="COM11")
        if name == "capture":
            item.add_argument("--execute", default=None)
            item.add_argument("--poses", choices=("relocalize", "observation"), default="relocalize")
            item.add_argument("--poses-file", help="候选观察位 JSON（{\"poses\": [[J1..J6], ...]}），只拍照核对")
    sub.add_parser("plan")
    item = sub.add_parser("check")
    item.add_argument("--session")
    item = sub.add_parser("solve")
    item.add_argument("--session")
    item = sub.add_parser("apply")
    item.add_argument("--session")
    item.add_argument("--installed", action="store_true", help="同时写安装版的标定文件")
    item.add_argument("--force", action="store_true")
    args = parser.parse_args(argv)
    return {"snapshot": cmd_snapshot, "plan": cmd_plan, "capture": cmd_capture,
            "solve": cmd_solve, "apply": cmd_apply, "check": cmd_check}[args.command](args)


if __name__ == "__main__":
    sys.exit(main())
