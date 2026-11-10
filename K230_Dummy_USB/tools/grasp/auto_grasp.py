"""Color-selectable host workflow. Import/status/preview never actuate.

Every motion phase is one MoveJ; interpolation only checks the swept volume.
Normal execution requires accepted evidence; explicit operator override is logged.
"""
from __future__ import annotations

import ast
import copy
import hashlib
import itertools
import json
import runpy
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

from cli.task_logger import TaskLogger, grasp_stages
from cli.gripper_settings import GRASP_PULSE_US

from canmv.retreat_safety import (
    _box_in_board, _boxes_intersect, board_transform, check_pose,
    segment_sampling_margin,
)
from tools.calibration.dummy_fk import forward_kinematics
from tools.calibration.execute_joint_path import _remote
from tools.grasp.cube_localization import (
    CubeLocalizationError, fit_cube, MODEL_PATH, _camera_transform,
)
from tools.grasp.outcome_verification import (
    REQUIRED_FRAMES, classify_receiver_samples, classify_region_samples,
    classify_release_transition,
    projected_cube_bbox, view_evidence,
)
from tools.grasp.grasp_planner import (
    GraspPreflightError, build_grasp_targets, solve_position_ik,
    require_measured_collision_profile, validate_collision_path,
)
from tools.grasp import fast_safety, place_correction, position_bias
from tools.grasp.tool_tcp import DEFAULT_CONFIG, load_active_gripper_tcp
from tools.servo import servo_hud
from tools.upload_canmv_files import enter_friendly_repl

ROOT = Path(__file__).resolve().parents[2]
from tools.active_calibration import BOARD_IN_BASE_PATH, OBSERVATION_POSES_PATH  # noqa: E402
BOARD_PATH = BOARD_IN_BASE_PATH
BOARD_ALIGNMENT_HOLD_PATH = ROOT / "calibration_data/results/board_alignment_hold.json"
PROFILE_PATH = ROOT / "calibration_data/gripper_tcp/first_grasp_conservative_profile.json"
OVERRIDE_PROFILE_PATH = ROOT / "calibration_data/gripper_tcp/operator_override_profile_20261006.json"
RUN_DIR = ROOT / "calibration_data/grasp_runs/cli"
RECEIVER_VIEW_PATH = ROOT / "calibration_data/grasp_receiver/receiver_view.json"
COLORS = ("RED", "BLUE", "SKIN", "YELLOW", "GREEN")
# Retain the pre-2026-10-11 route only for historical comparison reports. It
# is never selected by observation_poses_for_color().
LEGACY_COMMON_OBSERVATION_POSES = (
    (-8., -35., 150., 1., 12., 0.),
    (0., -25., 140., 2.742609, 10., 0.),
)
LEGACY_OBSERVATION_POSES = LEGACY_COMMON_OBSERVATION_POSES + (
    (0., -40., 140., 2.742609, 10., 0.),
    (20., -35., 150., 2.742609, 10., 0.),
    (20., -35., 140., 2.742609, 10., 0.),
    (0., -20., 150., 2.742609, 10., 0.),
    (20., -25., 150., 2.742609, 10., 0.),
    (-20., -25., 150., 2.742609, 10., 0.),
)
LEGACY_SKIN_OBSERVATION_POSES = LEGACY_COMMON_OBSERVATION_POSES + (
    (10., -40., 140., 2.742609, 10., 0.),
    (-10., -35., 140., 2.742609, 10., 0.),
    (20., -40., 150., 2.742609, 10., 0.),
    (10., -25., 150., 2.742609, 10., 0.),
    (-10., -20., 150., 2.742609, 10., 0.),
    (20., -30., 150., 2.742609, 10., 0.),
)
# All four front-camera poses were physically reached and their raw images
# jointly identified every one of the 30 printed AprilTags on 2026-10-11.
# This is the complete active observation route for every color.
# Tuned live on 2026-10-14 with one cube in each board corner (detector locks
# with the same 2.5 s + 8 s windows as a grasp, 3/3 each; offset = arm-chain
# position minus same-frame board-tag PnP position):
#   (0,-45,150)   BLUE   at the ID 4 corner, 1.9 mm (also GREEN 3/3)
#   (-10,-55,165) RED    at the ID 25 corner, 0.2 mm
#   (0,-65,165)   GREEN  at the ID 29 corner, 4.3 mm (also BLUE 3/3)
#   (15,-55,165)  YELLOW at the ID 0 corner, 2.5 mm
# The open fingers cover the lower-left/right of the image, and views beyond
# J2 = -55 or with J1 = 20 locate 5-7 mm off, which limits coverage: by the
# camera model these frame 297/320 on-paper positions of a 10 mm grid
# (260/320 when also avoiding the fingers) and a cube on every printed tag
# except IDs 5 and 20.  Listed in route order from resting.
DEFAULT_BOARD_OBSERVATION_POSES = (
    (0., -45., 150., 2.742609, 10., 0.),
    (-10., -55., 165., 2.742609, 10., 0.),
    (0., -65., 165., 2.742609, 10., 0.),
    (15., -55., 165., 2.742609, 10., 0.),
)


def load_observation_poses(path=OBSERVATION_POSES_PATH, default=DEFAULT_BOARD_OBSERVATION_POSES):
    """观察位随摆放变化：现场文件存在就用它（第一个为主观察位），否则用上面的 10-05 摆放四位。

    2026-10-20 标定纸转约 90° 并移近 77 mm 后，上面四位只能完整看到 18/30 个标签格，
    新摆放的观察位见 calibration_data/results/observation_poses.json。
    """
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except FileNotFoundError:
        return tuple(tuple(float(v) for v in pose) for pose in default)
    poses = tuple(tuple(float(v) for v in pose) for pose in data["poses"])
    if not poses or any(len(pose) != 6 or not np.all(np.isfinite(pose)) or
                        np.any(np.asarray(pose) < JOINT_MIN) or np.any(np.asarray(pose) > JOINT_MAX)
                        for pose in poses):
        raise ValueError("观察位文件无效：%s" % path)
    return poses


JOINT_MIN = np.array([-170., -75., 35., -180., -120., -720.])
JOINT_MAX = np.array([170., 90., 180., 180., 120., 720.])
BOARD_OBSERVATION_POSES = load_observation_poses()
OBSERVATION_POSES = BOARD_OBSERVATION_POSES
YELLOW_OBSERVATION_POSES = BOARD_OBSERVATION_POSES
SKIN_OBSERVATION_POSES = BOARD_OBSERVATION_POSES
LARGE_MOVE_LIMITS_DEG = np.array([110., 140., 140., 110., 110., 110.])
MOVE_FEEDBACK_TOLERANCE_DEG = 0.5    # GraspRunner.move 单段限幅对实测起点的读数容差
# Firmware resting is J4 motor reading 0, i.e. actual J4 = the J4 zero offset in
# canmv/dummy_robot.py (JOINT_ZERO_OFFSETS_DEG).  Return to the same pose as the
# firmware so there is only one resting; keep both values equal (tested).
FIRMWARE_RESTING_J4_DEG = 0.0
# 同理 J5：10-22 起板端 J5 零点补偿 −7.2°（canmv/dummy_robot.py），固件 resting 的实际 J5 = −7.2°
FIRMWARE_RESTING_J5_DEG = 0.0
RESTING_JOINTS_DEG = np.array([0., -75., 180., FIRMWARE_RESTING_J4_DEG, FIRMWARE_RESTING_J5_DEG, 0.])
RESTING_FEEDBACK_TOLERANCE_DEG = .6
# Covers firmware resting (true J4 is the J4 zero offset) and the unpowered sag.
RESTING_VIEW_RADIUS_DEG = 10.0
RESTING_LIMIT_OVERSHOOT_TOLERANCE_DEG = .25
# 2026-10-15 提速：贴近方块的下探/抬升保持 10°/s 不变；空爪在已做扫掠碰撞检查的
# 自由空间里移动（接近悬停位、松爪后回 resting）用 20°/s，带物搬运用 15°/s，
# 相机观察/复查位由 5°/s 提到 10°/s（拍照前仍要求连续六帧静止，速度不影响取景）。
# 固件 MoveJ 各轴同步插值，关节空间路径与速度无关，原有扫掠校验仍然有效。
# 10-23 提速第一步：实测各段基本匀速、实际约为指令的 72%，固件加速度按电机轴计（3% ≈ J2 36 °/s²）
# 不是瓶颈；观察/复查位 10 → 20°/s，空爪回 resting 20 → 30°/s。贴近方块不变。
# 10-23 实机（12 号格）：89.7 → 67.4 s，回 resting J3 到位 180.000° 无过冲，事后零点核对 1.48 px 一致。
# 提速第二步：带物搬运 15 → 20°/s（伺服见 SERVO_SPEED_DEG_S）。10-23 实机（12 号格）：67.4 → 63.7 s，零点核对 1.53 px。
GRASP_MOTION_SPEED_DEG_S = 10.0
TRANSIT_MOTION_SPEED_DEG_S = 30.0
CARRY_MOTION_SPEED_DEG_S = 20.0
OBSERVATION_MOTION_SPEED_DEG_S = 20.0
ARRIVAL_POLL_S = .05                 # 到位轮询间隔（原 0.15 s；一次关节读数本身约 0.18 s）
MOVE_ACCEL_PERCENT = 3.0
# 到位判定：J1–J5 决定相机与夹爪位置，保持 0.3°；相机装在 J6 之前，J6 只转动
# 夹爪，夹住方块后会被带偏约 0.35° 再缓慢回落（10-15 实测抬升多等了 5.5 s），
# 1° 对 25 mm 方块的夹持朝向影响约 0.2 mm。
ARRIVAL_TOLERANCE_DEG = .3
J6_ARRIVAL_TOLERANCE_DEG = 1.0
ARRIVAL_CONFIRMATIONS = 3
STABLE_JOINTS_WAIT_S = 3.0
EMPTY_OBSERVATION_TIMEOUT_MS = 2500
GRIP_CLOSE_SETTLE_S = 1.0
GRIP_OPEN_SETTLE_S = .5
# 斜向接近视觉伺服（tools/servo/approach_servo.py）；10-18 实机闭合验收位移 0.29/0.64 mm（开环 5.5 mm）
# 10-23 提速第二步：每步 5 → 8°/s、到位后停留 250 → 150 ms。每步实测 ≈ 关节变化/(0.72×速度) + 停留
# + 取帧；图像滞后关节约 45 ms、约 33 ms 一帧（docs/VISUAL_SERVO_FEASIBILITY.md），150 ms 仍有余量。
# 10-23 实机（12 号格）：伺服段 18.2 → 14.9 s，无退回，末点 0.33 px。
SERVO_SPEED_DEG_S = 8.0
SERVO_DWELL_MS = 150
# 10-24 起斜向接近默认流式执行（tools/servo/stream_approach.py）：同一规划与检查，连续推进、每帧修正，
# 不再逐点等到位；主控不是流式固件时退回逐点（"segmented"）。流式下关节速度上限 SERVO_STREAM_SPEED_DEG_S
SERVO_EXECUTION = "stream"
# 模式 A 直接跟踪抓取（GraspRunner.direct_grasp）：收敛位夹爪中心离纸须在这个范围才闭合（参考帧夹取高度 28 mm）；
# 闭合后垂直抬到夹爪中心离纸 DIRECT_LIFT_TCP_MM；复查时同色完整方块离原位 ≤ DIRECT_SOURCE_RADIUS_MM 判“没夹走”
DIRECT_GRASP_HEIGHT_MM = (15.0, 45.0)
DIRECT_LIFT_TCP_MM = 75.0
DIRECT_SOURCE_RADIUS_MM = 15.0
# 收敛时 J6 离起点角超过这么多不闭合（跟踪中 J6 跟随实测，被甩开太多时手指与方块面不再对齐）
DIRECT_J6_TOLERANCE_DEG = 8.0
# 抓取后提速（10-24）：抬升后就地看夹爪里的方块，代替“回主观察位 → 重开视觉 → 看原位已空”（实机这一圈约 12.4 s）。
# 相机装在 J6 之前、与两指刚性相连：夹住的方块抬升后在画面里与收敛时几乎同一个框（实机收敛框约 (137, 122, 100, 112)）；
# 没夹住的方块留在桌上，抬高 47 mm 后离相机远约一倍，框缩到一半左右并下移 / 出画面。连拍 7 帧丢前 2 帧（相机缓冲），
# 后 5 帧至少 3 帧与收敛框相符才算夹住；判不清退回原来的原位复查
DIRECT_HELD_FRAMES = 7
DIRECT_HELD_SKIP = 2
DIRECT_HELD_MIN_MATCH = 3
DIRECT_HELD_CENTER_PX = 15.0
DIRECT_HELD_TOP_PX = 15.0
DIRECT_HELD_WIDTH_RATIO = (.8, 1.25)
DIRECT_LIFT_SPEED_DEG_S = 20.0      # 抬升与带物搬运同速（原按贴近方块 10°/s，约 3 s → 1.7 s）


def held_box_matches(box0, box):
    """抬升后的框是否还是收敛时夹在两指之间的那个方块（中心 x、上沿 y、宽度比）。"""
    if box0 is None or box is None:
        return False
    cx0, cx = box0[0] + box0[2] / 2.0, box[0] + box[2] / 2.0
    ratio = float(box[2]) / max(1.0, float(box0[2]))
    lo, hi = DIRECT_HELD_WIDTH_RATIO
    return (abs(cx - cx0) <= DIRECT_HELD_CENTER_PX and abs(box[1] - box0[1]) <= DIRECT_HELD_TOP_PX and
            lo <= ratio <= hi)
SERVO_STREAM_SPEED_DEG_S = 6.0      # 10-24 实机 10°/s 有过冲，用户要求再慢、再稳
# 修正量限幅（纸面 mm，模长）。10-21 由 8 加到 10：参考帧本身要吃掉约 4 mm 横向（夹爪中线偏移），
# 8 mm 时留给方块挪动的只剩约 4 mm。再大受手指间距限制：横向修过头 12 mm 时手指会压到未移动的方块
# （8 方向满幅检查，新摆放 0～25 号格在 10 mm 下全部通过，12 mm 只剩 20 格）。
SERVO_MAX_MM = 10.0
# 方块相对纸面的偏航上限。10-22 起 J6 把夹紧方向对齐方块的面（approach_servo.finger_alignment_j6），
# 上限只防“接近 45° 时分不清哪一面朝前”；原来 ±10°（参考帧按摆正方块拍，假设夹爪正对方块）。
SERVO_MAX_YAW_DEG = 35.0
SERVO_FINGER_RESIDUAL_DEG = 3.0      # J6 对齐后夹紧方向与方块面法向的残余夹角上限
# 10-19：方块在闭环中被挪出跟随范围 / 丢失 / 持续移动时，板端原路退回 → 回定位观察位 → 从目标检测整轮重来
SERVO_REACQUIRE_MAX = 2
# 板端最后一帧收敛到电脑端发闭合指令之间允许的最长间隔；超过就不闭合（期间方块可能已被挪动）
SERVO_CLOSE_FRESH_S = 3.0


class ServoReacquire(GraspPreflightError):
    """视觉伺服没有在夹取位收敛、已原路退回并回到定位观察位：方块位置已过期，须重新检测后再规划。"""

    def __init__(self, message, status=None):
        super().__init__(message)
        self.status = status


def observation_poses_for_color(color):
    if color == "SKIN":
        return SKIN_OBSERVATION_POSES
    if color == "YELLOW":
        return YELLOW_OBSERVATION_POSES
    return OBSERVATION_POSES


def recent_stable_observation_pose(color, directory=RUN_DIR):
    """Prefer a previously stable approved camera view, independent of grasp outcome."""
    allowed = observation_poses_for_color(color)
    try:
        paths = sorted(Path(directory).glob("grasp_*.json"),
                       key=lambda path: path.stat().st_mtime, reverse=True)[:64]
    except OSError:
        return None
    for path in paths:
        try:
            record = json.loads(path.read_text(encoding="utf-8"))
            target = record.get("target") or {}
            window = target.get("strict_window") or {}
            if (record.get("color") != color or
                    target.get("quality_verified") is not True or
                    target.get("is_partial") is not False or
                    int(window.get("accepted_frames", 0)) < 6):
                continue
            joints = np.asarray(target["geometry"]["joints_deg"], float)
            if joints.shape != (6,) or not np.isfinite(joints).all():
                continue
        except (OSError, ValueError, TypeError, KeyError):
            continue
        for pose in allowed:
            drift = np.abs(joints - pose)
            if np.max(drift[:5]) <= .5 and drift[5] <= .6:
                return pose
    return None


# 碰撞包络文件里的 cube_bounds_board_mm 是模板占位（纸面原点角一块 25 mm 方块），现场那里没有东西。
# 目标方块另有专门检查（开环：grasp_planner 换成实测位置；伺服：check_target_clearance），
# 其他物块走 _validate_obstacle_path；占位盒留着只会把原点角附近（0、1、5 号格）的路径误判为碰撞。
NO_CUBE_BOUNDS_BOARD_MM = [10000, 10000, 10000, 10025, 10025, 10025]


def _without_placeholder_cube(profile):
    checked = copy.deepcopy(profile)
    checked["cube_bounds_board_mm"] = list(NO_CUBE_BOUNDS_BOARD_MM)
    return checked


def require_execution_evidence():
    data = json.loads(DEFAULT_CONFIG.read_text(encoding="utf-8"))
    if (data.get("status") != "active" or
            data.get("safety", {}).get("automatic_motion_forbidden") is not False):
        raise GraspPreflightError("夹爪 TCP 仍标记为碰板后失效，自动抓取未解锁")
    tcp = load_active_gripper_tcp()
    if not np.allclose(tcp["gripper_tcp_offset_tool_mm"], [0, 0, 125], atol=1e-9):
        raise GraspPreflightError("当前流程仅验证过 125 mm 夹爪中心")
    profile = require_measured_collision_profile(PROFILE_PATH)
    if profile.get("measured") is not True:
        raise GraspPreflightError("自动抓取需要实测碰撞包络")
    _require_board_alignment()
    return _without_placeholder_cube(profile)


def _require_board_alignment():
    board = json.loads(BOARD_PATH.read_text(encoding="utf-8"))
    model = json.loads(MODEL_PATH.read_text(encoding="utf-8"))
    if (board.get("status") != "accepted" or
            board.get("quality", {}).get("accepted") is not True or
            not np.allclose(board["T_base_board"], model["T_base_board"], atol=1e-8)):
        raise GraspPreflightError("板坐标和相机模型不一致或未通过验收")


def require_operator_override_evidence():
    """Release only the evidence gate; retain all geometric/runtime checks.

    The copy is marked as mathematically eligible because the generic checker
    requires measured=True. The file on disk remains explicitly unverified.
    """
    tcp = load_active_gripper_tcp(allow_blocked=True)
    if not np.allclose(tcp["gripper_tcp_offset_tool_mm"], [0, 0, 125], atol=1e-9):
        raise GraspPreflightError("操作者放行仅适用于 125 mm 夹爪中心")
    _require_board_alignment()
    profile = json.loads(OVERRIDE_PROFILE_PATH.read_text(encoding="utf-8"))
    if (profile.get("measured") is not False or
            profile.get("evidence_level") != "operator_override_unverified_full_envelope" or
            profile.get("override_scope") !=
            "dummy_cli grasp override <color> <j1> <j2> <j3> <j4> <j5> <j6> only"):
        raise GraspPreflightError("操作者放行配置无效")
    checked = json.loads(json.dumps(profile))
    checked.update(measured=True, measurement_source="operator_override_math_only_unverified",
                   _host_operator_override=True)
    # Reuse the full profile schema validator; no geometry or margin is skipped.
    from canmv.retreat_safety import profile_block_reasons
    reasons = profile_block_reasons(checked)
    if reasons:
        raise GraspPreflightError("操作者放行包络无效：" + ",".join(reasons))
    return _without_placeholder_cube(checked)


def require_no_board_alignment_hold():
    """Keep live execution stopped after an independent board-tag mismatch."""
    if not BOARD_ALIGNMENT_HOLD_PATH.exists():
        return
    try:
        hold = json.loads(BOARD_ALIGNMENT_HOLD_PATH.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise GraspPreflightError("纸面定位暂停记录无法读取，拒绝执行抓取") from error
    if hold.get("active") is not True or not isinstance(hold.get("reason"), str):
        raise GraspPreflightError("纸面定位暂停记录无效，拒绝执行抓取")
    raise GraspPreflightError("纸面定位复核未通过，暂停抓取：" + hold["reason"])


def execution_status():
    reasons = []
    try:
        require_execution_evidence()
    except (ValueError, RuntimeError, OSError, KeyError, TypeError) as error:
        reasons.append(str(error))
    try:
        require_no_board_alignment_hold()
    except (ValueError, RuntimeError, OSError, KeyError, TypeError) as error:
        reasons.append(str(error))
    try:
        profile = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
        if profile.get("measured") is not True:
            reasons.append("碰撞包络尚未实测；两次监督抓取成功不等于全工作区验收")
    except (OSError, ValueError) as error:
        reasons.append("碰撞配置读取失败：%s" % error)
    try:
        require_operator_override_evidence()
        require_no_board_alignment_hold()
        override_allowed, override_reason = True, None
    except (ValueError, RuntimeError, OSError, KeyError, TypeError) as error:
        override_allowed, override_reason = False, str(error)
    return {"execution_allowed": not reasons, "block_reasons": reasons,
            "operator_override_available": override_allowed,
            "operator_override_note": ("全域实物包络尚未验收；仅显式 "
                                       "grasp override <颜色> <J1> <J2> <J3> <J4> <J5> <J6> 可用"),
            "operator_override_block_reason": override_reason,
            "colors": list(COLORS), "cube_size_mm": 25,
            "tcp_config": str(DEFAULT_CONFIG), "collision_profile": str(PROFILE_PATH)}


def _value(port, expression, timeout=20):
    response = _remote(port, "repr(%s)" % expression, "__AUTO_GRASP__", timeout=timeout)
    return ast.literal_eval(response)


def _joints(port, goal=None):
    """Read six finite joint angles; refuse feedback outside the joint limits.

    ``goal`` is the MoveJ target being tracked. An axis whose target sits
    exactly on its limit (resting: J2=-75°, J3=180°) may read a hair past it
    while the other axes are still moving; see the goal clause below.
    """
    raw = _value(port, "__import__('dummy_controller').joint_angles(True,60)")
    try:
        values = np.asarray(raw, float)
    except (TypeError, ValueError) as error:
        raise GraspPreflightError("关节反馈无法转换为六轴数值：%r" % (raw,)) from error
    if values.shape != (6,):
        raise GraspPreflightError(
            "关节反馈维度无效：期望 6 轴，实际形状=%s，原始值=%r" %
            (values.shape, raw))
    invalid = np.flatnonzero(~np.isfinite(values))
    if invalid.size:
        axes = "、".join(
            "J%d=%s" % (index + 1, str(float(values[index]))) for index in invalid)
        raise GraspPreflightError("关节反馈包含非有限值：%s" % axes)
    violations = []
    for index, value in enumerate(values):
        if value < JOINT_MIN[index]:
            violations.append(
                "J%d=%.3f° < 下限 %.3f°" % (index + 1, value, JOINT_MIN[index]))
        elif value > JOINT_MAX[index]:
            violations.append(
                "J%d=%.3f° > 上限 %.3f°" % (index + 1, value, JOINT_MAX[index]))
    overshoot = np.maximum(np.maximum(JOINT_MIN - values, values - JOINT_MAX), 0)
    # Only J2 / J3 / J5 must be at resting: J1 (base yaw), J4 and J6 (wrist
    # roll) do not change the J2/J3 hard-stop overshoot. 2026-10-24 20:00:
    # resting with J1 jogged to 1.5° read J2=-75.13°, and every grasp / hold
    # task stopped at its first joint read.
    folded = [1, 2, 4]
    if (violations and
            np.max(np.abs((values - RESTING_JOINTS_DEG)[folded])) <=
            RESTING_FEEDBACK_TOLERANCE_DEG and
            np.max(overshoot) <= RESTING_LIMIT_OVERSHOOT_TOLERANCE_DEG):
        # The servo can report a tiny overshoot at resting's hard joint
        # boundary. Clamp only this known resting pose for host planning;
        # larger excursions and all non-resting poses still fail closed.
        return np.clip(values, JOINT_MIN, JOINT_MAX)
    if violations and goal is not None:
        # 2026-10-15 21:34（记录 fe710f53…）：20°/s 回 resting 途中 J3 先到终点读到
        # 180.003°，J1 还差 1.5° 在走，上面的 resting 容差（各轴 ≤0.6°）不适用，任务被
        # 误中止。只放过“该轴的 MoveJ 目标就在这条限位上、越过不超过 0.25°”的读数；
        # 其他轴越界、越过另一侧限位或超出量更大，仍按超限中止。
        target = np.asarray(goal, float)
        on_upper = np.abs(target - JOINT_MAX) <= 1e-6
        on_lower = np.abs(target - JOINT_MIN) <= 1e-6
        explained = np.where(values > JOINT_MAX, on_upper,
                             np.where(values < JOINT_MIN, on_lower, True))
        if (target.shape == (6,) and explained.all() and
                np.max(overshoot) <= RESTING_LIMIT_OVERSHOOT_TOLERANCE_DEG):
            return np.clip(values, JOINT_MIN, JOINT_MAX)
    if violations:
        snapshot = ", ".join("%.3f" % value for value in values)
        error = (JointSagError if is_unpowered_sag(values) else GraspPreflightError)(
            "关节反馈超限：%s；六轴角度=[%s]°" % ("；".join(violations), snapshot))
        error.joints_deg = values.tolist()
        raise error
    return values


class JointSagError(GraspPreflightError):
    """关节反馈呈“电机失能下垂”（J2 越下限、J3 越上限）：断电/失能后关节零点可能跳变。"""


def is_unpowered_sag(values):
    values = np.asarray(values, float)
    return bool(values[1] < JOINT_MIN[1] - .25 and values[2] > JOINT_MAX[2] + .25)


def zero_check_advice(values):
    """失能下垂之后的提示（只提示、不拦截抓取，用户 10-22 决定）。

    10-22 20:25 失能下垂、重新使能后一分钟就开抓：J5 零点跳了约 7°，方块在 12 号格却定位到 46 mm 外，
    伺服起点看不到方块。以前 J4 也在断电前后跳过两次（约 7°，见 canmv/dummy_robot.py）。"""
    return ("检测到机械臂失能下垂（J2=%.1f°、J3=%.1f°）：断电/失能后关节零点可能跳变，定位会整体偏几十毫米；"
            "建议先在能看到标定纸的姿态运行零点核对 tools/calibration/zero_check.py" % (values[1], values[2]))


def _joint_errors_within(actual, goal, tolerance=ARRIVAL_TOLERANCE_DEG,
                         j6_tolerance=J6_ARRIVAL_TOLERANCE_DEG):
    error = np.abs(np.asarray(actual, float) - np.asarray(goal, float))
    return bool(np.all(error[:5] <= tolerance) and error[5] <= j6_tolerance)


def _stable_joints(port, wait_s=None):
    # 上一段运动刚结束时 J6 可能还在缓慢回落：在短时间内等它静止，
    # 判据（三次读数极差 ≤0.1°）不变，只是不再第一次不稳就放弃任务。
    deadline = time.monotonic() + (STABLE_JOINTS_WAIT_S if wait_s is None else wait_s)
    while True:
        readings = np.array([_joints(port) for _ in range(3)])
        if np.ptp(readings, axis=0).max() <= .1:
            return readings[-1]
        if time.monotonic() >= deadline:
            raise GraspPreflightError("机械臂尚未静止")
        time.sleep(.3)


def _collect(port, color, timeout_ms=4000):
    target = _value(port, "__import__('grasp_observer').collect(6,%d,color=%r)" %
                    (timeout_ms, color), max(12, timeout_ms / 1000 + 8))
    if target is None:
        return None
    geometry, window = target.get("geometry") or {}, target.get("strict_window") or {}
    spans = list(window.get("pixel_span", [999, 999])) + list(window.get("bbox_span", [999] * 4))
    if (target.get("color") != color or target.get("stable_state") != "TRACK" or
            target.get("fresh") is not True or target.get("eligible_for_selection") is not True or
            target.get("is_partial") is not False or target.get("quality_verified") is not True or
            not geometry.get("pose_quality_valid") or
            int(window.get("accepted_frames", 0)) < 6 or
            not np.isfinite(spans).all() or max(spans) > 3 or
            not 0 <= float(window.get("joint_span_deg", 999)) <= .1):
        raise GraspPreflightError("多帧目标锁未通过颜色、完整性和静止检查")
    return target


_OBSERVATION_FIELDS = (
    "track_id", "stable_state", "fresh", "eligible_for_selection",
    "is_partial", "quality_verified", "missed_frames", "confidence",
    "bounding_box", "frame_seq", "cx", "cy", "raw_center_x",
    "raw_center_y", "visible_center_x", "visible_center_y",
    "full_center_known", "roi_truncated_sides", "occlusion_reason",
)


def _observation_snapshot(port, color):
    """Read one detector frame after a failed six-frame lock; never actuate."""
    expression = ("[d for d in __import__('color_detect').get_detections() "
                  "if d.get('color') == %r][:3]" % color)
    try:
        rows = _value(port, expression, 8)
    except Exception:
        # Diagnostics must never turn an otherwise safe camera search into a
        # control fault when a cached detector frame cannot be read.
        return None
    if not isinstance(rows, list):
        return None
    return [{field: row.get(field) for field in _OBSERVATION_FIELDS}
            for row in rows if isinstance(row, dict)]


def _detector_rejections(port):
    """Latest detector frame's rejection counters, for offline threshold review."""
    expression = ("(lambda d: None if d is None else "
                  "{'rejections': dict(d.candidate_judge.rejections), "
                  "'partial_rescues': dict(d.partial_rescues)})"
                  "(__import__('color_detect')._active_detector)")
    try:
        status = _value(port, expression, 8)
    except Exception:
        return None
    return status if isinstance(status, dict) else None


# 完整大小、未贴 ROI 边、已有完整参考的方块，只因“轮廓实心度”这一帧低于门限被
# 降级为部分轮廓（10-15 绿块：框 44×52 与完整时 43×53 相同）。这是阈值附近的抖动，
# 不是遮挡；原位多等一个窗口即可，六帧严格锁定条件不变。
CONTOUR_FLICKER_REASONS = ("incomplete_contour",)


def _is_contour_flicker(item):
    return (item.get("is_partial") is True and item.get("fresh") is True and
            item.get("missed_frames") == 0 and
            item.get("occlusion_reason") in CONTOUR_FLICKER_REASONS and
            not item.get("roi_truncated_sides") and
            item.get("full_center_known") is True)


def _observation_failure_reason(snapshot):
    """Return a concise reason and whether one same-pose retry is useful."""
    if snapshot is None:
        return "检测状态未取回", False
    if not snapshot:
        return "当前帧无对应颜色检测", False
    item = max(snapshot, key=lambda row: float(row.get("confidence") or 0))
    if _is_contour_flicker(item):
        return "完整目标轮廓质量在门限附近抖动，原观察位重采", True
    if item.get("is_partial") is True:
        return "目标只显示部分轮廓", False
    if item.get("fresh") is not True or item.get("missed_frames") != 0:
        if (item.get("missed_frames") == 0 and
                item.get("quality_verified") is True and
                item.get("is_partial") is False and
                item.get("stable_state") in ("TRACK", "RECOVER")):
            # A complete frame can expire or be temporarily in recovery
            # between the lock window and this read. Retry without moving.
            return "完整目标暂未稳定，原观察位重采", True
        return "检测已失效或丢帧", False
    if item.get("quality_verified") is not True:
        return "颜色或轮廓质量未通过", False
    if item.get("stable_state") != "TRACK":
        return "跟踪尚未稳定", True
    if item.get("eligible_for_selection") is not True:
        return "检测置信度未达到目标选择阈值", True
    return "画面有完整目标，但未取得连续六帧稳定框", True


def _partial_candidate(snapshot):
    if not isinstance(snapshot, list):
        return None
    candidates = [item for item in snapshot
                  if item.get("is_partial") is True and item.get("fresh") is True and
                  item.get("missed_frames") == 0]
    return (max(candidates, key=lambda item: float(item.get("confidence") or 0))
            if candidates else None)


def _fresh_candidate(snapshot):
    """Any current detection of the color, complete or not, for view choice only."""
    if not isinstance(snapshot, list):
        return None
    candidates = [item for item in snapshot
                  if item.get("fresh") is True and item.get("missed_frames") == 0]
    return (max(candidates, key=lambda item: float(item.get("confidence") or 0))
            if candidates else None)


# resting 视角的定位约偏 9 mm（10-14 PnP 核对），只够判断方块落在哪个观察位的
# 视野里；要求投影框离 ROI 边至少这么多像素，才把该观察位提到最前。
RESTING_HINT_MIN_CLEARANCE_PX = 12.0


def _partial_board_hint(item, joints, model):
    """Project a fragment toward the cube-top plane for view selection only."""
    if item.get("full_center_known") is True:
        pixel = (item.get("cx"), item.get("cy"))
    else:
        pixel = (item.get("visible_center_x", item.get("raw_center_x")),
                 item.get("visible_center_y", item.get("raw_center_y")))
    if any(value is None for value in pixel):
        box = item.get("bounding_box")
        if not isinstance(box, (list, tuple)) or len(box) != 4:
            return None
        pixel = (box[0] + box[2] / 2, box[1] + box[3] / 2)
    if not np.isfinite(pixel).all():
        return None
    k = np.asarray(model["camera_matrix"], float)
    d = model["dist_coeffs"]
    distorted = (np.asarray(pixel, float) - [k[0, 2], k[1, 2]]) / [k[0, 0], k[1, 1]]
    xy = distorted.copy()
    for _ in range(8):
        radius2 = float(xy @ xy)
        scale = 1 + d[0] * radius2 + d[1] * radius2 ** 2
        if abs(scale) < 1e-6:
            return None
        xy = distorted / scale
    board = np.asarray(model["T_base_board"], float)
    camera_on_board = np.linalg.inv(board) @ _camera_transform(np.asarray(joints), model)
    ray = camera_on_board[:3, :3] @ np.r_[xy, 1.0]
    if abs(ray[2]) < 1e-6:
        return None
    depth = (-25.0 - camera_on_board[2, 3]) / ray[2]
    if depth <= 0:
        return None
    point = camera_on_board[:3, 3] + depth * ray
    if not np.isfinite(point).all() or not (-60 <= point[0] <= 242 and
                                           -60 <= point[1] <= 280):
        return None
    return point[:2]


def _project_observation_box(board_xy, goal, model):
    """Project an 18 mm half-width envelope of a 25 mm cube into the image."""
    x, y = board_xy
    corners = np.asarray([[x + dx, y + dy, z, 1.0]
                          for dx in (-18.0, 18.0) for dy in (-18.0, 18.0)
                          for z in (-25.0, 0.0)])
    board = np.asarray(model["T_base_board"], float)
    camera = (np.linalg.inv(_camera_transform(np.asarray(goal), model)) @
              board @ corners.T).T[:, :3]
    if np.any(camera[:, 2] <= 1.0):
        return None
    normalized = camera[:, :2] / camera[:, 2, None]
    radius2 = np.sum(normalized ** 2, axis=1)
    d = model["dist_coeffs"]
    scale = 1 + d[0] * radius2 + d[1] * radius2 ** 2
    k = np.asarray(model["camera_matrix"], float)
    pixels = normalized * scale[:, None] * [k[0, 0], k[1, 1]] + [k[0, 2], k[1, 2]]
    lower, upper = pixels.min(axis=0), pixels.max(axis=0)
    return float(lower[0]), float(lower[1]), float(upper[0]), float(upper[1])


def _rank_reveal_poses(remaining, snapshot, current, color, profile=None, *,
                       item=None, min_clearance_px=0.0):
    """Prefer predefined, collision-checked views likely to reveal a fragment."""
    if item is None:
        item = _partial_candidate(snapshot)
    if item is None or not remaining:
        return list(remaining)
    try:
        model = json.loads(MODEL_PATH.read_text(encoding="utf-8"))
        config = runpy.run_path(str(ROOT.parent / "K230/_Color_Blocks/config.py"))
        point = _partial_board_hint(item, current, model)
        if point is None:
            return list(remaining)
        name = "SKIN_DETECTION_ROI" if color == "SKIN" else "DETECTION_ROI"
        margin_name = "SKIN_ROI_BORDER_MARGIN" if color == "SKIN" else "ROI_BORDER_MARGIN"
        rx, ry, rw, rh = config[name]
        margin = config[margin_name] + 1
        left, top, right, bottom = rx + margin, ry + margin, rx + rw - margin, ry + rh - margin
        masks = list(config["ROBOT_EXCLUDE_REGIONS"])
        if color == "SKIN":
            masks.extend(config["SKIN_EXCLUDE_REGIONS"])

        def score(goal):
            box = _project_observation_box(point, goal, model)
            if box is None:
                return float("-inf")
            x0, y0, x1, y1 = box
            clearance = min(x0 - left, right - x1, y0 - top, bottom - y1)
            area = max(1.0, (x1 - x0) * (y1 - y0))
            overlap = max((max(0.0, min(x1, mx + mw) - max(x0, mx)) *
                           max(0.0, min(y1, my + mh) - max(y0, my)) / area
                           for mx, my, mw, mh in masks), default=0.0)
            if overlap >= config["EXCLUDE_OVERLAP_RATIO"]:
                return -1000.0 + clearance
            return clearance - .03 * float(np.abs(np.asarray(goal) - current).sum())

        # Move only one promising view to the front. Preserve the rest of the
        # broad sweep and reject a reorder if it would break a direct MoveJ
        # transition or its full-tool board clearance.
        board = np.asarray(model["T_base_board"], float)
        for candidate in sorted(remaining, key=score, reverse=True):
            if score(candidate) <= min_clearance_px:
                break
            route = [candidate] + [goal for goal in remaining if goal != candidate]
            previous = current
            try:
                for goal in route:
                    if profile is None:
                        if np.abs(np.asarray(goal) - previous).max() > 50:
                            raise GraspPreflightError("观察位连接角度过大")
                    else:
                        _board_clear_path(previous, goal, profile, board, 50)
                    previous = np.asarray(goal)
            except GraspPreflightError:
                continue
            return route
        # If the fragment cannot be projected into a safe complete view,
        # keep the broad sweep instead of trusting a biased centroid.
        return list(remaining)
    except (OSError, KeyError, TypeError, ValueError, ArithmeticError, np.linalg.LinAlgError):
        return list(remaining)


def _require_outside_board_override(fit, execute, profile):
    if (not fit["footprint_inside_board"] and execute and
            not (isinstance(profile, dict) and profile.get("_host_operator_override"))):
        raise GraspPreflightError("板外抓取仅允许显式 grasp override；普通抓取不执行")


def _source_verification_poses(observed, hover):
    """Search small camera adjustments around the already checked lift pose."""
    poses = [tuple(observed), *BOARD_OBSERVATION_POSES]
    anchor = np.round(np.asarray(hover, float) / [5, 5, 5, 1, 10, 1]) * \
        [5, 5, 5, 1, 10, 1]
    for d1, d2, d3, d5 in itertools.product(
            (-10, -5, 0, 5, 10), (-5, 0, 5),
            (-10, -5, 0, 5, 10), (-10, 0, 10, 20)):
        q = (anchor[0] + d1, anchor[1] + d2, anchor[2] + d3,
             hover[3], anchor[4] + d5, hover[5])
        if np.all(np.asarray(q) >= JOINT_MIN) and np.all(np.asarray(q) <= JOINT_MAX):
            poses.append(tuple(float(value) for value in q))
    return list(dict.fromkeys(poses))


def _receiver_view_profile(place_plan):
    """Load a manually calibrated camera view for one fixed receiver."""
    if not RECEIVER_VIEW_PATH.exists():
        return None
    data = json.loads(RECEIVER_VIEW_PATH.read_text(encoding="utf-8"))
    if data.get("schema_version") != 1 or data.get("safe_route_confirmed") is not True:
        raise GraspPreflightError("接收盒观察位未完成人工路径确认")
    release = np.asarray(data.get("release_joints_deg"), float)
    observation = np.asarray(data.get("observation_joints_deg"), float)
    roi = np.asarray(data.get("receiver_roi_xyxy"), float)
    if (release.shape != (6,) or observation.shape != (6,) or
            not np.isfinite(release).all() or not np.isfinite(observation).all() or
            np.any(observation < JOINT_MIN) or np.any(observation > JOINT_MAX) or
            np.max(np.abs(release - place_plan["release_joints_deg"])) > .3):
        raise GraspPreflightError("接收盒观察位与本次放置六轴角度不匹配")
    if (roi.shape != (4,) or not np.isfinite(roi).all() or
            not (0 <= roi[0] < roi[2] <= 400 and
                 0 <= roi[1] < roi[3] <= 240) or
            roi[2] - roi[0] < 20 or roi[3] - roi[1] < 20):
        raise GraspPreflightError("接收盒图像 ROI 无效")
    return {"joints_deg": observation.tolist(), "receiver_roi_xyxy": roi.tolist(),
            "profile_path": str(RECEIVER_VIEW_PATH)}


def _outcome_view_plan(target, grasp_plan, targets, place_plan, profile, obstacles):
    """Preflight optional verification moves before sending any grasp motion."""
    board = np.asarray(json.loads(BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
    source = target["cube_fit"]["board_top_center_mm"][:2]
    color = target["color"]
    yaw = target["cube_fit"]["cube_yaw_deg"]
    low = grasp_plan["descent"][-1]["joints_deg"]
    hover = grasp_plan["pregrasp"]["joints_deg"]
    carrying = _carrying_profile(profile, targets, low)
    carried = carrying["components"][-1]
    source_obstacles = dict(obstacles)
    source_obstacles[(color, target["track_id"])] = np.array([source[0], source[1], -12.5])
    other_centers = [position[:2] for position in obstacles.values()]
    source_candidates = _source_verification_poses(
        target["geometry"]["joints_deg"], hover)
    fingers = [component for component in carrying["components"]
               if component.get("name") in ("left_finger", "right_finger")]
    source_view = None
    source_notes = []
    visible_candidates = []
    for q in source_candidates:
        evidence = view_evidence(source, color, q, yaw_deg=yaw,
                                 carried_component=carried,
                                 occluding_components=fingers,
                                 obstructing_centers=other_centers)
        if not evidence["usable"]:
            if evidence["reason"] not in source_notes:
                source_notes.append(evidence["reason"])
            continue
        distance = float(np.sum(np.abs(np.asarray(q) - hover)))
        margin = evidence["roi_margin_px"]
        visible_candidates.append(((margin < 20, distance, -margin), q, evidence))
    for _, q, evidence in sorted(visible_candidates):
        try:
            _validate_swept_path(hover, q, carrying, board, "抓取结果复查")
            _validate_obstacle_path(hover, q, carrying, board, source_obstacles,
                                    "抓取结果复查")
            if np.any(np.abs(np.asarray(q) - hover) > LARGE_MOVE_LIMITS_DEG):
                raise GraspPreflightError("复查观察位单轴跨度过大")
        except GraspPreflightError as error:
            if str(error) not in source_notes:
                source_notes.append(str(error))
            continue
        # Where the cube in the closed gripper appears in this view; a same-color
        # blob there is the held cube, not a cube left elsewhere on the board.
        source_view = dict(joints_deg=list(q), visibility=evidence,
                           held_cube_bbox_xyxy=projected_cube_bbox(
                               source, q, carried_component=carried))
        break
    destination_view = None
    destination_baseline_view = None
    destination_method = None
    destination_notes = []
    release_view = None
    if place_plan is not None:
        released_at = place_plan["release_joints_deg"]
        held_bbox = projected_cube_bbox(source, released_at,
                                        carried_component=carried)
        if held_bbox is not None:
            roi = [max(0.0, held_bbox[0] - 8),
                   max(0.0, held_bbox[1] - 8),
                   min(400.0, held_bbox[2] + 8),
                   min(240.0, held_bbox[3] + 8)]
            if (20 <= roi[2] - roi[0] <= 200 and
                    20 <= roi[3] - roi[1] <= 180):
                release_view = {"joints_deg": list(released_at),
                                "held_cube_roi_xyxy": roi,
                                "predicted_held_bbox_xyxy": held_bbox}
        center = place_plan["predicted_cube_center_board_mm"]
        destination = center[:2]
        gap = place_plan["predicted_cube_bottom_gap_mm"]
        if 2 <= gap <= 20:
            initial_q = target["geometry"]["joints_deg"]
            initial = view_evidence(destination, color, initial_q,
                                    obstructing_centers=[source, *other_centers])
            if initial["usable"]:
                destination_baseline_view = dict(joints_deg=list(initial_q),
                                                 visibility=initial)
            placed_obstacles = dict(obstacles)
            placed_obstacles[("PLACED", target["track_id"])] = np.array(
                [destination[0], destination[1], -12.5])
            for q in BOARD_OBSERVATION_POSES:
                evidence = view_evidence(destination, color, q,
                                         obstructing_centers=[source, *other_centers])
                if not evidence["usable"]:
                    destination_notes.append(evidence["reason"])
                    continue
                try:
                    _board_clear_path(RESTING_JOINTS_DEG, q, profile, board, 50)
                    _validate_obstacle_path(RESTING_JOINTS_DEG, q, profile, board,
                                            placed_obstacles, "放置结果复查")
                except GraspPreflightError as error:
                    destination_notes.append(str(error))
                    continue
                if destination_view is None or np.sum(np.abs(np.asarray(q) -
                        RESTING_JOINTS_DEG)) < np.sum(np.abs(np.asarray(
                        destination_view["joints_deg"]) - RESTING_JOINTS_DEG)):
                    destination_view = dict(joints_deg=list(q), visibility=evidence)
            if destination_view is not None:
                destination_method = "board_cube_fit"
        else:
            try:
                receiver_view = _receiver_view_profile(place_plan)
                if receiver_view is not None:
                    initial_q = target["geometry"]["joints_deg"]
                    observation_q = receiver_view["joints_deg"]
                    for start, end, label, scene in (
                            (initial_q, observation_q, "接收盒放前观察", source_obstacles),
                            (RESTING_JOINTS_DEG, observation_q,
                             "接收盒放后观察", obstacles)):
                        if np.any(np.abs(np.asarray(end) - start) > LARGE_MOVE_LIMITS_DEG):
                            raise GraspPreflightError("%s单轴跨度过大" % label)
                        _validate_swept_path(start, end, profile, board, label)
                        _validate_obstacle_path(start, end, profile, board,
                                                scene, label)
                    destination_view = receiver_view
                    destination_baseline_view = receiver_view
                    destination_method = "receiver_roi"
                else:
                    destination_notes.append(
                        "放置底面高出纸面约 %.1f mm，缺少接收盒观察位标定" % gap)
            except (GraspPreflightError, OSError, ValueError, TypeError) as error:
                destination_notes.append("接收盒复查规划失败：%s" % error)
    return {"source_view": source_view, "source_unavailable_reasons": source_notes,
            "release_view": release_view,
            "destination_view": destination_view,
            "destination_baseline_view": destination_baseline_view,
            "destination_method": destination_method,
            "destination_unavailable_reasons": destination_notes}


def make_plan(target, current):
    """Preview uses the measured offset without activating a blocked TCP."""
    targets = build_grasp_targets(target, pregrasp_above_top_mm=65,
                                  grasp_center_height_mm=28, lift_above_top_mm=65)
    pre = solve_position_ik(targets["command_base_mm"]["pregrasp"], current, [0, 0, 125])
    low = solve_position_ik(targets["command_base_mm"]["grasp"], pre["joints_deg"], [0, 0, 125])
    return targets, {"pregrasp": pre, "descent": [low], "lift": pre,
                     "motion_implementation": "one_direct_MoveJ_per_phase"}


def make_place_plan(place_board_xy, grasp_plan, targets):
    """Plan a board-relative destination for a 25 mm cube."""
    xy = np.asarray(place_board_xy, dtype=float)
    if xy.shape != (2,) or not np.isfinite(xy).all():
        raise GraspPreflightError("放置位置必须包含两个有限的 Board 毫米坐标")
    x, y = xy
    if not (12.5 <= x <= 169.5 and 12.5 <= y <= 207.5):
        raise GraspPreflightError(
            "放置方块会超出 182x220 mm 标定板；中心范围 X=12.5~169.5、Y=12.5~207.5")
    board = np.asarray(json.loads(BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
    hover_z = float(targets["command_board_mm"]["pregrasp"][2])
    # Release with the carried cube about 5 mm above the board. This avoids
    # driving the cube into the surface while keeping the placement drop small.
    release_clearance_mm = 5.0
    place_z = float(targets["command_board_mm"]["grasp"][2]) - release_clearance_mm

    def base(point):
        return (board @ np.r_[point, 1.0])[:3]

    source_hover = grasp_plan["pregrasp"]["joints_deg"]
    carry = solve_position_ik(base([x, y, hover_z]), source_hover, [0, 0, 125])
    place = solve_position_ik(base([x, y, place_z]), carry["joints_deg"], [0, 0, 125])
    carry_delta = np.abs(np.asarray(carry["joints_deg"]) - source_hover)
    exceeded = np.flatnonzero(carry_delta > LARGE_MOVE_LIMITS_DEG)
    if exceeded.size:
        axis = int(exceeded[np.argmax(carry_delta[exceeded] - LARGE_MOVE_LIMITS_DEG[exceeded])])
        raise GraspPreflightError(
            "搬运目标 J%d 变化 %.3f°，超过阈值 %.1f°" %
            (axis + 1, carry_delta[axis], LARGE_MOVE_LIMITS_DEG[axis]))
    if np.max(np.abs(np.asarray(place["joints_deg"]) - carry["joints_deg"])) > 50.0:
        raise GraspPreflightError("放置下降需要单轴变化超过 50°")
    return {
        "destination_board_xy_mm": [float(x), float(y)],
        "destination_cube_center_board_mm": [float(x), float(y), -12.5],
        "carry_hover": carry,
        "place": place,
        "retreat": carry,
        "release_pulse_us": 2000,
        "release_clearance_above_board_mm": release_clearance_mm,
    }


def _carrying_profile(profile, targets, grasp_joints):
    checked = copy.deepcopy(profile)
    board = np.asarray(json.loads(BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
    pose = np.asarray(forward_kinematics(grasp_joints)["T_base_tcp"], dtype=float)
    cube_board = np.r_[targets["physical_board_mm"]["cube_center"], 1.0]
    cube_base = (board @ cube_board)[:3]
    center_tcp = pose[:3, :3].T @ (cube_base - pose[:3, 3])
    rotation_tcp_cube = pose[:3, :3].T @ board[:3, :3]
    checked["cube_bounds_board_mm"] = list(NO_CUBE_BOUNDS_BOARD_MM)
    checked["components"].append({
        "name": "carried_cube",
        "role": "carried_object",
        "frame": "tcp",
        "center_mm": center_tcp.tolist(),
        "half_size_mm": [12.5, 12.5, 12.5],
        "rotation_matrix": rotation_tcp_cube.tolist(),
    })
    return checked


def _validate_swept_path(start, end, profile, board, label):
    start, end = np.asarray(start, float), np.asarray(end, float)
    count = max(1, int(np.ceil(np.max(np.abs(end - start)) / .1)))
    sampling = segment_sampling_margin(start.tolist(), end.tolist(), profile, count)
    # 逐点口径同 check_pose，整段一次批量算（fast_safety）
    index, reasons, minimum = fast_safety.check_poses(np.linspace(start, end, count + 1), board, profile, sampling)
    if index is not None:
        raise GraspPreflightError("[Safety] %s路径碰撞：%s" % (label, ",".join(reasons)))
    return {"samples": count + 1, "minimum_clearance_mm": minimum}


def _validate_obstacle_path(start, end, profile, board, obstacles, label):
    if not obstacles:
        return
    start, end = np.asarray(start, float), np.asarray(end, float)
    board_transform(board.tolist())
    count = max(1, int(np.ceil(np.max(np.abs(end - start)) / .1)))
    margin = (profile["clearance_margin_mm"] + profile["geometry_uncertainty_mm"] +
              segment_sampling_margin(start.tolist(), end.tolist(), profile, count))
    obstacle_half = [12.5 * np.sqrt(2) + margin] * 2 + [12.5 + margin]
    hit = fast_safety.first_obstacle_hit(np.linspace(start, end, count + 1), profile, board,
                                         obstacles, obstacle_half)
    if hit is not None:
        raise GraspPreflightError("%s时 %s 可能碰到其他 %s 物块" % (label, hit[1], hit[2][0]))


def _validate_placed_cube_departure(route_start, route, profile, board,
                                    cube_center_board, cube_half_board):
    """Allow the opening gripper's initial overlap, then forbid re-entry."""
    board_transform(board.tolist())
    center = [float(cube_center_board[0]), float(cube_center_board[1]), -12.5]
    half = [float(cube_half_board[0]) + 2.0,
            float(cube_half_board[1]) + 2.0, 14.5]
    samples = []
    previous = np.asarray(route_start, float)
    for endpoint in route:
        endpoint = np.asarray(endpoint, float)
        count = max(1, int(np.ceil(np.max(np.abs(endpoint - previous)) / .1)))
        samples.append(np.linspace(previous, endpoint, count + 1))
        previous = endpoint
    # 逐点是否与方块相交（fast_safety 批量，口径同 _box_in_board/_boxes_intersect）
    samples = np.concatenate(samples)
    intersecting = np.zeros(len(samples), bool)
    for _, box_center, rotation, box_half in fast_safety.components_in_board(samples, profile, board):
        intersecting |= fast_safety.boxes_intersect(box_center, rotation, box_half, center, half)
    if intersecting.all():
        raise GraspPreflightError("[Safety] 回位终点仍与刚放下的方块重叠")
    if intersecting[int(np.argmin(intersecting)):].any():
        raise GraspPreflightError("[Safety] 回位路径再次扫入刚放下的方块")


def validate_place_plan(place_plan, grasp_plan, targets, profile, obstacles):
    board = np.asarray(json.loads(BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
    source_low = grasp_plan["descent"][-1]["joints_deg"]
    source_hover = grasp_plan["pregrasp"]["joints_deg"]
    destination_hover = place_plan["carry_hover"]["joints_deg"]
    destination_low = place_plan["place"]["joints_deg"]
    carrying = _carrying_profile(profile, targets, source_low)
    checks = {
        "carry": _validate_swept_path(
            source_hover, destination_hover, carrying, board, "带物搬运"),
        "place_descent": _validate_swept_path(
            destination_hover, destination_low, carrying, board, "带物放置下降"),
    }
    released = copy.deepcopy(profile)
    released["cube_bounds_board_mm"] = list(NO_CUBE_BOUNDS_BOARD_MM)
    checks["post_release_retreat"] = _validate_swept_path(
        destination_low, destination_hover, released, board, "松爪后抬升")
    _validate_obstacle_path(source_hover, destination_hover, carrying, board, obstacles, "带物搬运")
    _validate_obstacle_path(destination_hover, destination_low, carrying, board, obstacles, "带物放置")
    _validate_obstacle_path(destination_low, destination_hover, released, board, obstacles, "松爪后抬升")
    return checks


# 按纸面位置算放置角时夹爪中心离纸高度：伺服夹取高度 22/25/28 mm → 方块底面离纸约 11/8/5 mm（板内要求 2～20）
PLACE_TCP_HEIGHT_MM = 33.0


def place_joint_problems(place_joints_deg):
    """放置角逐轴检查（固件限位），返回中文问题列表；空 = 通过。开始任务前就调用，免得先动臂再被拒。"""
    try:
        goal = np.asarray([float(value) for value in place_joints_deg], dtype=float)
    except (TypeError, ValueError):
        return ["放置角必须是 6 个数值"]
    if goal.shape != (6,) or not np.isfinite(goal).all():
        return ["放置角必须是 6 个有限数值"]
    return ["J%d=%.2f° 超出限位 %.0f～%.0f°" % (axis + 1, goal[axis], JOINT_MIN[axis], JOINT_MAX[axis])
            for axis in range(6) if not JOINT_MIN[axis] <= goal[axis] <= JOINT_MAX[axis]]


def place_joints_for_board_xy(xy, *, tcp_height_mm=PLACE_TCP_HEIGHT_MM, seed=None, corrected=True):
    """纸面 (x, y) mm 正上方 tcp_height_mm 处的放置角（位置 IK，腕部取标准姿态）；超限或无解抛 GraspPreflightError。

    corrected：xy 是想让方块落到的真实纸面位置，按 place_correction 修纸面 x。放回原位时 xy 是夹取时的模型夹爪位置，
    和抓取有同样的偏差，要传 False。纸面外的位置也可以算（按纸面平面外延），只是落点区域不在标定范围内、需现场确认。"""
    board = np.asarray(json.loads(BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
    target = place_correction.corrected_xy(xy) if corrected else xy
    point = (board @ [float(target[0]), float(target[1]), -float(tcp_height_mm), 1.0])[:3]
    seed = BOARD_OBSERVATION_POSES[0] if seed is None else seed
    try:
        solved = solve_position_ik(point, list(seed), [0, 0, 125])
    except (GraspPreflightError, ValueError) as error:
        raise GraspPreflightError("纸面 (%.1f, %.1f) mm 上方 %.0f mm 无逆解：%s" %
                                  (xy[0], xy[1], tcp_height_mm, error)) from error
    joints = [float(value) for value in solved["joints_deg"]]
    problems = place_joint_problems(joints)
    if problems or solved["position_error_mm"] > .5:
        raise GraspPreflightError("纸面 (%.1f, %.1f) mm 够不到：%s" % (
            xy[0], xy[1], "；".join(problems) or "逆解误差 %.1f mm" % solved["position_error_mm"]))
    return joints


def _carry_grasp_plan(plan, servo_plan):
    """伺服夹取时方块是在伺服末点被夹住的（高度 22/25/28 mm、斜向姿态），不是开环规划的夹取位（28 mm、竖直下探）。

    带物检查（放置离纸高度、搬运扫掠、复查视角）都按方块相对夹爪的位置推算，必须用实际夹取姿态。
    22 mm 夹取时方块在夹爪里比开环口径高约 6 mm：10-21 第 2 次实机放置角按开环算底面离纸 5.9 mm，
    按实际夹取是 12.1 mm（偏安全，但板内 2～20 mm 的判断和带物碰撞检查都会算错）。"""
    if servo_plan is None:
        return plan
    carry = copy.deepcopy(plan)
    final = servo_plan["steps"][-1]
    q = list(final["q"])
    if final.get("final_roll_j6") is not None:
        q[5] = final["final_roll_j6"]          # 收敛后原地转正手指：方块是以这个腕部姿态被夹住的
    carry["descent"][-1]["joints_deg"] = q
    return carry


def make_joint_place_plan(place_joints_deg, grasp_plan, targets, profile, obstacles):
    """Use the six MoveJ angles as the release pose, then plan return to rest."""
    problems = place_joint_problems(place_joints_deg)
    if problems:
        raise GraspPreflightError("放置角超出关节限位：" + "；".join(problems))
    goal = np.asarray(place_joints_deg, dtype=float)
    source_low = np.asarray(grasp_plan["descent"][-1]["joints_deg"], float)
    source_hover = np.asarray(grasp_plan["pregrasp"]["joints_deg"], float)
    board = np.asarray(json.loads(BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
    board_frame = board_transform(board.tolist())
    carrying = _carrying_profile(profile, targets, source_low)
    cube = carrying["components"][-1]
    center, rotation, half = _box_in_board(cube, forward_kinematics(goal), board_frame)
    extents = [sum(abs(rotation[axis][i]) * half[i] for i in range(3))
               for axis in range(3)]
    bottom_gap = -center[2] - extents[2]
    inside_board = (0 <= center[0] - extents[0] and
                    center[0] + extents[0] <= 182 and
                    0 <= center[1] - extents[1] and
                    center[1] + extents[1] <= 220)
    # MoveJ coordinates may deliberately place the cube in a receptacle
    # outside the calibration board.  The board is still a collision obstacle,
    # but its footprint is not a restriction on the destination pose.
    if inside_board and not 2.0 <= bottom_gap <= 20.0:
        raise GraspPreflightError(
            "板内放置位方块底面距板 %.2f mm，需在 2～20 mm 内" % bottom_gap)
    if not inside_board and bottom_gap < 2.0:
        raise GraspPreflightError(
            "板外放置位低于板面安全高度：预测净空 %.2f mm" % bottom_gap)

    delta = np.abs(goal - source_hover)
    exceeded = np.flatnonzero(delta > LARGE_MOVE_LIMITS_DEG)
    if exceeded.size:
        axis = int(exceeded[0])
        raise GraspPreflightError(
            "搬运到放置位 J%d 变化 %.2f°，超过 %.0f°" %
            (axis + 1, delta[axis], LARGE_MOVE_LIMITS_DEG[axis]))
    validation = {"carry_to_release": _validate_swept_path(
        source_hover, goal, carrying, board, "带物搬运到松爪位")}
    _validate_obstacle_path(source_hover, goal, carrying, board, obstacles, "带物搬运")

    released = copy.deepcopy(profile)
    released["cube_bounds_board_mm"] = list(NO_CUBE_BOUNDS_BOARD_MM)
    # One direct return if allowed, otherwise a distinct retreat via the
    # already checked source hover before the final resting move.
    route = ([RESTING_JOINTS_DEG] if np.all(
        np.abs(RESTING_JOINTS_DEG - goal) <= LARGE_MOVE_LIMITS_DEG)
        else [source_hover, RESTING_JOINTS_DEG])
    previous = goal
    for index, waypoint in enumerate(route):
        change = np.abs(waypoint - previous)
        if np.any(change > LARGE_MOVE_LIMITS_DEG):
            axis = int(np.argmax(change - LARGE_MOVE_LIMITS_DEG))
            raise GraspPreflightError(
                "回 resting 第 %d 段 J%d 变化 %.2f°，超过 %.0f°" %
                (index + 1, axis + 1, change[axis], LARGE_MOVE_LIMITS_DEG[axis]))
        key = "return_to_rest_%d" % (index + 1)
        validation[key] = _validate_swept_path(
            previous, waypoint, released, board, "松爪后回 resting")
        _validate_obstacle_path(previous, waypoint, released, board, obstacles,
                                "松爪后回 resting")
        previous = waypoint
    if inside_board:
        _validate_placed_cube_departure(
            goal, route, released, board, center, extents)
    return {
        "release_joints_deg": goal.tolist(),
        "predicted_cube_center_board_mm": [float(value) for value in center],
        "predicted_cube_bottom_gap_mm": float(bottom_gap),
        "destination_inside_board": bool(inside_board),
        "return_waypoints_deg": [waypoint.tolist() for waypoint in route],
        "validation": validation,
        "release_pulse_us": 2000,
    }


def _validate_direct_carry_from_source_view(source_view, place_plan,
                                            grasp_plan, targets, profile, obstacles):
    """Check the direct carried-object MoveJ after source visual verification."""
    start = np.asarray(source_view["joints_deg"], float)
    goal = np.asarray(place_plan["release_joints_deg"], float)
    delta = np.abs(goal - start)
    if np.any(delta > LARGE_MOVE_LIMITS_DEG):
        raise GraspPreflightError("复查位直达放置位的单轴跨度过大")
    board = np.asarray(json.loads(BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
    low = grasp_plan["descent"][-1]["joints_deg"]
    carrying = _carrying_profile(profile, targets, low)
    swept = _validate_swept_path(start, goal, carrying, board, "复查位带物直达松爪位")
    _validate_obstacle_path(start, goal, carrying, board, obstacles,
                            "复查位带物直达松爪位")
    return swept


def _board_clear_path(start, end, profile, board, minimum_mm):
    start, end = np.asarray(start), np.asarray(end)
    if (np.any(end < JOINT_MIN) or np.any(end > JOINT_MAX) or
            np.abs(end - start).max() > 50):
        raise GraspPreflightError("直接运动超出关节范围或单轴变化超过 50 度")
    transform = board_transform(board.tolist())
    minimum = float("inf")
    for q in np.linspace(start, end, 501):
        pose = forward_kinematics(q)
        for component in profile["components"]:
            center, rotation, half = _box_in_board(component, pose, transform)
            height = -center[2] - sum(abs(rotation[2][i]) * half[i] for i in range(3))
            minimum = min(minimum, height)
    sampling = segment_sampling_margin(start.tolist(), end.tolist(), profile, 500)
    margin = profile["clearance_margin_mm"] + profile["geometry_uncertainty_mm"] + sampling
    if minimum < max(minimum_mm, margin):
        raise GraspPreflightError("路径工具离板净空 %.2f mm 不足" % minimum)
    return minimum


def _lift_check(start, end, profile, board):
    minimum = _board_clear_path(start, end, profile, board, 0)
    initial = np.asarray(forward_kinematics(start)["T_base_tcp"])
    inverse = np.linalg.inv(board)
    center = (inverse @ initial @ [0, 0, 125, 1])[:3]
    # Follow the carried cube's eight corners, including wrist rotation.
    radius = 12.5 * np.sqrt(2)  # Covers every in-plane cube rotation.
    corners = np.array([[center[0] + x, center[1] + y, z, 1]
                        for x in (-radius, radius) for y in (-radius, radius) for z in (-25, 0)])
    local = np.linalg.inv(initial) @ board @ corners.T
    previous = 0.0
    for q in np.linspace(start, end, 501):
        pose = np.asarray(forward_kinematics(q)["T_base_tcp"])
        height = -float(np.max((inverse @ pose @ local)[2]))
        if height < -1e-6 or height < previous - .05:
            raise GraspPreflightError("带物抬升路径存在角点下降或穿板")
        previous = height
    return {"samples": 501, "minimum_tool_board_clearance_mm": minimum}


def _scene_obstacles(target, joints, *, allow_adjacent_tabletop=False, notes=None):
    scene = target.get("scene_objects")
    if not isinstance(scene, list):
        raise GraspPreflightError("观察器没有返回其他物块信息")
    obstacles = {}
    chosen = (target["color"], target["track_id"])
    for item in scene:
        key = (item.get("color"), item.get("track_id"))
        if key == chosen:
            continue
        try:
            fit = fit_cube(item, joints, allow_adjacent_tabletop=allow_adjacent_tabletop)
        except (CubeLocalizationError, KeyError, TypeError, ValueError) as error:
            raise GraspPreflightError("其他物块被遮挡或定位不可靠，无法检查扫碰") from error
        if item.get("strict") is not True and notes is not None:
            # "strict" describes only the frame that closed the target window;
            # the dark green cube often misses one frame.  A box that still fits
            # a whole 25 mm cube (fit_cube rejects clipped or poorly fitting
            # boxes) is localized well enough for the swept-volume check.
            notes.append("%s 物块该帧未达严格条件，按其完整外接框拟合位置参与扫碰检查" % key[0])
        obstacles[key] = np.array(fit["board_top_center_mm"]) + [0, 0, 12.5]
    return obstacles


def _check_other_blocks(current, plan, profile, board, obstacles):
    if not obstacles:
        return
    transform = board_transform(board.tolist())
    hover = np.array(plan["pregrasp"]["joints_deg"])
    low = np.array(plan["descent"][-1]["joints_deg"])
    for phase, start, end in (("接近", current, hover), ("下降", hover, low), ("抬升", low, hover)):
        margin = (profile["clearance_margin_mm"] + profile["geometry_uncertainty_mm"] +
                  segment_sampling_margin(list(start), list(end), profile, 500))
        half = [12.5 * np.sqrt(2) + margin, 12.5 * np.sqrt(2) + margin, 12.5 + margin]
        for q in np.linspace(start, end, 501):
            pose = forward_kinematics(q)
            for component in profile["components"]:
                center, rotation, dimensions = _box_in_board(component, pose, transform)
                for key, other in obstacles.items():
                    if _boxes_intersect(center, rotation, dimensions, other, half):
                        raise GraspPreflightError("%s时 %s 可能碰到其他 %s 物块" %
                                                  (phase, component["name"], key[0]))
            if phase == "抬升":
                # Circumscribed sphere covers the carried cube at every orientation.
                center = (np.linalg.inv(board) @ np.array(pose["T_base_tcp"]) @ [0, 0, 125, 1])[:3]
                carried_radius = np.linalg.norm([12.5, 12.5, 28 - 12.5])
                for key, other in obstacles.items():
                    if np.linalg.norm(center - other) <= carried_radius + np.linalg.norm(half):
                        raise GraspPreflightError("抬升物块可能碰到其他 %s 物块" % key[0])


class GraspRunner:
    def __init__(self, port, emit=print):
        self.port, self.emit = port, emit
        self.log = emit if isinstance(emit, TaskLogger) else TaskLogger(sink=emit)
        self.armed = False
        self.motion_may_be_active = False
        self.motion_count = 0
        self.phase = "preflight"
        self.vision_stopped = False
        self.last_vision_target = None
        self.vision_error_px = None
        self.observation_diagnostics = []
        self.preferred_observation_pose = None
        self.started_at = time.monotonic()
        self.timeline_s = []
        self._commanded_speed = None
        self._commanded_accel = None
        self.robot_state = "UNKNOWN"
        self.outcome = {}
        # "direct"：悬停 → 垂直下探（开环）；"servo"：斜向接近、一路视觉闭环到夹取位
        self.approach_mode = "direct"
        self.servo_reference_path = None
        self.servo_events = []           # 本次板端闭环逐帧事件（带板端时间戳 t 与电脑接收时间 pc_time）
        self.servo_attempts = []         # 每次伺服接近的结果摘要（含退回、重新定位）
        self._servo_last_tag = None
        self._servo_done_at = None
        # 目标锁定方式："observe" = 观察位开环定位（原链路）；"track" = 模式 A 先板端跟踪对准、静止后在对准位定位
        # （tools/servo/servo_modes.py）。track_settings 为 servo_modes.TrackSettings（None = 默认值）
        self.acquire_mode = "observe"
        self.track_settings = None
        self.place_at_source = False
        self.track_attempts = []

    def mark(self, event):
        self.timeline_s.append([event, round(time.monotonic() - self.started_at, 3)])

    def stop_vision(self):
        if self.vision_stopped:
            return True
        self.mark("vision_stop_start")
        if self.value("__import__('vision_service').stop()", 15) is not True:
            raise GraspPreflightError("vision stop 未确认完成")
        self.vision_stopped = True
        self.mark("vision_stop_done")
        self.log.success("SYSTEM", "视觉服务已确认停止")
        return True

    def value(self, expression, timeout=20):
        return _value(self.port, expression, timeout)

    def _scene_window(self, color, timeout_s=8.0):
        """Read six frames and bracketing joint feedback in one board call."""
        expression = ("__import__('grasp_observer').collect_scene_window("
                      "color=%r,required=%d,timeout_ms=%d,joint_feedback=True)" %
                      (color, REQUIRED_FRAMES, round(timeout_s * 1000)))
        self.mark("scene_window_start:" + self.phase)
        evidence = self.value(expression, max(12, timeout_s + 8))
        self.mark("scene_window_done:" + self.phase)
        return evidence if isinstance(evidence, dict) else {}

    @staticmethod
    def _scene_joint_feedback(evidence):
        if not isinstance(evidence, dict) or not isinstance(evidence.get("samples"), list):
            return None, None, "复查图像或关节反馈缺失"
        try:
            before = np.asarray(evidence["joints_before"], float)
            after = np.asarray(evidence["joints_after"], float)
        except (KeyError, TypeError, ValueError):
            return None, None, "复查关节反馈缺失"
        if (before.shape != (3, 6) or after.shape != (3, 6) or
                not np.isfinite(before).all() or not np.isfinite(after).all() or
                np.any(before < JOINT_MIN) or np.any(before > JOINT_MAX) or
                np.any(after < JOINT_MIN) or np.any(after > JOINT_MAX)):
            return None, None, "复查关节反馈无效或超限"
        if (np.ptp(before, axis=0).max() > .1 or
                np.ptp(after, axis=0).max() > .1):
            return None, None, "复查前后机械臂未静止"
        current = before[-1]
        drift = np.abs(after[-1] - current)
        return current, drift, None

    def _verify_region(self, color, expected_xy, view):
        if view is None:
            return {"state": "unknown", "reason": "无安全且无遮挡的复查视角"}
        evidence = self._scene_window(color)
        current, drift, fault = self._scene_joint_feedback(evidence)
        if fault:
            return {"state": "unknown", "reason": fault}
        # Same per-axis tolerance as move(): J6 is after the camera.
        if not _joint_errors_within(current, view["joints_deg"]):
            return {"state": "unknown", "reason": "复查时相机姿态偏离计划"}
        # The camera is mounted before J6. A small J6 servo correction after
        # MoveJ does not move the camera enough to invalidate this view.
        if np.max(drift[:5]) > .1 or drift[5] > .5:
            return {"state": "unknown", "reason": "复查期间机械臂移动"}
        samples = evidence.get("samples", [])
        verdict = classify_region_samples(
            samples, color, expected_xy, current,
            projected_bbox_xyxy=view["visibility"]["projected_bbox_xyxy"],
            held_bbox_xyxy=view.get("held_cube_bbox_xyxy"))
        verdict["view_joints_deg"] = view["joints_deg"]
        verdict["frame_seq"] = [item["frame_seq"] for item in samples]
        verdict["projected_bbox_xyxy"] = view["visibility"]["projected_bbox_xyxy"]
        verdict["sample_detections"] = [
            {"frame_seq": item["frame_seq"],
             "detections": item.get("detections", [])} for item in samples]
        return verdict

    def _verify_source_with_retry(self, color, expected_xy, view):
        """Retry only an inconclusive read, once, without any arm command."""
        first = self._verify_region(color, expected_xy, view)
        attempts = [first]
        if first.get("state") == "unknown" and first.get("reason") in (
                "有效新帧不足", "检测不连续或轮廓不完整",
                "夹持区观测帧数、轨迹或位置不连续",
                "同色物体仍可见但与预测位置不符，无法确认原位已空"):
            self.log.warning("VISION", "原位复查不明确，在同一静止视角重采一次")
            attempts.append(self._verify_region(color, expected_xy, view))
        self.outcome["grasp_verification_attempts"] = attempts
        return attempts[-1]

    def _verify_receiver(self, color, view, *, roi_key="receiver_roi_xyxy",
                         region_name="接收盒"):
        """Inspect a fixed image ROI without applying board geometry."""
        evidence = self._scene_window(color)
        current, drift, fault = self._scene_joint_feedback(evidence)
        if fault:
            return {"state": "unknown", "reason": fault}
        if not _joint_errors_within(current, view["joints_deg"]):
            return {"state": "unknown", "reason": "%s复查时相机姿态偏离计划" %
                    region_name}
        if np.max(drift[:5]) > .1 or drift[5] > .5:
            return {"state": "unknown", "reason": "%s复查期间机械臂移动" % region_name,
                    "joint_drift_deg": drift.tolist(),
                    "sample_detections": evidence.get("samples", [])}
        samples = evidence.get("samples", [])
        verdict = classify_receiver_samples(
            samples, color, view[roi_key], region_name=region_name,
            require_complete=(region_name == "夹持区"))
        verdict["view_joints_deg"] = view["joints_deg"]
        verdict[roi_key] = view[roi_key]
        verdict["frame_seq"] = [item["frame_seq"] for item in samples]
        verdict["sample_detections"] = [
            {"frame_seq": item["frame_seq"],
             "detections": item.get("detections", [])} for item in samples]
        return verdict

    def arm(self):
        self.armed = True  # A lost response may still have granted authorization.
        if self.value("__import__('dummy_controller').arm_motion('I_UNDERSTAND_MOTION',300)") is not True:
            raise GraspPreflightError("运动授权失败")

    def open_gripper_at_start(self, status):
        """Operator request 2026-10-14: every grasp task starts fully open."""
        self.log.warning("GRIPPER", "任务开始时夹爪未张开（%s），自动张开到 2000 μs；夹着的物体会被松开" %
                         status.get("state"))
        self.mark("gripper_initial_open_start")
        self.arm()
        try:
            opened = self.value("__import__('local_gripper').set_pulse_us(2000)")
            if opened.get("last_cli_pulse_us") != 2000 or not opened.get("pwm_active"):
                raise GraspPreflightError("任务开始时夹爪 2000 us 张开未确认")
        finally:
            self.lock()
        time.sleep(GRIP_OPEN_SETTLE_S)
        self.mark("gripper_initial_open_done")
        self.log.success("GRIPPER", "2000 μs 张开指令已确认")

    def lock(self):
        if self.armed:
            if self.value("__import__('dummy_controller').disarm()") is not True:
                raise GraspPreflightError("运动授权锁回未确认")
            self.armed = False

    def move(self, goal, speed, label, *, max_joint_delta_deg=50.0,
             max_j2_delta_deg=None, max_j3_delta_deg=None):
        self.phase = label
        start, goal = _joints(self.port), np.asarray(goal, float)
        if (goal.shape != (6,) or not np.isfinite(goal).all() or
                np.any(goal < JOINT_MIN) or np.any(goal > JOINT_MAX)):
            raise GraspPreflightError("%s：运动目标无效或关节超限" % label)
        delta = np.abs(goal - start)
        limits = np.full(6, float(max_joint_delta_deg))
        if max_j2_delta_deg is not None:
            limits[1] = float(max_j2_delta_deg)
        if max_j3_delta_deg is not None:
            limits[2] = float(max_j3_delta_deg)
        # 起点是实测关节（反馈有 0.0x～0.3° 抖动），规划时按规划值判过的路径不应因读数差零点几度被拒：
        # 10-21 23:56 放置复查位（由 resting 走 J2 正好 50°）回 resting 时实测 −24.9998° → 50.0002° 被拦，臂停在复查位
        exceeded = np.flatnonzero(delta > limits + MOVE_FEEDBACK_TOLERANCE_DEG)
        if exceeded.size:
            axis = int(exceeded[np.argmax(delta[exceeded] - limits[exceeded])])
            raise GraspPreflightError(
                "%s：J%d 从 %.3f° 到 %.3f°，单次变化 %.3f° 超过 %.1f°" %
                (label, axis + 1, start[axis], goal[axis], delta[axis], limits[axis]))
        if speed != self._commanded_speed:
            self.value("__import__('dummy_controller').set_joint_speed(%s)" % speed)
            self._commanded_speed = speed
        if self._commanded_accel != MOVE_ACCEL_PERCENT:
            self.value("__import__('dummy_controller').set_joint_acc(%s)" % MOVE_ACCEL_PERCENT)
            self._commanded_accel = MOVE_ACCEL_PERCENT
        self.log.debug("%s | 起点关节=%s | 目标关节=%s | 速度=%.1f°/s" %
                       (label, start.tolist(), goal.tolist(), speed))
        self.log.motion("%s | MoveJ 指令待发送" % label, essential=True)
        self.mark("move_start:" + label)
        self.motion_may_be_active = True  # A lost ACK can still deliver motion.
        if self.value("__import__('dummy_controller').move_j(%s)" %
                      ",".join("%.9f" % x for x in goal)) is not True:
            raise GraspPreflightError("MoveJ 被拒绝")
        self.motion_count += 1
        # The firmware's 3% acceleration ramp can take much longer than the
        # nominal angle/speed quotient, especially on a long MoveJ.
        deadline = time.monotonic() + max(60, 3 * float(np.abs(goal - start).max()) / speed + 10)
        best, progress_at, hits = float("inf"), time.monotonic(), 0
        feedback_started = time.monotonic()
        while time.monotonic() < deadline:
            actual = _joints(self.port, goal=goal)
            error = float(np.abs(actual - goal).max())
            # Reuse the existing feedback read. File-only, nonblocking samples
            # distinguish joint oscillation from flex in the arm or camera mount.
            self.log.trace("MOTION_FEEDBACK | phase=%s | elapsed_s=%.3f | "
                           "q_deg=[%s] | max_error_deg=%.3f" % (
                               label, time.monotonic() - feedback_started,
                               ",".join("%.3f" % value for value in actual), error))
            arrived = _joint_errors_within(actual, goal)
            hits = hits + 1 if arrived else 0
            if hits >= ARRIVAL_CONFIRMATIONS:
                self.motion_may_be_active = False
                self.mark("move_done:" + label)
                self.log.debug("%s | 到位反馈=%s | 最大误差=%.3f°" %
                               (label, actual.tolist(), error))
                self.log.success("MOTION", "%s 已到达，关节反馈连续 %d 次在 J1–J5 %.1f°、J6 %.1f° 内" %
                                 (label, ARRIVAL_CONFIRMATIONS, ARRIVAL_TOLERANCE_DEG,
                                  J6_ARRIVAL_TOLERANCE_DEG))
                return actual
            if error < best - .03 or arrived:
                best, progress_at = min(best, error), time.monotonic()
            elif time.monotonic() - progress_at > 5:
                raise GraspPreflightError("%s 连续 5 秒无进展" % label)
            time.sleep(ARRIVAL_POLL_S)
        raise GraspPreflightError("%s 等待到位超时" % label)

    def recover(self):
        # Removing torque can drop the held cube or arm. Hold the measured
        # position and lock; never release the gripper on an exception.
        try:
            enter_friendly_repl(self.port)
            if self.motion_may_be_active:
                actual = _joints(self.port)
                accepted = self.value("__import__('dummy_controller').move_j(%s)" %
                                      ",".join("%.9f" % x for x in actual))
                if accepted is not True:
                    raise RuntimeError("保持当前位置指令被拒绝")
                self.log.action("当前位置保持指令已被控制器接受；停止状态未复核",
                                level="WARNING")
        except Exception as error:
            self.log.critical("ACTION", "无法确认机械臂已停止，请现场处理：%s" % error)
        finally:
            try:
                self.lock()
            except Exception as error:
                self.log.error("ACTION", "授权锁回失败：%s" % error)

    def hud(self, expression):
        """LCD 伺服界面（板端 servo_hud）只管显示：调用失败只记调试日志，不影响任务。"""
        try:
            return self.value(expression, 8)
        except Exception as error:
            self.log.debug("LCD 伺服界面未更新：%s" % error)
            return None

    def camera_lend_supported(self):
        """板上 vision_main 是否支持把运行中的相机借给伺服（10-21 起）；查一次缓存。"""
        if getattr(self, "_lend_supported", None) is None:
            try:
                self._lend_supported = self.value(servo_hud.LEND_SUPPORTED_EXPRESSION, 8) is True
            except Exception:
                self._lend_supported = False
        return self._lend_supported

    def start_vision(self, color, check_files=True):
        self.mark("vision_start_begin")
        # 伺服结束后保持着相机与伺服界面（或任务结果卡）：先释放，LCD 交还普通视觉
        self.hud(servo_hud.RELEASE_EXPRESSION)
        # 板端文件一致性每次任务核对一次（workflow 开头清标记）；伺服后重开视觉不再经串口重读 SD 卡算哈希
        # check_files=False：模式 A 跟踪前只要视觉在跑（借相机），文件核对留到复查前（10-24：开跑到展开前约 5 s）
        if check_files and not getattr(self, "_board_files_checked", False):
            for name in ("grasp_observer.py", "vision_geometry.py"):
                expected = hashlib.sha256((ROOT / "canmv" / name).read_bytes()).hexdigest()
                digest = self.value("(lambda f: (__import__('ubinascii').hexlify("
                                    "__import__('hashlib').sha256(f.read()).digest()).decode(),"
                                    "f.close())[0])(open('/sdcard/%s','rb'))" % name)
                if digest != expected:
                    raise GraspPreflightError("K230 的 %s 与主机不同，请部署后重试" % name)
            self._board_files_checked = True
        state = self.value("__import__('vision_service').get_service().status(log=False)")["state"]
        if state not in ("RUNNING", "STARTING"):
            if state not in ("STOPPED", "FAULT"):
                raise GraspPreflightError("视觉服务无法启动：%s" % state)
            if self.value("__import__('vision_service').start()", 60) is not True:
                raise GraspPreflightError("视觉服务启动失败")
        if self.value("__import__('vision_main').set_target_color(%r)" % color) != color:
            raise GraspPreflightError("视觉颜色切换失败")
        self.vision_stopped = False      # 伺服后重新定位会再次启动视觉，之后的 stop_vision 不能被跳过
        self.mark("vision_start_done")

    def _collect_at_observation(self, color, pose):
        """Require a full lock; diagnose fragments and retry full candidates."""
        # The camera runs at roughly 6-8 FPS, so 2.5 s allows many more than
        # the six distinct frames required for a lock. A visible complete
        # candidate still gets the longer second window below.
        target = _collect(self.port, color, EMPTY_OBSERVATION_TIMEOUT_MS)
        if target is not None:
            return target, None
        snapshot = _observation_snapshot(self.port, color)
        reason, retry = _observation_failure_reason(snapshot)
        diagnostic = {"pose_joints_deg": list(pose), "reason": reason,
                      "detector_snapshot": snapshot,
                      "detector_rejections": _detector_rejections(self.port)}
        self.observation_diagnostics.append(diagnostic)
        self.log.trace("OBSERVATION_LOCK_FAILED | %s" % diagnostic)
        if retry:
            # A complete fresh candidate merits one more window at this pose.
            # A partial frame is never promoted to a grasp target.
            target = _collect(self.port, color, 8000)
            if target is not None:
                return target, snapshot
            second_snapshot = _observation_snapshot(self.port, color)
            second_reason, _ = _observation_failure_reason(second_snapshot)
            diagnostic.update(retried=True, retry_reason=second_reason,
                              retry_detector_snapshot=second_snapshot)
            reason = second_reason
            if second_snapshot:
                snapshot = second_snapshot
            self.log.trace("OBSERVATION_RETRY_FAILED | %s" % diagnostic)
        if snapshot:
            self.log.vision("%s 有检测候选但未锁定：%s" % (color, reason))
        return None, snapshot

    def _recheck_target_before_motion(self, color, target):
        """Re-sample once at the same pose when a locked track briefly ages out."""
        attempts = []
        for attempt in range(2):
            fresh = _collect(self.port, color)
            attempts.append(None if fresh is None else fresh.get("track_id"))
            if fresh is not None and fresh.get("track_id") == target.get("track_id"):
                self.outcome["pre_motion_recheck"] = {
                    "attempt_track_ids": attempts, "retry_used": bool(attempt)}
                return fresh
        snapshot = _observation_snapshot(self.port, color)
        reason, retry = _observation_failure_reason(snapshot)
        record = {"attempt_track_ids": attempts,
                  "expected_track_id": target.get("track_id"),
                  "detector_snapshot": snapshot, "snapshot_reason": reason}
        same_track = bool(snapshot) and max(
            snapshot, key=lambda row: float(row.get("confidence") or 0)
        ).get("track_id") == target.get("track_id")
        if retry and same_track:
            # 10-15 绿块：同一轨迹仍在原处，只是轮廓质量在门限附近抖动，两个 4 s
            # 窗口都没凑齐六帧。机械臂未动，再给一个长窗口；锁定条件不变。
            self.log.vision("运动前复核：%s；同一观察位延长重采一次" % reason)
            fresh = _collect(self.port, color, 8000)
            attempts.append(None if fresh is None else fresh.get("track_id"))
            if fresh is not None and fresh.get("track_id") == target.get("track_id"):
                record.update(retry_used=True, long_window_used=True)
                self.outcome["pre_motion_recheck"] = record
                return fresh
        record["detector_rejections"] = _detector_rejections(self.port)
        self.outcome["pre_motion_recheck"] = record
        raise GraspPreflightError("接近前目标已丢失或发生身份切换")

    def find_target(self, color, execute, profile):
        self.phase = "相机搜索目标"
        if not execute:
            return _collect(self.port, color)
        current = _stable_joints(self.port)
        poses = list(observation_poses_for_color(color))
        if np.abs(current - RESTING_JOINTS_DEG).max() > RESTING_VIEW_RADIUS_DEG:
            target, snapshot = self._collect_at_observation(color, current)
            if target is not None:
                return target
        else:
            # resting 视角在 10-05 标定范围之外：2026-10-14 在 resting 锁定的方块
            # 与同帧纸面标签独立求解相差 9.1 mm，规划也会因关节变化过大被 IK 拒绝。
            snapshot = None
            self.log.vision("resting 视角定位不可靠，先移到观察位再锁定目标")
        preferred = self.preferred_observation_pose
        if preferred in poses:
            poses.remove(preferred)
            poses.insert(0, preferred)
            self.outcome["preferred_observation_pose"] = list(preferred)
        pending = [pose for pose in poses
                   if np.abs(current - pose).max() >= .3]
        if _partial_candidate(snapshot) is not None:
            pending = _rank_reveal_poses(pending, snapshot, current, color, profile)
            self.log.vision("目标轮廓不完整，调整相机视角寻找完整目标")
        elif snapshot is None:
            # resting 不锁定，但它的画面足以粗判方块在哪个观察位视野里：
            # 10-15 红块按固定顺序扫了 4 个观察位（约 50 s）才找到。只调整
            # 先去哪个观察位，锁定仍在观察位按六帧严格条件进行。
            hint = _observation_snapshot(self.port, color)
            item = _fresh_candidate(hint)
            if item is not None:
                ranked = _rank_reveal_poses(
                    pending, hint, current, color, profile, item=item,
                    min_clearance_px=RESTING_HINT_MIN_CLEARANCE_PX)
                if ranked and pending and ranked[0] != pending[0]:
                    self.log.vision("resting 画面已见 %s，先去覆盖它的观察位" % color)
                self.outcome["resting_view_hint"] = {
                    "detection": item, "first_pose": list(ranked[0]) if ranked else None}
                pending = ranked
        board = np.asarray(json.loads(BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
        while pending:
            goal = pending.pop(0)
            current = _stable_joints(self.port)
            if np.abs(current - goal).max() < .3:
                continue
            try:
                clearance = _board_clear_path(current, goal, profile, board, 50)
            except GraspPreflightError as error:
                self.log.warning("CHECK", "跳过相机观察位：%s" % error)
                continue
            self.log.check("调整相机观察位，预测净空 %.1f mm" % clearance)
            self.arm()
            self.value("__import__('dummy_controller').robot_enable(True)")
            arrived = self.move(goal, OBSERVATION_MOTION_SPEED_DEG_S, "相机观察位")
            self.lock()
            self.phase = "观察位目标锁定"
            # _collect requires six fresh, stable frames after the arm stops.
            target, snapshot = self._collect_at_observation(color, arrived)
            if target is not None:
                return target
            if _partial_candidate(snapshot) is not None:
                pending = _rank_reveal_poses(pending, snapshot, arrived, color, profile)
                self.log.vision("目标轮廓不完整，继续调整相机视角")
        return None

    def _plan_servo_approach(self, fit, current, profile, board, obstacles):
        """斜向接近伺服的规划与全部检查；任何一项不过就拒绝（不退回开环，避免操作者以为用了伺服）。"""
        from tools.servo import approach_servo as ap

        reference_path = self.servo_reference_path or ap.REFERENCE_PATH
        reference = ap.load_reference(reference_path)
        bias = ap.load_reference_bias(reference_path)
        if not fit["footprint_inside_board"]:
            raise GraspPreflightError("视觉伺服只处理标定纸面内的方块")
        xy = np.asarray(fit["board_top_center_mm"][:2], float)
        yaw = (float(fit.get("cube_yaw_deg", 0.0)) + 45.0) % 90.0 - 45.0
        if abs(yaw) > SERVO_MAX_YAW_DEG:
            raise GraspPreflightError("方块偏航 %.1f°，接近 45° 时分不清哪一面朝前；请摆正到 ±%.0f° 内" %
                                      (yaw, SERVO_MAX_YAW_DEG))
        steps, start, problems = ap.choose_checked_path(xy, yaw, current, profile, SERVO_MAX_MM, board=board,
                                                        obstacles=obstacles, start=current)
        if steps is None:
            raise GraspPreflightError("找不到全程看得见方块的斜向接近路径（纸面边角或靠底座一侧）")
        if problems:
            raise GraspPreflightError("斜向接近检查未通过：" + "；".join(problems[:3]))
        final = steps[-1]
        if abs(final.get("finger_residual_yaw_deg", 0.0)) > SERVO_FINGER_RESIDUAL_DEG:
            raise GraspPreflightError("J6 在 ±%.0f° 内对不齐方块的面（残余偏航 %.1f°）" % (
                ap.MAX_FINGER_ROLL_DEG, final["finger_residual_yaw_deg"]))
        params = ap.servo_params(steps, reference_feature=reference, reference_bias=bias, max_mm=SERVO_MAX_MM,
                                 dwell_ms=SERVO_DWELL_MS)
        params["arm_s"] = int(len(steps) * 8 + params["final_iters"] * 3 + 60)
        grasp_height = final["height_mm"]
        self.log.success("CHECK", "斜向接近：%d 点，起点后撤 %d mm、离纸 %d mm，夹取高度 %.0f mm，J6 对齐 %.1f°；"
                         "可见性与目标方块（含 ±%.0f mm 修正）检查通过" %
                         (len(steps), start[0], start[1], grasp_height, final.get("finger_j6_deg", 0.0),
                          SERVO_MAX_MM))
        return {"steps": steps, "params": params,
                "summary": {"points": len(steps), "start_back_height_mm": list(start), "yaw_deg": yaw,
                            "grasp_height_mm": grasp_height, "finger_j6_deg": final.get("finger_j6_deg"),
                            "finger_residual_yaw_deg": final.get("finger_residual_yaw_deg"),
                            "finger_axis_tilt_deg": final.get("finger_axis_tilt_deg"),
                            "reference_feature": reference.tolist(),
                            "reference_bias_px": None if bias is None else bias.tolist(),
                            "target_feature": params["feature"][-1], "max_mm": SERVO_MAX_MM}}

    def on_track_event(self, event, text):
        """模式 A 跟踪对准每帧一次（工作台在这里接实时显示）；默认什么都不做。"""

    def _track_event(self, event):
        from tools.servo import track_servo as ts

        self.servo_events.append(event)
        text = ts.describe_event(event)
        tag = (event.get("s"), event.get("why"))
        if tag != self._servo_last_tag and event.get("why") not in ("follow", "final", "hold", "closing", "miss"):
            self.log.vision("跟踪 %s" % text, level="NOTE")
        self._servo_last_tag = tag
        self.on_track_event(event, text)

    def track_acquire(self, color, profile):
        """模式 A 跟踪对准（servo_modes 文件头）：主观察位起板端跟踪，方块在动时远处跟随，静止满稳定时间后在对准位
        收敛；再在对准位用原有六帧定位锁定方块，交给原链路。没收敛 → 回主观察位并停止；收敛后锁不住 → 重新跟踪。
        跟踪中被停止（取消任务 / Ctrl-C）：板端减速停在原地，任务按取消结束，不再自动移动。"""
        from tools.servo import servo_modes as sm
        from tools.servo import track_servo as ts

        settings = self.track_settings or sm.TrackSettings(color=color)
        problems = settings.problems(sm.MODE_GRASP)
        if problems:
            raise GraspPreflightError("跟踪对准参数不合格：" + "；".join(problems))
        board = np.asarray(json.loads(BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
        start = np.asarray(BOARD_OBSERVATION_POSES[0], float)
        self.phase = "移到主观察位（跟踪起点）"
        current = sm.move_to_start(self, self.port, start, profile, board)
        p, _, problems = ts.session_params(self, current.tolist(), color, board=board, profile=profile,
                                           speed=settings.max_speed_deg_s, emit=self.log.debug,
                                           **settings.board_overrides(sm.MODE_GRASP, via_lock=True))
        if problems:
            raise GraspPreflightError("跟踪对准前检查未通过，未动臂：" + "；".join(problems))
        if not self.camera_lend_supported():
            self.stop_vision()       # 板上 vision_main 不支持借用：跟踪自己开相机
        self.phase = "跟踪对准（等方块静止）"
        self.log.vision("跟踪对准：方块在动时在 %.0f mm 外跟随，静止 %.1f s 后收到 %.0f mm 对准（最长等 %.0f s）" % (
            sm.LOCK_TRACK_FAR_MM, settings.stable_s, sm.LOCK_TRACK_LOCK_MM, settings.duration_s), level="NOTE")
        self.lock()                  # 板端闭环自己申请 / 锁回运动授权
        self.mark("track_start")
        self.servo_events, self._servo_last_tag = [], None
        self.motion_may_be_active = True
        try:
            res = ts.run_board_tracking(self.port, p, color, settings.max_speed_deg_s, on_event=self._track_event,
                                        emit=self.log.debug)
        finally:
            self.motion_may_be_active = False
        self.mark("track_done")
        summary = {k: res.get(k) for k in ("status", "why", "why_value", "hz", "centered_ms", "locked_ms",
                                           "elapsed_ms", "final_err_px", "final_err_mm", "limits", "misses",
                                           "max_lead_deg", "q_end", "stream")}
        summary["events"] = list(self.servo_events)
        self.track_attempts.append(summary)
        self.outcome["track_attempts"] = self.track_attempts
        if res.get("status") == "stopped":
            raise KeyboardInterrupt("跟踪对准被停止，臂停在原地")
        if res.get("status") != "centered":
            reason = ts.describe_event({"why": res.get("why"), "v": res.get("why_value")})
            ts.return_to_start(self, self.port, p, start, profile, board)
            raise GraspPreflightError("跟踪对准未完成（%s）；已回主观察位，未闭合夹爪" % reason)
        here = _stable_joints(self.port)
        self.log.success("VISION", "跟踪对准完成：锁定后 %.1f s 收敛，误差 %s px" % (
            ((res.get("centered_ms") or 0) - (res.get("locked_ms") or 0)) / 1000.0, res.get("final_err_px")))
        self.start_vision(color)     # 释放跟踪保持的相机与界面，回到普通视觉做六帧定位
        self.phase = "对准位目标锁定"
        target, _ = self._collect_at_observation(color, here)
        if target is None:
            raise ServoReacquire("跟踪对准后在对准位没能锁定完整方块", "track_lock_failed")
        return target

    def _grip_center_board(self, joints, board):
        tcp = np.asarray(forward_kinematics(list(joints))["T_base_tcp"], float) @ [0, 0, 125, 1]
        return (np.linalg.inv(board) @ tcp)[:3]

    def _direct_path_check(self, start, end, profile, board, label):
        """带物移动：整臂扫掠 + 夹爪中心不低于两端较低者 2 mm 以上（方块挂在两指之间，不能先下探再上来）。"""
        _validate_swept_path(start, end, profile, board, label)
        floor = min(-self._grip_center_board(start, board)[2], -self._grip_center_board(end, board)[2]) - 2.0
        for q in np.linspace(np.asarray(start, float), np.asarray(end, float), 101):
            if -self._grip_center_board(q, board)[2] < floor:
                raise GraspPreflightError("%s：路径中夹爪中心低于两端" % label)

    def _direct_source_check(self, color, source_xy, joints):
        """主观察位看原位：六帧锁定到同色完整方块且离原位 ≤ DIRECT_SOURCE_RADIUS_MM → 没夹走。"""
        target = _collect(self.port, color, EMPTY_OBSERVATION_TIMEOUT_MS)
        if target is None:
            return {"state": "absent", "reason": "主观察位没有锁定到同色完整方块"}
        fit = fit_cube(target, np.asarray(joints, float), allow_adjacent_tabletop=True)
        xy = np.asarray(fit["board_top_center_mm"][:2], float)
        distance = float(np.linalg.norm(xy - np.asarray(source_xy, float)))
        if distance <= DIRECT_SOURCE_RADIUS_MM:
            return {"state": "present", "reason": "原位仍有同色方块（离原位 %.1f mm）" % distance,
                    "board_xy_mm": xy.tolist()}
        return {"state": "absent", "reason": "看到的同色方块离原位 %.0f mm（夹爪里的或别处的）" % distance,
                "board_xy_mm": xy.tolist()}

    def _direct_held_check(self, color, box0):
        """抬升后就地看夹爪里的方块（跟踪保持着的相机）：held / unknown（判不清 → 调用方退回原位复查）。"""
        from tools.servo import track_servo as ts

        if box0 is None:
            return {"state": "unknown", "reason": "跟踪没有留下收敛时的方块框"}
        self.mark("held_check_start")
        try:
            boxes = ts._board_call(self.port, "_tk_held(%r, %d)" % (color, DIRECT_HELD_FRAMES), timeout_s=30)
        except Exception as error:
            return {"state": "unknown", "reason": "板端取帧失败：%s" % error}
        finally:
            self.mark("held_check_done")
        if boxes is None:
            return {"state": "unknown", "reason": "跟踪相机已释放"}
        frames = list(boxes)[DIRECT_HELD_SKIP:]
        matched = sum(1 for box in frames if held_box_matches(box0, box))
        state = "held" if matched >= DIRECT_HELD_MIN_MATCH else "unknown"
        return {"state": state, "matched": matched, "frames": len(frames), "converged_box": list(box0),
                "boxes": frames, "reason": "%d/%d 帧与收敛时的框相符" % (matched, len(frames))}

    def direct_grasp(self, color, profile, place_joints_deg):
        """模式 A（10-24 用户设想，servo_modes 文件头）：主观察位起板端跟踪一路收到留距 0（方块在张开的两指之间）→
        原地闭合 → 垂直抬升 → 主观察位复查原位 → 搬运 → 松爪 → 回 resting。不经观察位锁定、规划和逐点接近。
        跟踪的安全检查在板端每步下发前做（关节限位、离桌包络、夹爪中心离纸 ≥ 15 mm、底座）；之后每段移动照常校验。
        没收到夹取位：回主观察位、不闭合；收敛位高度不像夹取位：不闭合；操作者停止：停在原地。"""
        from tools.servo import servo_modes as sm
        from tools.servo import track_servo as ts

        settings = self.track_settings or sm.TrackSettings(color=color)
        problems = settings.problems(sm.MODE_GRASP)
        if problems:
            raise GraspPreflightError("视觉伺服抓取参数不合格：" + "；".join(problems))
        board = np.asarray(json.loads(BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
        start = np.asarray(BOARD_OBSERVATION_POSES[0], float)
        result = {"approach": "direct_servo"}
        self.start_vision(color, check_files=False)       # 跟踪借用运行中的相机；板端文件留到复查前核对
        profile_name = self.value("__import__('dummy_controller').get_controller().protocol.profile")
        if profile_name != "stream":
            raise GraspPreflightError("主控固件没有流式接口（协议档案 %s），视觉伺服抓取需要流式固件" % profile_name)
        lend = self.camera_lend_supported()     # 查一次缓存：放在展开前，到位后少一次串口往返
        self.log.stage("PLAN")
        self.phase = "展开到跟踪起点"
        # 跟踪参数按起点算（与展开后的实测差 ≤ 0.3°），在展开途中后台算好，展开一到位就开始跟踪
        import threading

        prepared = {}

        def prepare():
            try:
                prepared["out"] = ts.session_params(
                    None, start.tolist(), color, board=board, profile=profile, speed=settings.max_speed_deg_s,
                    emit=self.log.debug, width_depth=True, check_protocol=False,
                    **settings.board_overrides(sm.MODE_GRASP))
            except BaseException as error:          # 在主线程里重新抛
                prepared["error"] = error

        worker = threading.Thread(target=prepare, name="servo-params", daemon=True)
        worker.start()
        # 到位判定本身已连续 3 次确认（settle=False 不再另读三次）：跟踪按起点算参数，板端从实测关节起步
        sm.move_to_start(self, self.port, start, profile, board, label="展开到跟踪起点（主观察位）",
                         speed=TRANSIT_MOTION_SPEED_DEG_S, settle=False)
        worker.join()
        if "error" in prepared:
            raise prepared["error"]
        self.log.stage("CHECK")
        p, _, problems = prepared["out"]
        if problems:
            raise GraspPreflightError("跟踪前检查未通过，未动臂：" + "；".join(problems))
        if not lend:
            self.stop_vision()
        self.log.stage("APPROACH")
        self.phase = "视觉伺服收到夹取位"
        self.log.vision("视觉伺服抓取：方块在动时在 %.0f mm 外跟随，静止 %.1f s 后以 %.0f mm/s 收到夹取位（最长 %.0f s）" % (
            sm.GRASP_TRACK_FAR_MM, settings.stable_s, sm.GRASP_DIRECT_OVERRIDES["close_speed_mm_s"],
            settings.duration_s), level="NOTE")
        self.lock()                  # 板端闭环自己申请 / 锁回运动授权
        self.mark("track_start")
        self.servo_events, self._servo_last_tag = [], None
        self.motion_may_be_active = True
        res = {"status": "error"}
        try:
            res = ts.run_board_tracking(self.port, p, color, settings.max_speed_deg_s, on_event=self._track_event,
                                        emit=self.log.debug)
        except GraspPreflightError as error:
            # 主控保护停机 / 板端异常：照样把逐帧事件记下来再抛（10-24 实机一次停机没留下记录）
            res = {"status": "halted", "why": "halted", "why_value": str(error)}
            raise
        finally:
            self.motion_may_be_active = False
            self.mark("track_done")
            summary = {k: res.get(k) for k in ("status", "why", "why_value", "hz", "centered_ms", "locked_ms",
                                               "elapsed_ms", "final_err_px", "final_err_mm", "limits", "misses",
                                               "max_lead_deg", "q_end", "stream", "init_ms", "vgov_max")}
            summary["events"] = list(self.servo_events)
            self.track_attempts.append(summary)
            self.outcome["track_attempts"] = self.track_attempts
            result["track"] = {k: v for k, v in summary.items() if k != "events"}
        if res.get("status") == "stopped":
            raise KeyboardInterrupt("视觉伺服抓取被停止，臂停在原地")
        if res.get("status") != "centered":
            reason = ts.describe_event({"why": res.get("why"), "v": res.get("why_value")})
            ts.return_to_start(self, self.port, p, start, profile, board)
            raise GraspPreflightError("视觉伺服没有收到夹取位（%s）；已回主观察位，未闭合夹爪" % reason)
        self.log.stage("DESCEND")
        here = _stable_joints(self.port)
        grip = self._grip_center_board(here, board)
        height = -float(grip[2])
        result.update(grasp_joints_deg=here.tolist(), grasp_center_board_mm=[round(float(v), 2) for v in grip])
        lo, hi = DIRECT_GRASP_HEIGHT_MM
        if not lo <= height <= hi:
            ts.return_to_start(self, self.port, p, start, profile, board)
            raise GraspPreflightError("收敛位夹爪中心离纸 %.1f mm，不在 %.0f～%.0f mm（不像夹取位），未闭合；已回主观察位" % (
                height, lo, hi))
        if abs(float(here[5]) - float(start[5])) > DIRECT_J6_TOLERANCE_DEG:
            ts.return_to_start(self, self.port, p, start, profile, board)
            raise GraspPreflightError("收敛时 J6 被甩开 %.1f°（> %.0f°），手指与方块面不对齐，未闭合；已回主观察位" % (
                float(here[5]) - float(start[5]), DIRECT_J6_TOLERANCE_DEG))
        if self.place_at_source:
            # 放回原位：放置角按夹取时夹爪中心的纸面位置算（闭合前算好，算不出就不夹）
            place_joints_deg = place_joints_for_board_xy(grip[:2], corrected=False)
            problems = place_joint_problems(place_joints_deg)
            if problems:
                ts.return_to_start(self, self.port, p, start, profile, board)
                raise GraspPreflightError("放回原位的放置角超限：%s；未闭合，已回主观察位" % "；".join(problems))
            result["place_at_source_board_xy_mm"] = [round(float(v), 1) for v in grip[:2]]
        self.log.success("MOTION", "视觉伺服到夹取位：锁定后 %.1f s 收敛，夹爪中心纸面 (%.1f, %.1f)、离纸 %.1f mm" % (
            ((res.get("centered_ms") or 0) - (res.get("locked_ms") or 0)) / 1000.0, grip[0], grip[1], height),
            essential=True)
        self.arm()
        self.log.stage("CLOSE")
        self.log.gripper("闭合指令待发送", essential=True)
        self.mark("gripper_close_start")
        closed = self.value("__import__('local_gripper').set_pulse_us(%d)" % GRASP_PULSE_US)
        if closed.get("last_cli_pulse_us") != GRASP_PULSE_US or not closed.get("pwm_active"):
            raise GraspPreflightError("夹爪 %d us 保持未确认" % GRASP_PULSE_US)
        self.mark("gripper_close_commanded")
        time.sleep(GRIP_CLOSE_SETTLE_S)
        self.mark("gripper_close_settled")
        self.log.stage("LIFT")
        lift = np.asarray(solve_position_ik((board @ [grip[0], grip[1], -DIRECT_LIFT_TCP_MM, 1])[:3], here,
                                            [0, 0, 125], wrist_deg=here[3:])["joints_deg"], float)
        _lift_check(here, lift, profile, board)
        self.move(lift, DIRECT_LIFT_SPEED_DEG_S, "伺服抓取后垂直抬升")
        self.log.stage("VERIFY_GRASP")
        # 先就地看夹爪里有没有方块；看到 → 从抬升位直接搬运。判不清 → 原来的回主观察位看原位
        box0 = next((e["box"] for e in reversed(self.servo_events) if e.get("box")), None)
        held = self._direct_held_check(color, box0)
        result["held_check"] = held
        self.outcome["held_check"] = held
        carry_from = lift
        if held["state"] == "held":
            source = {"state": "absent", "method": "in_gripper",
                      "reason": "抬升后夹爪里仍是收敛时的方块（%s）" % held["reason"]}
        else:
            self.log.vision("抬升后没能确认夹爪里的方块（%s），回主观察位看原位" % held["reason"], level="NOTE")
            self._direct_path_check(lift, start, profile, board, "抬升后回主观察位复查")
            self.move(start, OBSERVATION_MOTION_SPEED_DEG_S, "抬升后回主观察位复查", max_joint_delta_deg=110.0,
                      max_j2_delta_deg=140.0, max_j3_delta_deg=140.0)
            self.start_vision(color)     # 释放跟踪保持的相机与界面，回到普通视觉
            source = dict(self._direct_source_check(color, grip[:2], _stable_joints(self.port)), method="source")
            carry_from = start
        result["grasp_verification"] = source
        self.outcome["grasp_verification"] = source
        if source["state"] == "present":
            result["grasp_verdict"] = "failed"
            self.log.error("VISION", "抓取失败：%s；停止搬运" % source["reason"])
            self.lock()
            result["final_joints_deg"] = _stable_joints(self.port).tolist()
            self.robot_state = "STATIONARY"
            result["result"] = "grasp_failed_source_still_occupied"
            return result
        result["grasp_verdict"] = "likely_success"
        self.log.vision("原位置已空（%s）；夹爪无力反馈，抓取暂判为可能成功" % source["reason"])
        if place_joints_deg is None:
            self.lock()
            result["final_joints_deg"] = _stable_joints(self.port).tolist()
            self.robot_state = "STATIONARY"
            result["result"] = "motion_complete_source_clear_unverified_hold"
            return result
        place = np.asarray(place_joints_deg, float)
        self.log.stage("CARRY")
        try:
            self._direct_path_check(carry_from, place, profile, board, "带物搬运到放置位")
        except GraspPreflightError:
            if carry_from is start:
                raise
            # 抬升位直达放置位的扫掠不过：经主观察位（原来的路线，两段都校验）
            self._direct_path_check(carry_from, start, profile, board, "带物经主观察位")
            self._direct_path_check(start, place, profile, board, "带物搬运到放置位")
            self.move(start, CARRY_MOTION_SPEED_DEG_S, "带物经主观察位", max_joint_delta_deg=110.0,
                      max_j2_delta_deg=140.0, max_j3_delta_deg=140.0)
        self.move(place, CARRY_MOTION_SPEED_DEG_S, "带物搬运到 MoveJ 放置位", max_joint_delta_deg=110.0,
                  max_j2_delta_deg=140.0, max_j3_delta_deg=140.0)
        self.log.stage("RELEASE")
        self.mark("gripper_open_start")
        released = self.value("__import__('local_gripper').set_pulse_us(2000)")
        if released.get("last_cli_pulse_us") != 2000 or not released.get("pwm_active"):
            raise GraspPreflightError("夹爪 2000 us 松爪未确认")
        time.sleep(GRIP_OPEN_SETTLE_S)
        self.mark("gripper_open_settled")
        self.log.stage("RETURN")
        try:
            _validate_swept_path(place, RESTING_JOINTS_DEG, profile, board, "松爪后返回 resting")
            route = [RESTING_JOINTS_DEG]
        except GraspPreflightError:
            _validate_swept_path(place, start, profile, board, "松爪后经主观察位返回 resting")
            _validate_swept_path(start, RESTING_JOINTS_DEG, profile, board, "主观察位返回 resting")
            route = [start, RESTING_JOINTS_DEG]
        for waypoint in route:
            self.move(waypoint, TRANSIT_MOTION_SPEED_DEG_S, "松爪后返回 resting", max_joint_delta_deg=110.0,
                      max_j2_delta_deg=140.0, max_j3_delta_deg=140.0)
        if np.max(np.abs(_stable_joints(self.port) - RESTING_JOINTS_DEG)) > .5:
            raise GraspPreflightError("返回 resting 后关节反馈未到位")
        self.log.stage("VISION_STOP")
        self.stop_vision()
        self.lock()
        result["final_joints_deg"] = _stable_joints(self.port).tolist()
        self.robot_state = "RESTING"
        result["release_verdict"] = "unknown"
        result["result"] = "placed_released_vision_stopped_resting"
        return result

    def on_servo_event(self, event, text):
        """板端闭环每帧一次（工作台在这里接实时显示）；默认什么都不做。"""

    def _servo_event(self, event):
        from tools.servo import approach_servo as ap

        self.servo_events.append(event)
        text = ap.describe_event(event)
        tag = (event.get("s"), event.get("why"))
        if tag != self._servo_last_tag and event.get("why") not in ("adv", "align", "final", "track", "retreat"):
            self.log.vision("伺服 %s" % text, level="NOTE")
        self._servo_last_tag = tag
        self.on_servo_event(event, text)

    def _servo_approach(self, color, servo_plan, result):
        """到接近起点 → 板端逐帧闭环（状态机见 approach_servo.ALIGN）到夹取位（不退回）。

        收敛：核对关节在末点后返回实测关节，由 workflow 在新鲜度门限内闭合。
        replan/lost/unstable/timeout/not_converged：板端原路退回起点 → 回定位观察位 → 抛 ServoReacquire，
        由 run() 从目标检测整轮重来（悬停、抬升、复查、放置规划都依赖方块位置，不能沿用旧值）。
        error：板端异常，停在原地。任何情况下都不闭合夹爪。"""
        from tools.servo import approach_servo as ap

        params = servo_plan["params"]
        self.move(servo_plan["steps"][0]["q"], OBSERVATION_MOTION_SPEED_DEG_S, "移到斜向接近起点",
                  max_joint_delta_deg=110.0, max_j2_delta_deg=140.0, max_j3_delta_deg=140.0)
        self.log.stage("DESCEND")
        self.lock()                  # 板端闭环自己申请/锁回运动授权
        if self.camera_lend_supported():
            # 无缝衔接：普通视觉不停，板端伺服在帧边界借用同一个相机与屏幕，结束后归还
            self.log.vision("相机直接交给视觉伺服（不停视觉、不关屏幕）", level="NOTE")
        else:
            self.stop_vision()       # 板上 vision_main 不支持借用：伺服自己开相机
        self.phase = "斜向接近视觉闭环"
        self.mark("servo_start")
        self.servo_events, self._servo_last_tag = [], None
        self.motion_may_be_active = True
        execution = self._servo_execution()
        if execution == "stream":
            from tools.servo import stream_approach as sa
            from tools.servo import track_servo as ts

            stream = sa.stream_params(params, SERVO_STREAM_SPEED_DEG_S)
            res = ts.call_packed(self.port, "_aps_run", stream, color, SERVO_STREAM_SPEED_DEG_S,
                                 timeout_s=stream["arm_s"] + 30, on_event=self._servo_event)
        else:
            res = ap._board_call(self.port, "_ap_run(%r, %r, %r, False)" % (params, color, SERVO_SPEED_DEG_S),
                                 timeout_s=params["arm_s"] + 30, on_event=self._servo_event)
        self._servo_done_at = time.monotonic()
        self.motion_may_be_active = False
        self.mark("servo_done")
        if res.get("status") == "stopped":
            raise KeyboardInterrupt("视觉伺服被停止，臂停在原地")
        n = len(params["q"])
        if res.get("status") == "error" and isinstance(res.get("partial"), dict):
            res = dict(res["partial"], status="error", error=res.get("error"))
        status = res.get("status")
        summary = {k: res.get(k) for k in ("status", "why", "why_value", "offset_mm", "target_offset_mm",
                                           "final_err_px", "saturated", "last_step", "last_box", "state",
                                           "elapsed_ms", "last_seen_ms", "since_final_ms", "error",
                                           "rolled_j6", "roll_err_px", "path_s", "hz", "iters", "stream")}
        summary["execution"] = execution
        summary["reason"] = ap.describe_event({"s": res.get("state"), "why": res.get("why"),
                                               "v": res.get("why_value")}) if res.get("why") else None
        # 失败时也完整保留逐点日志与逐帧事件：10-18 失败记录只剩摘要，无法复盘方块何时被挪动
        summary["log"] = res.get("log")
        summary["events"] = list(self.servo_events)
        result["servo"] = summary
        self.servo_attempts.append(summary)
        self.outcome["servo"] = summary
        self.outcome["servo_attempts"] = self.servo_attempts
        if status == "converged" and res.get("last_step") == n - 1:
            commanded = (np.asarray(params["q"][-1], float) +
                         np.asarray(params["jq"][-1], float) @ np.asarray(res["offset_mm"], float))
            here = _stable_joints(self.port)
            if np.max(np.abs(here[:5] - commanded[:5])) > .5:
                raise GraspPreflightError("视觉伺服收敛后关节不在末点，未闭合夹爪")
            self._servo_since_final_s = float(res.get("since_final_ms") or 0) / 1000.0
            self.log.success("MOTION", "视觉伺服在夹取位收敛：修正 [%.2f, %.2f] mm，末点误差 %.2f px" % (
                res["offset_mm"][0], res["offset_mm"][1], res["final_err_px"]), essential=True)
            self.arm()
            return here
        if status == "error" or res.get("last_step") is None:
            raise GraspPreflightError("视觉伺服板端异常（%s）；停在原地等待人工处理，未闭合夹爪" % res.get("error"))
        message = "视觉伺服未在夹取位收敛（%s，第 %s/%d 点）" % (summary["reason"] or status, res.get("last_step"), n - 1)
        self._servo_retreat(servo_plan, res["offset_mm"], res["last_step"], message,
                            status in ap.REACQUIRE_STATUSES, summary)

    def _servo_execution(self):
        """斜向接近的执行方式：默认流式；主控不是流式固件（协议档案不是 stream）时退回逐点。查一次缓存。"""
        if getattr(self, "_servo_exec", None) is None:
            mode = SERVO_EXECUTION
            if mode == "stream":
                try:
                    profile = self.value("__import__('dummy_controller').get_controller().protocol.profile")
                except Exception:
                    profile = None
                if profile != "stream":
                    self.log.warning("MOTION", "主控没有流式接口（协议档案 %s）：斜向接近改为逐点执行" % profile)
                    mode = "segmented"
            self._servo_exec = mode
        return self._servo_exec

    def _servo_retreat(self, servo_plan, offset_mm, last_step, message, reacquire, summary):
        """板端沿伺服路径原路退回起点；reacquire 时再回定位观察位并抛 ServoReacquire，否则抛普通停止。"""
        from tools.servo import approach_servo as ap

        params = servo_plan["params"]
        back = ap._board_call(self.port, "_ap_back(%r, %r, %d, %r)" % (
            params, list(offset_mm), int(last_step), SERVO_SPEED_DEG_S), timeout_s=params["arm_s"] + 30,
            on_event=self._servo_event)
        summary["retreat"] = back
        if not back.get("retreated"):
            raise GraspPreflightError("%s；原路退回失败（%s），停在原地，未闭合夹爪" % (message, back.get("error")))
        start = np.asarray(servo_plan["steps"][0]["q"], float)
        here = _stable_joints(self.port)
        if np.max(np.abs(here[:5] - start[:5])) > 3.0:
            raise GraspPreflightError("%s；退回后不在接近起点（%s），停在原地，未闭合夹爪" %
                                      (message, np.round(here, 2).tolist()))
        message += "；已原路退回接近起点，未闭合夹爪"
        if not reacquire or servo_plan.get("return_joints") is None:
            raise GraspPreflightError(message)
        observation = np.asarray(servo_plan["return_joints"], float)
        board, profile = servo_plan["board"], servo_plan["profile"]
        _validate_swept_path(here, observation, profile, board, "伺服退回后回定位观察位")
        _validate_obstacle_path(here, observation, profile, board, servo_plan.get("obstacles") or {},
                                "伺服退回后回定位观察位")
        self.hud(servo_hud.phase_expression(servo_hud.RECOVERY, "Returning to observation pose to relocate target",
                                            "amber"))
        self.arm()
        try:
            self.move(observation, OBSERVATION_MOTION_SPEED_DEG_S, "伺服退回后回定位观察位",
                      max_joint_delta_deg=110.0, max_j2_delta_deg=140.0, max_j3_delta_deg=140.0)
        finally:
            self.lock()
        summary["returned_to_observation"] = True
        raise ServoReacquire(message + "；已回定位观察位，方块位置作废、需重新检测", summary.get("status"))

    def _servo_close_gate(self, servo_plan, offset_mm):
        """闭合前最后一道：板端最后一帧收敛距今不超过 SERVO_CLOSE_FRESH_S；超过就原路退回、重新定位，不闭合。"""
        age = None if self._servo_done_at is None else (
            time.monotonic() - self._servo_done_at + getattr(self, "_servo_since_final_s", 0.0))
        self.outcome["servo_close_age_s"] = None if age is None else round(age, 2)
        if age is not None and age <= SERVO_CLOSE_FRESH_S:
            return
        summary = self.servo_attempts[-1] if self.servo_attempts else {}
        message = ("视觉伺服收敛已过去 %.1f s（上限 %.1f s），方块位置可能已变" % (age, SERVO_CLOSE_FRESH_S)
                   if age is not None else "没有视觉伺服收敛记录")
        summary["status"] = "stale"
        self.lock()                  # 板端退回自己申请运动授权
        self._servo_retreat(servo_plan, offset_mm, len(servo_plan["params"]["q"]) - 1, message, True, summary)

    def _servo_lift(self, color, grasp_joints, plan, targets, profile, board, obstacles):
        """伺服夹取位与开环夹取位沿夹紧方向差约 5 mm：先在伺服位正上方抬到悬停高度，再平移回规划的悬停位。"""
        tcp = np.asarray(forward_kinematics(grasp_joints)["T_base_tcp"], float) @ [0, 0, 125, 1]
        tcp_board = np.linalg.inv(board) @ tcp
        hover_z = float(targets["command_board_mm"]["pregrasp"][2])
        # 保持夹取时的腕部（J6 对齐角）：方块离纸之前不转手指；到悬停位再随规划转回
        lift = np.asarray(solve_position_ik((board @ [tcp_board[0], tcp_board[1], hover_z, 1])[:3],
                                            grasp_joints, [0, 0, 125], wrist_deg=grasp_joints[3:])["joints_deg"],
                          float)
        _lift_check(grasp_joints, lift, profile, board)
        lift_mm = hover_z - float(tcp_board[2])
        self.hud(servo_hud.phase_expression(servo_hud.LIFTING, "Vertical lift %.0f mm with target" % -lift_mm,
                                            "accent"))
        self.move(lift, GRASP_MOTION_SPEED_DEG_S, "伺服抓取后垂直抬升")
        hover = np.asarray(plan["pregrasp"]["joints_deg"], float)
        _validate_swept_path(lift, hover, profile, board, "抬升后回悬停位")
        _validate_obstacle_path(lift, hover, profile, board, obstacles, "抬升后回悬停位")
        self.hud(servo_hud.phase_expression(servo_hud.RETURN_HOVER, "Moving to planned hover, then verifying grasp",
                                            "accent"))
        self.move(hover, GRASP_MOTION_SPEED_DEG_S, "抬升后回悬停位")
        self.start_vision(color)     # 后续抓取复查要用视觉（开视觉前释放伺服界面，LCD 回到普通视觉）
        self.vision_stopped = False

    def workflow(self, color, execute, profile, place_joints_deg=None):
        self._board_files_checked = False
        self.log.stage("DETECT")
        if self.value("__import__('dummy_controller').get_controller().state") != "READY":
            raise GraspPreflightError("Dummy 未就绪")
        flags = self.value("[x for x in __import__('os').listdir('/sdcard') if x in "
                           "('offline_motion_test.running','offline_motion_test.enable')]")
        if flags:
            raise GraspPreflightError("脱机动作标志存在，禁止并发使用")
        _stable_joints(self.port)
        if execute:
            grip = self.value("__import__('local_gripper').status()")
            if grip.get("last_cli_pulse_us") != 2000 or not grip.get("pwm_active"):
                self.open_gripper_at_start(grip)
        if execute and self.acquire_mode == "servo":
            return self.direct_grasp(color, profile, place_joints_deg)
        self.start_vision(color)
        self.phase = "相机搜索目标"
        if execute and self.acquire_mode == "track":
            target = self.track_acquire(color, profile)
        else:
            target = self.find_target(color, execute, profile)
        if target is None:
            if execute:
                raise GraspPreflightError("搜索全部可用观察位后未找到完整稳定的 %s 物块" % color)
            raise GraspPreflightError("当前相机位未找到完整稳定的 %s 物块；预览不会移动相机" % color)
        self.mark("target_acquired")
        self.log.stage("PLAN")
        self.last_vision_target = target
        image_joints = np.asarray(target["geometry"]["joints_deg"], float)
        current = _stable_joints(self.port)
        if np.abs(current - image_joints).max() > .3:
            raise GraspPreflightError("目标采集后机械臂已移动")
        fit = fit_cube(target, image_joints, allow_adjacent_tabletop=True)
        board = np.asarray(json.loads(BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
        fit, bias = position_bias.apply(fit, image_joints, board)
        if bias["applied"]:
            self.log.vision("主观察位定位常量补偿 %s mm（纸面 xy）" % bias["correction_board_mm"],
                            level="NOTE")
        geometry = dict(target["geometry"], board_surface_mm=fit["board_top_center_mm"],
                        base_mm=fit["base_top_center_mm"], camera_mm=fit["camera_top_center_mm"],
                        pixel_source=fit["method"])
        target = dict(target, geometry=geometry, cube_fit=fit)
        self.vision_error_px = float(fit["bbox_residual_px"])
        if not fit["footprint_inside_board"]:
            self.log.warning("SAFETY", "物块位于纸面外桌面扩展区：桌面等高为操作者确认，板外抓取未实测")
        _require_outside_board_override(fit, execute, profile)
        self.log.debug("原始像素=(%s,%s) | 相机坐标=%s | Base 坐标=%s" %
                       (target.get("cx"), target.get("cy"),
                        fit.get("camera_top_center_mm"), fit.get("base_top_center_mm")))
        self.log.success("VISION", "%s 已锁定 | XYZ=[%s] mm | 轮廓误差=%.2f px" %
                         (color, ", ".join("%.2f" % x for x in fit["board_top_center_mm"]),
                          fit["bbox_residual_px"]))
        targets, plan = make_plan(target, current)
        self.log.debug("抓取规划目标=%s | IK=%s" % (targets, plan))
        result = {"target": target, "plan": plan, "targets": targets,
                  "position_bias": bias,
                  "execution_evidence": execution_status(),
                  "physical_grasp_verified": False,
                  "physical_place_verified": None,
                  "grasp_verdict": "unknown", "place_verdict": "unknown"}
        if not execute:
            return result
        self.outcome.update(grasp_verdict="unknown", place_verdict="unknown",
                            physical_grasp_verified=False,
                            physical_place_verified=None)
        self.log.stage("CHECK")
        path = validate_collision_path(plan, targets, current, profile)
        board = np.asarray(json.loads(BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
        path["direct_lift_validation"] = _lift_check(
            plan["descent"][-1]["joints_deg"], plan["pregrasp"]["joints_deg"], profile, board)
        path["lift_waypoints"] = [plan["pregrasp"]["joints_deg"]]
        obstacle_notes = []
        obstacles = _scene_obstacles(target, current, allow_adjacent_tabletop=True,
                                     notes=obstacle_notes)
        for note in obstacle_notes:
            self.log.warning("CHECK", note)
        _check_other_blocks(current, plan, profile, board, obstacles)
        result["collision_check"] = path
        servo_plan = None
        if self.approach_mode == "servo":
            servo_plan = self._plan_servo_approach(fit, current, profile, board, obstacles)
            # 伺服没收敛时退回到这里重新定位（与观察位 → 接近起点同一段已校验路径）
            servo_plan.update(return_joints=current.tolist(), board=board, profile=profile, obstacles=obstacles)
            result["servo_plan"] = servo_plan["summary"]
        self.log.debug("路径检查=%s" % path)
        carry_plan = _carry_grasp_plan(plan, servo_plan)
        place_plan = None
        if place_joints_deg is not None:
            self.phase = "MoveJ 放置位与回位路径预检"
            place_plan = make_joint_place_plan(
                place_joints_deg, carry_plan, targets, profile, obstacles)
            result["place_plan"] = place_plan
            if not place_plan["destination_inside_board"]:
                self.log.warning("SAFETY", "放置位位于已标定区域之外",
                                 details=("已校验：机械臂与已知板面的净空",
                                          "未校验：外部接收区域；需现场确认"))
        verification_plan = _outcome_view_plan(
            target, carry_plan, targets, place_plan, profile, obstacles)
        result["outcome_view_plan"] = verification_plan
        if place_plan is not None and verification_plan["source_view"] is not None:
            try:
                check = _validate_direct_carry_from_source_view(
                    verification_plan["source_view"], place_plan,
                    carry_plan, targets, profile, obstacles)
                place_plan["direct_carry_from_source_view"] = {
                    "enabled": True, "validation": check}
            except GraspPreflightError as error:
                # The already validated route through pregrasp remains usable.
                place_plan["direct_carry_from_source_view"] = {
                    "enabled": False, "reason": str(error)}
        self.mark("preflight_done")
        self.phase = "运动前目标复核"
        self.log.stage("VERIFY")
        fresh = self._recheck_target_before_motion(color, target)
        self.last_vision_target = fresh
        fresh_fit = fit_cube(fresh, current, allow_adjacent_tabletop=True)
        # 与首次定位同一口径比较：补偿开启时复核结果也要加同样的修正
        fresh_fit, _ = position_bias.apply(fresh_fit, current, board)
        planning_drift = np.abs(_stable_joints(self.port) - current)
        if np.max(planning_drift[:5]) > .1 or planning_drift[5] > .5:
            raise GraspPreflightError("规划期间机械臂被移动")
        if np.linalg.norm(np.array(fresh_fit["board_top_center_mm"]) - fit["board_top_center_mm"]) > 2:
            message = "接近前目标移动超过 2 mm"
            # 模式 A：方块被挪了就回去重新跟踪对准（有限次），不直接停
            raise ServoReacquire(message, "moved") if self.acquire_mode == "track" else GraspPreflightError(message)
        fresh_obstacles = _scene_obstacles(fresh, current, allow_adjacent_tabletop=True)
        if (set(fresh_obstacles) != set(obstacles) or any(
                np.linalg.norm(fresh_obstacles[key] - obstacles[key]) > 2 for key in obstacles)):
            raise GraspPreflightError("接近前其他物块移动或可见性改变")
        self.log.vision("目标已在运动前复核；靠近后离开画面不会取消已校验路径",
                        level="NOTE")
        self.mark("pre_motion_recheck_done")
        if verification_plan["destination_baseline_view"] is not None:
            baseline_view = verification_plan["destination_baseline_view"]
            if verification_plan.get("destination_method") == "receiver_roi":
                self.arm()
                self.value("__import__('dummy_controller').robot_enable(True)")
                self.move(baseline_view["joints_deg"],
                          OBSERVATION_MOTION_SPEED_DEG_S, "接收盒放前观察位",
                          max_joint_delta_deg=110.0, max_j2_delta_deg=140.0,
                          max_j3_delta_deg=140.0)
                baseline = self._verify_receiver(color, baseline_view)
                self.move(current, OBSERVATION_MOTION_SPEED_DEG_S,
                          "接收盒观察后返回抓取观察位",
                          max_joint_delta_deg=110.0, max_j2_delta_deg=140.0,
                          max_j3_delta_deg=140.0)
                self.lock()
            else:
                baseline = self._verify_region(
                    color, place_plan["predicted_cube_center_board_mm"][:2],
                    baseline_view)
            result["destination_baseline"] = baseline
            self.outcome["destination_baseline"] = baseline
            if baseline["state"] == "present":
                raise GraspPreflightError("放置目标区域已有同色方块，拒绝覆盖放置")
        self.arm()
        self.value("__import__('dummy_controller').robot_enable(True)")
        # This one direct MoveJ has already passed dense swept-volume checks.
        # The old 50° per-command cap interrupted a verified observation-to-
        # pregrasp transition (J2 about -35° to +29°) after one camera move.
        self.log.stage("APPROACH")
        if servo_plan is not None:
            grasp_joints = self._servo_approach(color, servo_plan, result)
        else:
            self.move(plan["pregrasp"]["joints_deg"], TRANSIT_MOTION_SPEED_DEG_S, "接近悬停位",
                      max_joint_delta_deg=110.0, max_j2_delta_deg=140.0,
                      max_j3_delta_deg=140.0)
            self.log.stage("DESCEND")
            self.move(plan["descent"][-1]["joints_deg"], GRASP_MOTION_SPEED_DEG_S, "下降到抓取位")
        self.log.stage("CLOSE")
        if servo_plan is not None:
            self._servo_close_gate(servo_plan, result["servo"]["offset_mm"])
        self.log.gripper("闭合指令待发送", essential=True)
        self.mark("gripper_close_start")
        grip = self.value("__import__('local_gripper').set_pulse_us(%d)" % GRASP_PULSE_US)
        if grip.get("last_cli_pulse_us") != GRASP_PULSE_US or not grip.get("pwm_active"):
            raise GraspPreflightError("夹爪 %d us 保持未确认" % GRASP_PULSE_US)
        self.mark("gripper_close_commanded")
        self.log.success("GRIPPER", "%d μs 闭合指令已确认，未验证物体是否夹持" % GRASP_PULSE_US,
                         essential=True)
        settle_start = time.monotonic()
        if servo_plan is not None:
            # 闭合指令已发出后才更新 LCD（不推迟闭合）；耗时算进稳定等待里，总等待不变
            self.hud(servo_hud.phase_expression(servo_hud.GRASPING, "Gripper closing at %d us, settling %.1f s" % (
                GRASP_PULSE_US, GRIP_CLOSE_SETTLE_S), "mint"))
        time.sleep(max(0.0, GRIP_CLOSE_SETTLE_S - (time.monotonic() - settle_start)))
        self.mark("gripper_close_settled")
        self.log.stage("LIFT")
        if servo_plan is not None:
            self._servo_lift(color, grasp_joints, plan, targets, profile, board, obstacles)
        else:
            self.move(plan["pregrasp"]["joints_deg"], GRASP_MOTION_SPEED_DEG_S, "抓取后抬升")
        source_view = verification_plan["source_view"]
        if source_view is not None:
            self.log.stage("VERIFY_GRASP")
            self.move(source_view["joints_deg"], OBSERVATION_MOTION_SPEED_DEG_S,
                      "抬升后视觉复查位", max_joint_delta_deg=110.0,
                      max_j2_delta_deg=140.0, max_j3_delta_deg=140.0)
            source_check = self._verify_source_with_retry(
                color, fit["board_top_center_mm"][:2], source_view)
            result["grasp_verification_attempts"] = self.outcome[
                "grasp_verification_attempts"]
        else:
            notes = verification_plan["source_unavailable_reasons"]
            source_check = {"state": "unknown", "reason":
                            "无安全且无遮挡的原位复查视角" +
                            ("：" + "；".join(notes[:3]) if notes else "")}
        result["grasp_verification"] = source_check
        self.outcome["grasp_verification"] = source_check
        if source_check["state"] == "present":
            result["grasp_verdict"] = "failed"
            self.outcome["grasp_verdict"] = "failed"
            self.log.error("VISION", "抓取失败：抬升后物块仍在原位置；停止搬运")
            self.lock()
            result["final_joints_deg"] = _stable_joints(self.port).tolist()
            self.robot_state = "STATIONARY"
            result["result"] = "grasp_failed_source_still_occupied"
            return result
        if source_check["state"] == "absent":
            result["grasp_verdict"] = "likely_success"
            self.outcome["grasp_verdict"] = "likely_success"
            self.log.vision("原位置已空；夹爪无力反馈，抓取暂判为可能成功")
        else:
            self.log.warning("VISION", "抓取结果无法判定：%s；停止搬运" %
                             source_check["reason"])
            self.lock()
            result["final_joints_deg"] = _stable_joints(self.port).tolist()
            self.robot_state = "STATIONARY"
            result["result"] = "grasp_unverified_carry_stopped"
            return result
        if (source_view is not None and place_plan is not None and
                not place_plan.get("direct_carry_from_source_view", {}).get("enabled")):
            self.move(plan["pregrasp"]["joints_deg"], OBSERVATION_MOTION_SPEED_DEG_S,
                      "复查后返回搬运起点", max_joint_delta_deg=110.0,
                      max_j2_delta_deg=140.0, max_j3_delta_deg=140.0)
        if place_plan is not None:
            self.log.stage("CARRY")
            self.move(place_plan["release_joints_deg"], CARRY_MOTION_SPEED_DEG_S, "带物搬运到 MoveJ 放置位",
                      max_joint_delta_deg=110.0, max_j2_delta_deg=140.0,
                      max_j3_delta_deg=140.0)
            release_view = verification_plan.get("release_view")
            if release_view is not None and not place_plan["destination_inside_board"]:
                held_before = self._verify_receiver(
                    color, release_view, roi_key="held_cube_roi_xyxy",
                    region_name="夹持区")
            else:
                held_before = {"state": "unknown", "reason": "放置位夹持区不在可复查画面内"}
            result["held_before_release"] = held_before
            self.outcome["held_before_release"] = held_before
            self.phase = "放置松爪"
            self.log.stage("RELEASE")
            self.log.gripper("张开指令待发送", essential=True)
            self.mark("gripper_open_start")
            released = self.value("__import__('local_gripper').set_pulse_us(2000)")
            if released.get("last_cli_pulse_us") != 2000 or not released.get("pwm_active"):
                raise GraspPreflightError("夹爪 2000 us 松爪未确认")
            self.mark("gripper_open_commanded")
            self.log.success("GRIPPER", "2000 μs 张开指令已确认，物体落位未复核",
                             essential=True)
            time.sleep(GRIP_OPEN_SETTLE_S)
            self.mark("gripper_open_settled")
            if release_view is not None and not place_plan["destination_inside_board"]:
                held_after = self._verify_receiver(
                    color, release_view, roi_key="held_cube_roi_xyxy",
                    region_name="夹持区")
            else:
                held_after = {"state": "unknown", "reason": "放置位夹持区不在可复查画面内"}
            result["held_after_release"] = held_after
            self.outcome["held_after_release"] = held_after
            release_check = classify_release_transition(held_before, held_after, color)
            result["release_verification"] = release_check
            self.outcome["release_verification"] = release_check
            if release_check["state"] == "success":
                result["release_verdict"] = "success"
                result["physical_release_verified"] = True
                self.outcome.update(release_verdict="success",
                                    physical_release_verified=True)
                self.log.success("VISION", "松爪后物块已从夹持区消失")
                if source_check["state"] == "absent":
                    result["grasp_verdict"] = "success"
                    result["physical_grasp_verified"] = True
                    self.outcome.update(grasp_verdict="success",
                                        physical_grasp_verified=True)
            else:
                result["release_verdict"] = "unknown"
                self.outcome["release_verdict"] = "unknown"
                self.log.warning("VISION", "无法视觉确认物块已离开夹爪：%s" %
                                 release_check["reason"])
            self.log.stage("RETURN")
            for waypoint in place_plan["return_waypoints_deg"]:
                self.move(waypoint, TRANSIT_MOTION_SPEED_DEG_S, "松爪后返回 resting",
                          max_joint_delta_deg=110.0, max_j2_delta_deg=140.0,
                          max_j3_delta_deg=140.0)
            self.phase = "确认 resting"
            actual = _stable_joints(self.port)
            if np.max(np.abs(actual - RESTING_JOINTS_DEG)) > .5:
                raise GraspPreflightError("返回 resting 后关节反馈未到位")
            destination_view = verification_plan["destination_view"]
            if destination_view is not None:
                self.log.stage("VERIFY_PLACE")
                receiver_roi = verification_plan.get("destination_method") == "receiver_roi"
                self.move(destination_view["joints_deg"],
                          OBSERVATION_MOTION_SPEED_DEG_S, "放置后视觉复查位",
                          max_joint_delta_deg=110.0 if receiver_roi else 50.0,
                          max_j2_delta_deg=140.0 if receiver_roi else None,
                          max_j3_delta_deg=140.0 if receiver_roi else None)
                if receiver_roi:
                    place_check = self._verify_receiver(color, destination_view)
                else:
                    place_check = self._verify_region(
                        color, place_plan["predicted_cube_center_board_mm"][:2],
                        destination_view)
                self.move(RESTING_JOINTS_DEG, OBSERVATION_MOTION_SPEED_DEG_S,
                          "放置复查后返回 resting",
                          max_joint_delta_deg=110.0 if receiver_roi else 50.0,
                          max_j2_delta_deg=140.0 if receiver_roi else None,
                          max_j3_delta_deg=140.0 if receiver_roi else None)
            else:
                notes = verification_plan["destination_unavailable_reasons"]
                place_check = {"state": "unknown",
                               "reason": (notes[0] if notes else
                                          "放置位不在可安全复查的同平面视野内")}
            result["place_verification"] = place_check
            self.outcome["place_verification"] = place_check
            baseline = result.get("destination_baseline", {})
            if place_check["state"] == "absent":
                result["place_verdict"] = "failed"
                result["physical_place_verified"] = False
                self.outcome.update(place_verdict="failed", physical_place_verified=False)
                self.log.error("VISION", "放置失败：目标区域未见物块")
            elif place_check["state"] == "present" and baseline.get("state") == "absent":
                result["place_verdict"] = "success"
                result["physical_place_verified"] = True
                self.outcome.update(place_verdict="success", physical_place_verified=True)
                if source_check["state"] == "absent":
                    result["grasp_verdict"] = "success"
                    result["physical_grasp_verified"] = True
                    self.outcome.update(grasp_verdict="success", physical_grasp_verified=True)
                self.log.success("VISION", "放置成功：原先空的目标区域现有同色物块")
            elif place_check["state"] == "present":
                result["place_verdict"] = "likely_success"
                self.outcome["place_verdict"] = "likely_success"
                self.log.warning("VISION", "放置位看见物块，但缺少放置前空位证据")
            elif result.get("release_verdict") == "success":
                result["place_verdict"] = "released"
                self.outcome["place_verdict"] = "released"
                self.log.vision("视觉确认物块离开夹爪；接收盒内落位未直接复查")
            else:
                self.log.warning("VISION", "放置结果无法判定：%s" % place_check["reason"])
        self.log.stage("VISION_STOP")
        self.stop_vision()
        self.lock()
        result["final_joints_deg"] = _stable_joints(self.port).tolist()
        if place_plan is not None and np.max(np.abs(
                np.asarray(result["final_joints_deg"]) - RESTING_JOINTS_DEG)) <= .5:
            self.robot_state = "RESTING"
        else:
            self.robot_state = "STATIONARY"
        if place_plan is not None:
            result["result"] = {
                "success": "placed_visual_success_resting",
                "failed": "place_target_empty_resting",
                "likely_success": "placed_visual_likely_resting",
                "released": "released_from_gripper_visual_resting",
            }.get(result["place_verdict"], "placed_released_vision_stopped_resting")
        else:
            result["result"] = ("motion_complete_source_clear_unverified_hold"
                                if result["grasp_verdict"] == "likely_success" else
                                "motion_complete_physical_grasp_unverified")
        return result


def resolve_approach(execute, approach=None):
    if approach is None:
        return "servo" if execute else "direct"
    if approach not in ("direct", "servo"):
        raise ValueError("接近方式必须是 direct 或 servo")
    return approach


def run(port_name, color, *, execute=False, operator_override=False,
        place_joints_deg=None,
        port=None, emit=print, output_dir=RUN_DIR, log_mode="NORMAL",
        log_color=False, log_stream=None, approach=None, servo_reference=None,
        acquire="observe", track_settings=None, place_at_source=False):
    """Use an exclusive CLI port, or open without toggling DTR/RTS reset.

    approach：执行模式默认 "servo"（1.1.0 起：斜向接近、一路视觉闭环到夹取位，取代开环）；
    "direct" 为原来的悬停 → 垂直下探开环，只留给脚本/对比试验，界面与 CLI 不再提供。"""
    color = color.strip().upper()
    approach = resolve_approach(execute, approach)
    if color not in COLORS:
        raise ValueError("颜色必须为 RED/BLUE/SKIN/YELLOW/GREEN")
    if operator_override and not execute:
        raise ValueError("操作者放行仅适用于执行模式")
    if operator_override and place_joints_deg is None and not place_at_source:
        raise ValueError("grasp override 必须提供六轴 MoveJ 放置角度")
    if place_at_source and (acquire != "servo" or place_joints_deg is not None):
        raise ValueError("放回原位只用于视觉伺服抓取（模式 A），且不再另给放置角")
    if place_joints_deg is not None and not operator_override:
        raise ValueError("放置 MoveJ 角度目前仅适用于 grasp override")
    if acquire not in ("observe", "track", "servo"):
        raise ValueError("目标锁定方式必须是 observe / track / servo")
    if acquire in ("track", "servo") and not execute:
        raise ValueError("视觉伺服抓取（模式 A）只用于执行模式")
    if execute:
        require_no_board_alignment_hold()
    profile = (require_operator_override_evidence() if operator_override else
               require_execution_evidence() if execute else None)
    owns_port = port is None
    if owns_port:
        import serial
        port = serial.Serial(port=None, baudrate=115200, timeout=.1, write_timeout=2)
        port.dtr, port.rts, port.port = False, False, port_name
        port.open()
    log = TaskLogger(emit, mode=log_mode, color=log_color, stream=log_stream,
                     file_path=Path(output_dir) / "grasp.log",
                     stages=grasp_stages(execute, place_joints_deg is not None),
                     compact=True)
    runner = GraspRunner(port, log)
    runner.approach_mode = approach
    runner.acquire_mode = acquire
    runner.track_settings = track_settings
    runner.place_at_source = bool(place_at_source)
    runner.servo_reference_path = servo_reference
    if execute:
        runner.preferred_observation_pose = recent_stable_observation_pose(
            color, output_dir)
    log.start(color, "抓取" if execute else "预览")
    if operator_override:
        log.warning("SAFETY", "%s 尚未完成全工作空间实测，当前为操作者临时放行" % color,
                    details=("执行期间 Ctrl+C 可中止后续动作",))
    if approach == "servo":
        log.vision("接近方式：视觉伺服斜向接近（一路看着方块闭环到夹取位，收敛才闭合）", level="NOTE")
    run_started = time.monotonic()
    record = {"schema_version": 1, "time_utc": datetime.now(timezone.utc).isoformat(),
              "color": color,
              "mode": "operator_override_unverified" if operator_override else
                      "execute" if execute else "preview",
              "requested_place_joints_deg": (list(place_joints_deg)
                                             if place_joints_deg is not None else None),
              "full_physical_envelope_accepted": False if operator_override else None,
              "approach": approach,
              "acquire": acquire,
              "track_settings": None if track_settings is None else track_settings.to_dict(),
              "status": "started"}
    destination = Path(output_dir) / ("grasp_" + uuid.uuid4().hex + ".json")
    outcome, failure = "aborted", ""
    failed_stage = None
    completed_at_failure = None
    saved_path = None
    try:
        enter_friendly_repl(port)
        reacquired = 0
        while True:
            try:
                record.update(runner.workflow(color, execute, profile, place_joints_deg))
                break
            except ServoReacquire as error:
                # 已原路退回并回到定位观察位、夹爪未动：从目标检测整轮重来（有限次）
                reacquired += 1
                record["servo_reacquired"] = reacquired
                if reacquired > SERVO_REACQUIRE_MAX:
                    raise GraspPreflightError("%s；已重新定位 %d 次仍未收敛，停止（请让方块保持静止后重试）" %
                                              (error, SERVO_REACQUIRE_MAX)) from error
                log.warning("VISION", "%s；重新检测方块（第 %d/%d 次）" % (error, reacquired, SERVO_REACQUIRE_MAX))
        if not execute:
            log.success("SYSTEM", "预览已生成；未发送运动和夹爪命令")
            for reason in record.get("execution_evidence", {}).get("block_reasons", ()):
                log.warning("SAFETY", "执行条件：" + reason)
        if not runner.vision_stopped:
            log.stage("VISION_STOP")
        runner.stop_vision()
        if execute and record.get("result") in (
                "grasp_failed_source_still_occupied", "grasp_unverified_carry_stopped"):
            record["status"] = "stopped_unverified"
            outcome = "aborted"
            failure = "抓取未获视觉确认，搬运已停止"
            failed_stage = "VERIFY_GRASP"
        else:
            record["status"] = "completed"
            outcome = "completed"
        return record
    except BaseException as error:
        outcome = "cancelled" if isinstance(error, KeyboardInterrupt) else "aborted"
        failure = str(error)
        failed_stage = log.current
        completed_at_failure = tuple(log.completed)
        log.debug_exception(error)
        if "关节反馈超限：" in str(error):
            log.joint_limit_error(str(error))
            if isinstance(error, JointSagError):
                record["joint_zero_check_advice"] = zero_check_advice(error.joints_deg)
                log.warning("SAFETY", record["joint_zero_check_advice"])
        else:
            log.error("ACTION", "抓取任务停止：%s" % error)
        log.action("剩余动作已中止", level="WARNING")
        record.update(status="aborted", failed_phase=runner.phase,
                      error="%s: %s" % (type(error).__name__, error))
        if runner.last_vision_target is not None:
            record["vision_target_at_failure"] = runner.last_vision_target
        runner.recover()
        try:
            error._grasp_logged = True
        except Exception:
            pass
        raise
    finally:
        try:
            if not runner.vision_stopped:
                log.stage("VISION_STOP")
            runner.stop_vision()
        except Exception as stop_error:
            record["vision_stop_error"] = "%s: %s" % (
                type(stop_error).__name__, stop_error)
            log.error("SYSTEM", "vision stop 未完成：%s" % stop_error)
        record["vision_stop_confirmed"] = runner.vision_stopped
        if execute and runner.servo_attempts:
            # 伺服任务结束：LCD 显示结果卡（只开显示；下次开视觉/相机前自动释放）
            record["lcd_result_card"] = runner.hud(servo_hud.final_expression(
                *servo_hud.result_card(record, outcome, failed_stage, color, runner.servo_attempts,
                                       time.monotonic() - run_started)))
        record["motion_commands_sent"] = runner.motion_count
        record["timeline_s"] = runner.timeline_s
        for key, value in runner.outcome.items():
            record.setdefault(key, value)
        if runner.observation_diagnostics:
            record["observation_diagnostics"] = runner.observation_diagnostics
        log.stage("RECORD")
        try:
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_text(json.dumps(record, ensure_ascii=False, indent=2), encoding="utf-8")
            saved_path = destination
            log.record("抓取记录：%s" % destination.name)
            log.debug("完整记录路径：%s" % destination)
        except OSError as error:
            log.error("RECORD", "测试记录保存失败：%s" % error)
        log.summary(outcome, reason=failure, robot_state=runner.robot_state,
                    record_path=saved_path, failed_stage=failed_stage, target=color,
                    task_label="GRASP" if execute else "PREVIEW",
                    vision_stopped=runner.vision_stopped,
                    vision_error_px=runner.vision_error_px,
                    physical_grasp_verified=record.get("physical_grasp_verified"),
                    grasp_verdict=record.get("grasp_verdict"),
                    place_verdict=(record.get("place_verdict")
                                   if execute and place_joints_deg is not None else None),
                    completed=tuple(
                        name + " ✓" for code, name in log.stages
                        if code in (completed_at_failure if completed_at_failure is not None
                                    else log.completed) and code not in (
                                        "DETECT", "PLAN", "CHECK", "VERIFY", "RECORD")))
        log.close()
        if owns_port:
            port.close()
