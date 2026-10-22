#!/usr/bin/env python3
"""斜向接近、一路视觉闭环到夹取位（第一版实机：只接近、不闭合夹爪）。

    .venv-workbench/Scripts/python.exe tools/servo/approach_servo.py --color RED --plan-only      # 只规划与检查，不动臂
    .venv-workbench/Scripts/python.exe tools/servo/approach_servo.py --color RED --stop-before-end 3 --execute I_UNDERSTAND_MOTION

10-18：夹取高度时相机能同时看到两指尖与方块顶面，夹爪越低方块越进画面。因此不再“悬停 → 闭眼垂直下探”，
而是 TCP 从“沿接近方向后撤 back0、离纸 h0”沿斜线到“后撤 slide、离纸 h1（夹取高度）”，再水平推进到夹取位，
全程看着方块修正。接近方向 = 底座 J1 轴指向方块（平行纸面，即沿夹爪自身前进方向）；夹取高度时两指沿横向分开，
方块只能从正前方（底座一侧）滑进两指之间。闭环修正量 off = (接近方向, 横向) 两个分量，单位 mm。
10-20 之前接近方向写死为纸面 +x（当时纸面 +x 恰好背离底座）；标定纸转约 90° 后改为按底座方向计算，
旧摆放下二者一致（approach_axes 给出 a≈(1,0)、l≈(0,1)）。

* plan_path：逐 5 mm 生成路径点：关节角 q、预测方块框、闭环特征（框左右沿中点 x、上沿 y——方块下部末段会出画面，
  不用下沿）、TCP 平移 1 mm 的关节变化 jq、方块相对 TCP 平移 1 mm 的特征变化 jfeat；
* check_visibility：每点方块顶面与左右沿在画面内（下部可出画面，画面内至少 MIN_VISIBLE_HEIGHT_PX 高）、在两指之间；
* choose_path：依次试几个斜线起点（后撤、高度），取第一条全程可见的；
* check_target_clearance：沿关节插值逐点检查夹爪各部件与目标方块（含偏航外接、加裕量）不相交；
* ALIGN：板端闭环。逐点下发 q_k + jq_k·off，取帧求特征误差，off += gain·jfeat_k⁻¹·误差（限幅），
  末段特征目标按参考帧（夹住摆正方块的实拍特征）平滑过渡，丢帧过多即停在原地；
  到最后一点（或 stop_before_end 指定的提前停点）后原地反复看、反复修，直到误差连续 settle 帧在 tol_px 内；
* simulate：在电脑上用投影模型（可给“真实相机”加安装误差、给方块加真实偏差、加延迟和噪声）跑同一段板端代码；
* main：实机。放行门同 grasp override；起点须在主观察位、夹爪须已张开（默认不发任何夹爪指令；--close-test 验收时
  在夹取位收敛后闭合→张开、只夹不提，退回主观察位复测方块位移，开环对照约 5.5 mm）；
  主观察位定位 → 规划 → 检查（可见性、纸面扫掠、其他物块、目标方块含 ±max_mm 修正范围）→ 10°/s 到起点 →
  板端逐点闭环（每点等关节到位再停 dwell_ms 取帧）→ 原路逐点退回起点 → 回主观察位；记录写 build/servo_approach/。
"""

from __future__ import annotations

import argparse
import ast
import json
import re
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
for _path in (ROOT, ROOT / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

from tools.calibration.dummy_fk import forward_kinematics  # noqa: E402
from tools.grasp.grasp_planner import GraspPreflightError, load_board_transform, solve_position_ik  # noqa: E402
from tools.grasp.grasp_planner import JOINT_MAX as IK_JOINT_MAX, JOINT_MIN as IK_JOINT_MIN  # noqa: E402

TOOL = [0, 0, 125]
STEP_MM = 5.0
GRASP_TCP_HEIGHT_MM = 28.0
# 末段夹爪中心离纸高度，深的优先、过不了检查再抬高（choose_checked_path）。10-21 新摆放 12 号格 28 mm 时
# 手指在方块上方合拢：模型里手指只比顶面低 4～7 mm（夹爪倾角从参考帧的 36° 变成 27°），余量不够；
# 22 mm 时模型手指低于顶面 10～12 mm。靠近底座的格子 22 mm 过不了手指离纸余量，退到 25 / 28 mm。
# 参考特征随高度只移约 2 px（模型），沿用原参考帧。
GRASP_HEIGHTS_MM = (22.0, 25.0, 28.0)
FINGER_GAP_X = (88.0, 288.0)          # 两指尖在画面中的内侧范围（与夹爪手指遮挡区一致）
MIN_VISIBLE_HEIGHT_PX = 30.0         # 方块下部可以出画面，但画面内至少留这么高
START_CANDIDATES = [(60, 65), (50, 65), (50, 58), (45, 55), (70, 65), (40, 50)]   # (back0, h0) 依次试
FALLBACK_START_CANDIDATES = [(35, 50), (30, 45)]   # 只在第二轮用（choose_checked_path）：靠底座一排
# 末段水平推进之前，方块框上沿离画面顶至少留这么多（原 2 px）。10-22 那次整段上沿截断、判丢失，根因是 J5 零点跳了约 7°
# （方块在 12 号格却定位到 46 mm 外），不是模型误差，不靠加大余量去扛：新摆放下余量 12 px 只剩 23 格、24 px 只剩 10 格。
# 运行时上沿被截断改为沿接近方向往前补（ALIGN edge_nudge）。
MIN_TOP_MARGIN_PX = 6.0
# 两指沿工具 y 轴排布（碰撞包络 left/right_finger 中心 y = ±35.6 mm）：夹紧方向 = 工具 y。
# 相机装在 J6 之前（camera_transform 用 T_base_wrist_before_j6）、夹爪中心在 J6 轴上 → 转 J6 不改变画面与夹爪中心。
FINGER_AXIS_TOOL = np.array([0.0, 1.0, 0.0])
MAX_FINGER_ROLL_DEG = 35.0
OUT = ROOT / "build" / "servo_approach"
REFERENCE_PATH = ROOT / "calibration_data" / "results" / "approach_servo_reference.json"
START_TOLERANCE_DEG = 0.5


def approach_axes(cube_xy, board):
    """纸面坐标下的接近方向 a（底座 J1 轴 → 方块，平行纸面）与横向 l（a 逆时针转 90°），都是单位向量。"""
    point = np.asarray(board, float) @ [cube_xy[0], cube_xy[1], 0.0, 1.0]
    radial = np.array([point[0], point[1], 0.0])
    if np.linalg.norm(radial) < 1.0:
        raise GraspPreflightError("方块在 J1 轴上，无法确定接近方向")
    a = (np.asarray(board, float)[:3, :3].T @ (radial / np.linalg.norm(radial)))[:2]
    a = a / np.linalg.norm(a)
    return a, np.array([-a[1], a[0]])


_MODEL = None
# 方块可见外表面（顶面 + 四个侧面）的采样点，方块坐标系：中心在顶面中心，z 向下为负
_G = np.linspace(-12.5, 12.5, 11)
_SURFACE = np.array([(x, y, 0.0) for x in _G for y in _G] +
                    [(s * 12.5, t, z) for s in (-1, 1) for t in _G for z in np.linspace(-25, 0, 11)] +
                    [(t, s * 12.5, z) for s in (-1, 1) for t in _G for z in np.linspace(-25, 0, 11)])


def _model():
    global _MODEL
    if _MODEL is None:
        from tools.grasp.cube_localization import MODEL_PATH
        _MODEL = json.loads(Path(MODEL_PATH).read_text(encoding="utf-8"))
    return _MODEL


def _box(cube_xy, yaw_deg, q, model=None, mount_delta=None):
    """画面里看到的方块框：表面采样点投影后只保留画面内（y < 240）的部分。

    末段方块下部出画面时，色块框的左右沿来自仍在画面内的那部分，与完整几何框不同。"""
    from tools.servo.calibration_bias_fit import camera_transform

    model = model or _model()
    a = np.radians(yaw_deg)
    rot = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    xy = _SURFACE[:, :2] @ rot.T + np.asarray(cube_xy, float)
    pts = np.c_[xy, _SURFACE[:, 2], np.ones(len(xy))]
    board = np.asarray(model["T_base_board"], float)
    cam = (np.linalg.inv(camera_transform(np.asarray(q, float), model, mount_delta)) @ (board @ pts.T)).T[:, :3]
    uv = cam[:, :2] / cam[:, 2, None]
    r2 = np.sum(uv * uv, axis=1)
    k1, k2 = model["dist_coeffs"][:2]
    uv = uv * (1 + k1 * r2 + k2 * r2 ** 2)[:, None]
    k = np.asarray(model["camera_matrix"], float)
    px = uv * [k[0, 0], k[1, 1]] + [k[0, 2], k[1, 2]]
    inside = px[:, 1] < 240
    if not inside.any():
        return np.array([np.nan, np.nan, np.nan, np.nan])
    px = px[inside]
    return np.array([px[:, 0].min(), px[:, 1].min(), px[:, 0].max(), px[:, 1].max()])


def feature(box):
    """闭环特征：左右沿中点 x、上沿 y（方块下部末段出画面，下沿不可靠）。"""
    return np.array([(box[0] + box[2]) / 2.0, box[1]])


def path_points(back0=60.0, h0=65.0, slide=15.0, h1=GRASP_TCP_HEIGHT_MM, step=STEP_MM):
    """(后撤, 高度) 序列：斜线段 → 末段水平。"""
    diag = np.hypot(back0 - slide, h0 - h1)
    n = max(1, int(np.ceil(diag / step)))
    points = [(back0 + (slide - back0) * t, h0 + (h1 - h0) * t) for t in np.linspace(0, 1, n + 1)]
    m = max(1, int(np.ceil(slide / step)))
    points += [(slide * (1 - t), h1) for t in np.linspace(0, 1, m + 1)[1:]]
    return points


def plan_path(cube_xy, yaw_deg, seed, *, board=None, model=None, align_fingers=True, **path_kw):
    board = load_board_transform() if board is None else board
    cube_xy = np.asarray(cube_xy, float)
    a, l = approach_axes(cube_xy, board)
    frame = np.column_stack([a, l])          # (接近, 横向) → 纸面 xy
    steps, q_prev = [], np.asarray(seed, float)
    for back, height in path_points(**path_kw):
        def ik(offset):
            xy = cube_xy - back * a + frame @ offset
            p = (board @ [xy[0], xy[1], -height, 1])[:3]
            return np.asarray(solve_position_ik(p, q_prev, TOOL)["joints_deg"], float)

        q = ik(np.zeros(2))
        box = _box(cube_xy, yaw_deg, q, model)
        jq, jfeat = np.zeros((6, 2)), np.zeros((2, 2))
        # 修正 1 mm 对应的 J1～J3 变化：原来每个方向各解两次 IK 做中心差分（每点 4 次 IK，规划耗时的大头），
        # 改为位置雅可比直接求解，两者只差 1 mm 步长的二阶项（板中部 < 1e-3 °/mm；10-23 对照 30 格 × 2 偏航，
        # 工作空间边缘最大 0.036 °/mm，选出的起点、高度、转正角与是否通过全部一致）
        jacobian = _position_jacobian(q)
        rotation = np.asarray(board, float)[:3, :3]
        for axis in (0, 1):
            e = np.zeros(2)
            e[axis] = 1.0
            jq[:3, axis] = np.linalg.solve(jacobian, rotation @ np.r_[frame @ e, 0.0])
            # 原差分做法里 ±1 mm 的 IK 解不出（工作空间边缘、关节限位）就整条路径不可用，这里保留同一条件
            for sign in (1.0, -1.0):
                moved = q[:3] + sign * jq[:3, axis]
                if np.any(moved < IK_JOINT_MIN[:3]) or np.any(moved > IK_JOINT_MAX[:3]):
                    raise GraspPreflightError("[IK] 修正 ±1 mm 超出关节范围")
            # 方块相对 TCP 平移 1 mm 的特征变化（TCP 不动、方块动）
            jfeat[:, axis] = (feature(_box(cube_xy + frame @ e, yaw_deg, q, model)) -
                              feature(_box(cube_xy - frame @ e, yaw_deg, q, model))) / 2.0
        steps.append({"back_mm": float(back), "height_mm": float(height), "q": q.tolist(),
                      "approach_axes_board": [a.round(6).tolist(), l.round(6).tolist()],
                      "box": box.tolist(), "feature": feature(box).tolist(), "jq": jq.tolist(),
                      "jfeat": jfeat.tolist(), "jfeat_inv": np.linalg.inv(jfeat).tolist()})
        q_prev = q
    if align_fingers and steps:
        # 接近全程 J6 不变（全程转着走时手指会斜着扫到方块、夹紧轴倾斜使一指过低，10-22 离线检查不过）；
        # 这里只算出“收敛后在原地把手指转正”需要的 J6，是否转、转多少由 choose_checked_path 按碰撞检查决定
        j6, residual, tilt = finger_alignment_j6(steps[-1]["q"], yaw_deg, board)
        steps[-1].update(finger_j6_deg=j6, finger_residual_yaw_deg=residual, finger_axis_tilt_deg=tilt)
    return steps


def _tcp_point(q):
    pose = forward_kinematics(q)
    return np.asarray(pose["position_mm"]) + np.asarray(pose["rotation_matrix"]) @ np.asarray(TOOL, float)


def _position_jacobian(q, h=1e-4):
    """夹爪中心（TCP + TOOL）对 J1～J3 的雅可比（mm/°，腕部固定），中心差分。"""
    q = np.asarray(q, float)
    columns = []
    for i in range(3):
        d = np.zeros(6)
        d[i] = h
        columns.append((_tcp_point(q + d) - _tcp_point(q - d)) / (2 * h))
    return np.column_stack(columns)


def finger_alignment_j6(q, cube_yaw_deg, board=None):
    """J6 取多少能让夹紧方向（工具 y 在纸面上的水平投影）与方块某一面的法向平行。

    径向接近时夹紧方向随格子变（新摆放下中间一列约 1°，两侧到 ±20°），而方块的面与纸面方格对齐；
    10-21 实机 6、10 号格收敛却没夹起（方块相对夹爪偏航约 7°、14°），12 号格（约 1°）夹起。
    夹爪倾斜时 J6 转角与水平投影的转角不相等，这里直接按 FK 搜索。返回 (J6, 残余偏航, 夹紧轴离水平的倾角)。"""
    board = load_board_transform() if board is None else board
    inv = np.linalg.inv(board)[:3, :3]
    base = np.asarray(q, float).copy()

    def angles(j6):
        base[5] = j6
        y = inv @ (np.asarray(forward_kinematics(base)["T_base_tcp"], float)[:3, :3] @ FINGER_AXIS_TOOL)
        yaw = (np.degrees(np.arctan2(y[1], y[0])) - cube_yaw_deg + 45.0) % 90.0 - 45.0
        return yaw, float(np.degrees(np.arcsin(min(1.0, abs(y[2])))))

    grid = np.arange(-MAX_FINGER_ROLL_DEG, MAX_FINGER_ROLL_DEG + 1e-9, 1.0)
    j6 = min(grid, key=lambda v: abs(angles(v)[0]))
    for step in (.25, .05):
        fine = np.arange(j6 - 4 * step, j6 + 4 * step + 1e-9, step)
        j6 = min(fine, key=lambda v: abs(angles(v)[0]))
    residual, tilt = angles(j6)
    return round(float(j6), 2), round(float(residual), 2), round(tilt, 1)


def check_visibility(steps):
    problems = []
    slide = slide_start(steps) if steps else 0
    for i, s in enumerate(steps):
        x0, y0, x1, y1 = s["box"]
        top = MIN_TOP_MARGIN_PX if i < slide else 2
        if not np.isfinite(s["box"]).all() or y0 < top or x0 < 2 or x1 > 398 or y1 - y0 < MIN_VISIBLE_HEIGHT_PX:
            problems.append((i, "方块框出画面或上沿余量不足 %s" % np.round(s["box"]).tolist()))
        elif x0 < FINGER_GAP_X[0] or x1 > FINGER_GAP_X[1]:
            problems.append((i, "方块框伸到手指区域 %s" % np.round(s["box"]).tolist()))
    return problems


def visible_paths(cube_xy, yaw_deg, seed, *, board=None, model=None, h1=GRASP_TCP_HEIGHT_MM, candidates=None):
    """依次试起点候选，逐条产出全程可见的路径 (steps, (back0, h0))。"""
    for back0, h0 in START_CANDIDATES if candidates is None else candidates:
        try:
            steps = plan_path(cube_xy, yaw_deg, seed, board=board, model=model, back0=back0, h0=h0, h1=h1)
        except (GraspPreflightError, ValueError):
            continue
        if not check_visibility(steps):
            yield steps, (back0, h0)


def choose_path(cube_xy, yaw_deg, seed, *, board=None, model=None, h1=GRASP_TCP_HEIGHT_MM):
    """依次试 START_CANDIDATES 的起点，返回第一条全程可见的路径 (steps, (back0, h0))；都不行返回 (None, None)。"""
    return next(visible_paths(cube_xy, yaw_deg, seed, board=board, model=model, h1=h1), (None, None))


def choose_checked_path(cube_xy, yaw_deg, seed, profile, max_mm, *, board=None, obstacles=None, start=None):
    """按 GRASP_HEIGHTS_MM 由深到浅，返回第一条全程可见且 check_plan 全部通过的路径。

    返回 (steps, (back0, h0), problems)：steps 为 None 表示哪个高度都找不到可见路径；
    problems 非空表示有可见路径但都没过检查（给出最浅那一档的问题）。

    第一轮每档高度只查第一条可见路径（10-22 之前的口径，已能抓的格子结果不变）；都不过时第二轮在每档高度
    只补查 FALLBACK_START_CANDIDATES（最多 6 条，抓不了的格子拒绝时只多花几秒）。靠底座的 25～29 号格
    第一条可见路径的起点贴着 J3 上限，修正满幅超限，更短更低的起点才通过（10-23 离线检查）。"""
    found = None
    for h1 in GRASP_HEIGHTS_MM:
        steps, start_point = choose_path(cube_xy, yaw_deg, seed, board=board, h1=h1)
        if steps is None:
            continue
        problems = check_plan(steps, profile, cube_xy, yaw_deg, max_mm, board=board, obstacles=obstacles, start=start)
        if not problems:
            choose_final_roll(steps, profile, cube_xy, yaw_deg, max_mm, board=board, obstacles=obstacles)
            return steps, start_point, []
        found = (steps, start_point, problems)
    for h1 in GRASP_HEIGHTS_MM:
        for steps, start_point in visible_paths(cube_xy, yaw_deg, seed, board=board, h1=h1,
                                                candidates=FALLBACK_START_CANDIDATES):
            problems = check_plan(steps, profile, cube_xy, yaw_deg, max_mm, board=board, obstacles=obstacles,
                                  start=start)
            if not problems:
                choose_final_roll(steps, profile, cube_xy, yaw_deg, max_mm, board=board, obstacles=obstacles)
                return steps, start_point, []
            found = found or (steps, start_point, problems)
    return found or (None, None, [])


FINAL_ROLL_FRACTIONS = (1.0, .75, .5)
MIN_FINAL_ROLL_DEG = 2.0


def choose_final_roll(steps, profile, cube_xy, yaw_deg, max_mm, *, board=None, obstacles=None):
    """收敛后原地转 J6 把手指对正方块的面：从完全对齐起依次试 100% / 75% / 50%，取修正范围内（标称 + 8 方向满幅）
    纸面扫掠、其他物块、目标方块检查都通过的最大一档；都不过就不转（与 10-21 之前相同）。写入 steps[-1]["final_roll_j6"]。"""
    from tools.grasp import auto_grasp as ag

    board = load_board_transform() if board is None else board
    last = steps[-1]
    full = float(last.get("finger_j6_deg") or 0.0)
    last["final_roll_j6"], last["final_roll_problems"] = None, []
    if abs(full) < MIN_FINAL_ROLL_DEG:
        return None
    ends = [np.asarray(last["q"], float)] + [np.asarray(path[-1], float)
                                             for path in offset_corner_paths(steps, max_mm)]
    for fraction in FINAL_ROLL_FRACTIONS:
        j6 = round(full * fraction, 2)
        problems = []
        for a in ends:
            b = a.copy()
            b[5] = j6
            ok, hit = check_target_clearance([a, b], profile, cube_xy, yaw_deg, board=board)
            if not ok:
                problems.append("%s 会碰到目标方块" % hit["component"])
                break
            try:
                ag._validate_swept_path(a, b, profile, board, "原地转正手指")
                ag._validate_obstacle_path(a, b, profile, board, obstacles or {}, "原地转正手指")
            except (GraspPreflightError, ValueError) as error:
                problems.append(str(error))
                break
        if not problems:
            last["final_roll_j6"] = j6
            return j6
        last["final_roll_problems"].append("%.0f%%：%s" % (fraction * 100, problems[0]))
    return None


def check_target_clearance(qs, profile, cube_xy, yaw_deg, *, board=None, margin_mm=1.0, step_deg=.1):
    """沿关节路径逐点检查夹爪各部件与目标方块不相交；返回 (是否安全, 第一处冲突)。"""
    from tools.grasp import auto_grasp as ag
    from tools.grasp import fast_safety

    board = load_board_transform() if board is None else board
    ag.board_transform(board.tolist())
    a = np.radians(yaw_deg)
    half_xy = 12.5 * (abs(np.cos(a)) + abs(np.sin(a))) + margin_mm
    cube_center = [cube_xy[0], cube_xy[1], -12.5]
    cube_half = [half_xy, half_xy, 12.5 + margin_mm]
    # 整条路径的插值点一次批量检查（fast_safety，与逐点 _box_in_board/_boxes_intersect 同口径）；
    # 第 index 段的样本从上一段终点起（与原逐段 linspace 相同，段首点重复检查一次）
    samples, owners = [], []
    previous = np.asarray(qs[0], float)
    for index, goal in enumerate(qs):
        goal = np.asarray(goal, float)
        count = max(1, int(np.ceil(np.max(np.abs(goal - previous)) / step_deg)))
        samples.append(np.linspace(previous, goal, count + 1))
        owners.append(np.full(count + 1, index))
        previous = goal
    samples, owners = np.concatenate(samples), np.concatenate(owners)
    hit = fast_safety.first_obstacle_hit(samples, profile, board, {"target": cube_center}, cube_half)
    if hit is not None:
        return False, {"step": int(owners[hit[0]]), "component": hit[1], "joints": samples[hit[0]].tolist()}
    return True, None


ALIGN = r'''
# 板端闭环状态机（10-19）。每次迭代：按当前路径点 k 与修正 off 下发 → 等关节到位 → 取一帧新图 → 检测。
# 由图像算两个量（纸面 mm，都相对规划时的方块位置）：
#   d   = off + J⁻¹·(实测特征 − 模型预测特征)：方块位移估计，不含参考帧过渡，用来判断方块是否在动；
#   est = off + J⁻¹·(实测特征 − 目标特征)  ：对准目标特征需要的修正量（含参考帧），用来控制。
# 状态：
#   APPROACH  方块稳定：按增益修正；本帧残差 ≤ approach_gate_mm 才前进一个路径点；末点连续 settle 帧在
#             tol_px 内 = 收敛。d 偏离锚点 > move_mm 或时间窗速度 > move_speed_mm_s：第 1 帧原地停下
#             （不修正、不前进），连续第 2 帧 → TRACK。
#   TRACK     暂停接近：横向每帧最多跟 track_step_mm；接近方向只允许后退、不追近；
#             比规划离得近（缺口 > gap_tol_mm）或已在末段水平推进中，沿原路逐点退 backoff_steps 个点；
#             方块移动快于 track_speed_mm_s 时不跟随、只保持（必要时照样后退）；
#             最近 stable_frames 帧 d 都在中位数 stable_mm 内、且进入 TRACK 后持续 ≥ stable_ms 才回 APPROACH。
#   丢帧/框尺寸不符：不前进、不改修正，原地重拍；连续 lost_timeout_ms 以上 = lost。
#   需修正量 > max_mm：第一帧只保持（防单帧跳变），连续 2 帧 = replan（交给电脑端回观察位重新定位）。
# 结束：converged / not_converged / lost / replan / unstable（持续移动超过 wait_timeout_ms）/ timeout（超出
#       budget_ms 或迭代超限）。
# 每次迭代 io.emit 一条事件；原因只用 ASCII 代码（why + 数值 v），由电脑端翻成中文。
def _ap_med(vals):
    s = sorted(vals)
    m = len(s)
    return s[m // 2] if m % 2 else (s[m // 2 - 1] + s[m // 2]) / 2.0

def _ap_mul(inv, e):
    return [inv[0][0] * e[0] + inv[0][1] * e[1], inv[1][0] * e[0] + inv[1][1] * e[1]]

def _ap_dist(a, b):
    return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** .5

def _ap_roi(planned, box):
    # 规划框附近 ∪ 上一次检测框附近：方块被挪动后仍在搜索范围内
    if box is None:
        return planned
    x0 = min(planned[0], box[0] - box[2])
    y0 = min(planned[1], box[1] - box[3])
    x1 = max(planned[0] + planned[2], box[0] + 2 * box[2])
    y1 = max(planned[1] + planned[3], box[1] + 2 * box[3])
    x0, y0 = max(0, int(x0)), max(0, int(y0))
    x1, y1 = min(400, int(x1)), min(240, int(y1))
    return [x0, y0, x1 - x0, y1 - y0]

def _ap_r2(v):
    return None if v is None else [round(v[0], 2), round(v[1], 2)]

def _ap_servo(p, io):
    g = p.get
    n = len(p['q'])
    last = n - 1 - g('stop_before_end', 0)
    slide_from = min(g('slide_from', last), last)
    model = g('feature_model', p['feature'])
    sizes = g('box_w', None)
    move_mm, stable_n = g('move_mm', 4.0), g('stable_frames', 4)
    off = [0.0, 0.0]
    k, state = 0, 'APPROACH'
    log, hist = [], []
    anchor, outside, over, edge_run, tracks = None, 0, 0, 0, 0
    lost_since, seen_t, moving_since, retreat_to, stable_since = None, None, None, None, None
    good, final_frames, err, status, saturated = 0, 0, None, None, False
    box, d, est, e, why, val = None, None, None, None, 'start', None
    t0 = io.now()
    now, iters = 0, 0
    while status is None:
        iters += 1
        q = [p['q'][k][i] + p['jq'][k][i][0] * off[0] + p['jq'][k][i][1] * off[1] for i in range(6)]
        io.move(q)
        qm = io.wait(p['dwell_ms'])
        hit = io.detect(_ap_roi(p['roi'][k], box))
        now = io.now() - t0
        why, val, e = None, None, None
        seen = getattr(io, 'last_box', None) if hit is not None else None
        clipped_top = False
        if hit is not None and seen is not None and (seen[1] <= 0 or seen[0] <= 0 or seen[0] + seen[2] >= 400):
            # 上沿或左右沿被画面截断：特征被“卡”在边界上，误差不可信（下沿出画面是末段正常现象）。
            # 只有上沿截断时方块比预测更远（接近方向缺口更大），斜线段上允许不修正地前进一点
            clipped_top = seen[1] <= 0 and seen[0] > 0 and seen[0] + seen[2] < 400
            hit, why, val = None, 'edge', None
        if hit is not None and sizes is not None and seen is not None:
            ratio = seen[2] / max(1.0, sizes[k])
            if ratio < g('min_w_ratio', .5) or ratio > g('max_w_ratio', 2.0):
                hit, why, val = None, 'size', round(ratio, 2)
        nudge = g('edge_nudge_mm', 2.0)
        if hit is None and clipped_top and state == 'APPROACH' and k < slide_from and \
                (edge_run < g('edge_advance', 3) or off[0] + nudge <= p['max_mm']):
            # 上沿出画面 = 方块比预测更远（10-22 实机：整段截断、只前进不修正，2.6 s 后判丢失）：
            # 沿接近方向往前补 nudge（受 max_mm 限幅，修正范围已做碰撞检查），前 edge_advance 次同时前进一个点
            lost_since = None
            if off[0] + nudge <= p['max_mm']:
                off[0] += nudge
            if edge_run < g('edge_advance', 3):
                edge_run += 1
                k += 1
                why, val = 'edge_adv', k
            else:
                why, val = 'edge_nudge', round(off[0], 1)
        elif hit is None:
            good, outside = 0, 0
            if lost_since is None:
                lost_since = now
            if now - lost_since > g('lost_timeout_ms', 2500):
                status, why, val = 'lost', 'lost', now - lost_since
            elif why is None:
                why = 'miss'
        else:
            lost_since, seen_t, box, edge_run = None, now, seen, 0
            tf, tm, inv = p['feature'][k], model[k], p['jfeat_inv'][k]
            e = [hit[0] - tf[0], hit[1] - tf[1]]
            r = _ap_mul(inv, e)
            rm = _ap_mul(inv, [hit[0] - tm[0], hit[1] - tm[1]])
            est = [off[0] + r[0], off[1] + r[1]]
            d = [off[0] + rm[0], off[1] + rm[1]]
            hist.append((now, d))
            if len(hist) > 12:
                hist.pop(0)
            win = [h for h in hist if now - h[0] <= g('speed_window_ms', 1500)]
            speed = 0.0
            if len(win) >= 2 and win[-1][0] > win[0][0]:
                speed = _ap_dist(win[-1][1], win[0][1]) * 1000.0 / (win[-1][0] - win[0][0])
            if anchor is None:
                anchor = [d[0], d[1]]
            dev = _ap_dist(d, anchor)
            need = (est[0] ** 2 + est[1] ** 2) ** .5
            if need > p['max_mm']:
                over += 1
                saturated = True
                if over >= 2:
                    status, why, val = 'replan', 'replan', round(need, 1)
                else:
                    why, val = 'jump', round(need, 1)
            elif state == 'APPROACH':
                over = 0
                moving = dev > move_mm or speed > g('move_speed_mm_s', 3.0)
                outside = outside + 1 if moving else 0
                if outside >= 2:
                    state, moving_since, good, retreat_to, stable_since = 'TRACK', now, 0, None, None
                    why, val = 'moving', round(max(dev, speed), 1)
                    tracks += 1
                    if tracks > g('max_tracks', 4):
                        # 方块反复“停一下又动”：不再一次次重试接近，交给电脑端退回后重新定位
                        status, why, val = 'unstable', 'restless', tracks
                elif moving:
                    # 第一帧疑似移动：立即停下（不修正、不前进），等下一帧确认再进入跟随
                    good = 0
                    why, val = 'suspect', round(max(dev, speed), 1)
                else:
                    # 稳定时锚点缓慢跟随（吸收沿路径的模型误差），一次真实移动拖不走它
                    anchor = [anchor[0] + .2 * (d[0] - anchor[0]), anchor[1] + .2 * (d[1] - anchor[1])]
                    if k == last:
                        final_frames += 1
                        err = (e[0] ** 2 + e[1] ** 2) ** .5
                        good = good + 1 if err <= p['tol_px'] else 0
                        if good >= p['settle']:
                            status, why, val = 'converged', 'converged', round(err, 2)
                        elif final_frames >= p['final_iters']:
                            status, why, val = 'not_converged', 'not_converged', round(err, 2)
                        else:
                            why, val = 'final', round(err, 2)
                    else:
                        why = 'adv' if (r[0] ** 2 + r[1] ** 2) ** .5 <= g('approach_gate_mm', 2.5) else 'align'
                    if status is None:
                        off = [off[0] + p['gain'] * r[0], off[1] + p['gain'] * r[1]]
                        if why == 'adv':
                            k += 1
            else:
                over, outside = 0, 0
                window = hist[-stable_n:]
                spread = None
                if len(window) >= stable_n:
                    mx = _ap_med([w[1][0] for w in window])
                    my = _ap_med([w[1][1] for w in window])
                    spread = max([_ap_dist(w[1], [mx, my]) for w in window])
                if spread is None or spread > g('stable_mm', 1.2):
                    stable_since = None
                elif stable_since is None:
                    # 从进入跟随起算：判定移动之后必须再连续静止 stable_ms
                    stable_since = max(window[0][0], moving_since)
                if stable_since is not None and now - stable_since >= g('stable_ms', 1200):
                    state, anchor, good, final_frames, retreat_to = 'APPROACH', [mx, my], 0, 0, None
                    stable_since = None
                    why, val = 'stable', round(spread, 2)
                elif now - moving_since > g('wait_timeout_ms', 15000):
                    status, why, val = 'unstable', 'unstable', now - moving_since
                else:
                    step = g('track_step_mm', 2.0)
                    if speed > g('track_speed_mm_s', 20.0):
                        why, val = 'fast', round(speed, 1)
                    else:
                        why = 'track'
                        dy = est[1] - off[1]
                        off[1] += max(-step, min(step, dy))
                        if est[0] < off[0]:          # 方块朝底座靠近：末端可以后退；方块远离时不追近
                            off[0] += max(-step, est[0] - off[0])
                    if (off[0] - est[0] > g('gap_tol_mm', 2.0) or k >= slide_from) and \
                            (retreat_to is None or k <= retreat_to):
                        retreat_to = max(0, k - g('backoff_steps', 3))
                    if retreat_to is not None and k > retreat_to:
                        k -= 1
                        why, val = 'backoff', k
        if status is None and (now > g('budget_ms', 600000) or iters >= g('max_iters', 600)):
            status, why, val = 'timeout', 'timeout', now
        norm = (off[0] ** 2 + off[1] ** 2) ** .5
        if norm > p['max_mm']:
            off = [off[0] * p['max_mm'] / norm, off[1] * p['max_mm'] / norm]
            saturated = True
        io.emit({'t': now, 'k': k, 's': state, 'q': [round(v, 2) for v in qm],
                 'box': box if hit is not None else None, 'e': _ap_r2(e), 'd': _ap_r2(d), 'est': _ap_r2(est),
                 'off': _ap_r2(off), 'why': why, 'v': val, 'age': None if seen_t is None else now - seen_t})
        log.append((k, None if e is None else round(e[0], 2), None if e is None else round(e[1], 2),
                    round(off[0], 3), round(off[1], 3), state, why))
    return {'status': status, 'offset_mm': off, 'saturated': saturated, 'log': log, 'last_step': k,
            'final_err_px': err, 'why': why, 'why_value': val, 'target_offset_mm': _ap_r2(d), 'state': state,
            'elapsed_ms': now, 'last_seen_ms': seen_t, 't0_ms': t0}
'''


# 板端状态机的阈值（含义见 ALIGN 注释）。时间都按板端 ticks_ms 计，帧间隔约 0.5～1 s（到位 + dwell + 取帧）。
SERVO_DEFAULTS = {
    "move_mm": 4.0, "move_speed_mm_s": 3.0, "speed_window_ms": 1500,
    "stable_mm": 1.2, "stable_frames": 4, "stable_ms": 1200,
    "track_step_mm": 2.0, "track_speed_mm_s": 20.0, "gap_tol_mm": 2.0, "backoff_steps": 3,
    "approach_gate_mm": 2.5, "wait_timeout_ms": 15000, "lost_timeout_ms": 2500,
    "min_w_ratio": .5, "max_w_ratio": 2.0, "edge_advance": 3, "edge_nudge_mm": 2.0, "max_tracks": 4,
    "budget_ms": 600000, "max_iters": 600,
}


def slide_start(steps):
    """末段水平推进的起点（第一个到达夹取高度的点）：此后两指开始包住方块，方块移动时必须先后退。"""
    h1 = min(s["height_mm"] for s in steps)
    return next(i for i, s in enumerate(steps) if abs(s["height_mm"] - h1) < .5)


def servo_params(steps, *, reference_feature=None, reference_bias=None, blend_steps=4, gain=.5, max_mm=8.0,
                 dwell_ms=250, roi_margin=1.0, stop_before_end=0, final_iters=20, tol_px=1.5, settle=3, **state):
    """把规划打包成板端参数。

    reference_bias（优先）：参考帧实拍特征减去模型在参考位姿的预测（相机模型误差 + 夹爪实际中线偏移），
    末段目标 = 本次模型预测 + 偏差。reference_feature：旧口径，末段一律对到参考帧像素。
    10-22：径向接近时各格子夹爪倾角 17°～38°、方块相对夹爪偏航到 ±20°，正确夹住时方块在画面里的位置本来就不同；
    一律对到参考帧像素在接近方向上系统性偏 1～7 mm（中间一列最小，边角最大）。
    state：覆盖 SERVO_DEFAULTS 里的状态机阈值。"""
    unknown = set(state) - set(SERVO_DEFAULTS)
    if unknown:
        raise TypeError("未知的闭环参数 %s" % sorted(unknown))
    model = [list(s["feature"]) for s in steps]
    features = [list(f) for f in model]
    shift = None
    if reference_bias is not None:
        shift = np.asarray(reference_bias, float)
    elif reference_feature is not None:
        shift = np.asarray(reference_feature, float) - np.asarray(steps[-1]["feature"], float)
    if shift is not None:
        # 在实际停点之前 blend_steps 个点内逐渐加满，停点（提前停时也一样）用完整平移
        last = len(steps) - 1 - stop_before_end
        for k in range(len(steps)):
            w = min(1.0, max(0.0, (k - (last - blend_steps)) / float(blend_steps)))
            features[k] = (np.asarray(features[k]) + w * shift).tolist()
    rois = []
    for s in steps:
        x0, y0, x1, y1 = s["box"]
        w, h = x1 - x0, y1 - y0
        rx0, ry0 = max(0, x0 - roi_margin * w), max(0, y0 - roi_margin * h)
        rx1, ry1 = min(400, x1 + roi_margin * w), min(240, y1 + roi_margin * h)
        rois.append([int(rx0), int(ry0), int(rx1 - rx0), int(ry1 - ry0)])
    return dict(SERVO_DEFAULTS, **state,
                q=[s["q"] for s in steps], jq=[s["jq"] for s in steps], jfeat_inv=[s["jfeat_inv"] for s in steps],
                feature=features, feature_model=model, box_w=[round(s["box"][2] - s["box"][0], 1) for s in steps],
                roi=rois, slide_from=slide_start(steps), gain=gain, max_mm=max_mm, dwell_ms=dwell_ms,
                stop_before_end=stop_before_end, final_iters=final_iters, tol_px=tol_px, settle=settle,
                final_roll_j6=steps[-1].get("final_roll_j6"),
                # 只给 LCD 伺服界面画图用（路径剖面、期望框），闭环不读
                hud_path=[[round(s["back_mm"], 1), round(s["height_mm"], 1)] for s in steps],
                hud_box=[[round(v, 1) for v in s["box"]] for s in steps])


class SimIO:
    """电脑端仿真：真实方块 = 估计 + true_offset (+ motion(t))；“真实相机”可带安装误差；观测有噪声。

    带虚拟时钟：move 按关节速度计时、wait 加 dwell、detect 加取帧耗时，与板端时间尺度一致。
    motion(t_ms) → 方块在 true_offset 之外的额外位移（纸面 mm），模拟人手挪动方块；
    lose_window = [(t0, t1), ...] 这段时间里检测不到（遮挡/丢帧）；lose_after = 第几次下发之后再也检测不到。
    delay=0 对应板端“等关节到位再停 dwell_ms 取帧”；delay>0 模拟拍到上一点的姿态。"""

    def __init__(self, cube_xy, yaw_deg, true_offset, *, mount_delta=None, delay=0, noise=.3, seed=0,
                 lose_after=None, motion=None, lose_window=(), speed_deg_s=5.0, snap_ms=35):
        self.base_xy = np.asarray(cube_xy, float) + np.asarray(true_offset, float)
        self.yaw, self.mount, self.noise = yaw_deg, mount_delta, noise
        self.history, self.delay = [], delay
        self.rng = np.random.default_rng(seed)
        self.moves, self.lose_after = [], lose_after
        self.motion, self.lose_window = motion, list(lose_window)
        self.speed, self.snap_ms = speed_deg_s, snap_ms
        self.clock, self.events, self.last_box = 0.0, [], None

    def true_at(self, t_ms):
        extra = np.zeros(2) if self.motion is None else np.asarray(self.motion(t_ms), float)
        return self.base_xy + extra

    @property
    def true_xy(self):
        return self.true_at(self.clock)

    def now(self):
        return int(self.clock)

    def move(self, q):
        if self.history:
            self.clock += 1000.0 * float(np.max(np.abs(np.subtract(q, self.history[-1])))) / self.speed
        self.moves.append(list(q))
        self.history.append(list(q))

    def wait(self, ms):
        self.clock += 20 + ms
        return list(self.history[-1])

    def emit(self, event):
        self.events.append(dict(event))

    def detect(self, roi):
        self.clock += self.snap_ms
        t = self.clock
        if self.lose_after is not None and len(self.moves) > self.lose_after:
            return None
        if any(a <= t < b for a, b in self.lose_window):
            return None
        q = self.history[max(0, len(self.history) - 1 - self.delay)]
        box = _box(self.true_at(t), self.yaw, q, mount_delta=self.mount)
        if not np.isfinite(box).all():
            return None
        box = np.clip(box, [0, 0, 0, 0], [400, 240, 400, 240])     # 色块框和实拍一样被画面边界截断
        if box[2] - box[0] < 2 or box[3] - box[1] < 2:
            return None
        f = feature(box) + self.rng.normal(0, self.noise, 2)
        if roi is not None and not (roi[0] <= f[0] <= roi[0] + roi[2] and roi[1] <= f[1] <= roi[1] + roi[3]):
            return None
        self.last_box = [int(box[0]), int(box[1]), int(box[2] - box[0]), int(box[3] - box[1])]
        return (float(f[0]), float(f[1]))


def board_servo():
    ns = {}
    exec(ALIGN, ns)
    return ns["_ap_servo"]


def tcp_error_mm(q, true_xy, height_mm=GRASP_TCP_HEIGHT_MM, board=None):
    """末点 TCP 相对真实方块中心的纸面 xy 偏差。"""
    board = load_board_transform() if board is None else board
    # forward_kinematics 的 T_base_tcp 是法兰；夹爪中心再沿工具 z 偏 125 mm
    tcp = np.asarray(forward_kinematics(q)["T_base_tcp"], float) @ np.r_[TOOL, 1.0]
    tcp_board = np.linalg.inv(board) @ tcp
    return (tcp_board[:2] - np.asarray(true_xy, float)).tolist()


SIM_IO_KEYS = ("delay", "noise", "lose_after", "motion", "lose_window", "speed_deg_s")
PARAM_KEYS = ("gain", "max_mm", "blend_steps", "stop_before_end", "final_iters", "tol_px", "settle", "dwell_ms")


def simulate(cube_xy, yaw_deg, seed, true_offset, *, mount_delta=None, reference=True, steps=None, **kw):
    """跑一遍仿真闭环，返回末点 TCP 相对真实方块（结束时刻）的偏差、日志与事件。"""
    unknown = set(kw) - set(SERVO_DEFAULTS) - set(SIM_IO_KEYS) - set(PARAM_KEYS)
    if unknown:
        raise TypeError("未知的仿真参数 %s" % sorted(unknown))
    steps = plan_path(cube_xy, yaw_deg, seed) if steps is None else steps
    ref = None
    if reference:
        # 参考帧：真实相机下“TCP 正对真实方块”时的特征——实机由夹住摆正方块实拍得到
        true_xy = np.asarray(cube_xy, float) + np.asarray(true_offset, float)
        board = load_board_transform()
        p = (board @ [true_xy[0], true_xy[1], -GRASP_TCP_HEIGHT_MM, 1])[:3]
        q_true = solve_position_ik(p, steps[-1]["q"], TOOL)["joints_deg"]
        ref = feature(_box(true_xy, yaw_deg, q_true, mount_delta=mount_delta))
    state = {k: v for k, v in kw.items() if k in SERVO_DEFAULTS}
    params = servo_params(steps, reference_feature=ref, **{k: v for k, v in kw.items() if k in PARAM_KEYS}, **state)
    io = SimIO(cube_xy, yaw_deg, true_offset, mount_delta=mount_delta,
               **{k: v for k, v in kw.items() if k in SIM_IO_KEYS})
    result = board_servo()(params, io)
    final = io.moves[-1] if io.moves else steps[0]["q"]
    result["final_tcp_error_mm"] = tcp_error_mm(final, io.true_xy)
    result["moves"] = io.moves
    result["events"] = io.events
    result["io"] = io
    return result, steps, params


def offset_corner_paths(steps, max_mm):
    """修正量取到限幅圆上 8 个方向（轴向 + 斜角）时整条路径的关节序列（闭环在任意一点修过头时手指的最坏位置）。

    板端按修正量的模长限幅（圆），纯横向 / 纯接近方向能修到整 max_mm；10-21 之前只查四个斜角
    （每轴 max_mm/√2），轴向满幅没查到。"""
    out = []
    for angle in np.radians(np.arange(0, 360, 45)):
        off = max_mm * np.array([np.cos(angle), np.sin(angle)])
        out.append([np.asarray(st["q"]) + np.asarray(st["jq"]) @ off for st in steps])
    return out


def check_plan(steps, profile, cube_xy, yaw_deg, max_mm, *, board=None, obstacles=None, start=None):
    """规划的全部安全检查；返回问题列表（空 = 通过）。"""
    from tools.grasp import auto_grasp as ag

    board = load_board_transform() if board is None else board
    problems = ["可见性：第 %d 点 %s" % item for item in check_visibility(steps)]
    qs = [np.asarray(st["q"], float) for st in steps]
    paths = [("标称路径", qs)] + [("修正满幅 %d°" % (45 * i), path)
                                  for i, path in enumerate(offset_corner_paths(steps, max_mm))]
    for name, path in paths:
        ok, hit = check_target_clearance(path, profile, cube_xy, yaw_deg, board=board)
        if not ok:
            problems.append("%s：%s 会碰到目标方块（第 %d 点）" % (name, hit["component"], hit["step"]))
        legs = ([(start, path[0])] if start is not None else []) + list(zip(path[:-1], path[1:]))
        for a, b in legs:
            try:
                ag._validate_swept_path(a, b, profile, board, name)
                ag._validate_obstacle_path(a, b, profile, board, obstacles or {}, name)
            except (GraspPreflightError, ValueError) as error:          # ValueError：关节超限
                problems.append("%s：%s" % (name, error))
                break
    return problems


BOARD_IO = r'''
class _ApIO:
    def __init__(self, color, speed, camera=True):
        import time
        self.time = time
        self.t_start = time.ticks_ms()
        self.dc, self.c, self.api = _vs_api()
        self.color, self.speed, self.target = color, speed, None
        # LCD 照常显示实时画面（硬件直通；10-21 实测 29.2 → 29.6 FPS，不影响闭环），OSD 上叠伺服界面（servo_hud）。
        # 普通视觉在运行时直接借用它的相机（lent=True，不停视觉、不黑屏），结束时归还而不是关闭。
        # 不开相机（_ap_back 原路退回）时沿用保持中的界面，相机也是那个会话的。
        if camera:
            self.s, self.hud, self.lent = _hud_open()
        else:
            self.s, self.lent = None, False
            self.hud = _HUD['hud'] if _HUD is not None else None

    def now(self):
        return self.time.ticks_diff(self.time.ticks_ms(), self.t_start)

    def move(self, q):
        self.target = list(q)
        self.api.move_j(*q)
        if self.hud is not None:
            self.hud.set_stage('ACT')

    def wait(self, ms):
        # 先等关节到位（J1～J5 0.3° 内；超时 = 最大角度差/速度 ×3 + 2 s），再停 ms 让相机跟上；返回实测关节。
        # 界面只在这两段空档里重画（限速；读关节、超时判断不变）。
        hud = self.hud
        t0 = self.time.ticks_ms()
        q = self.api.joint_angles(True, 10)
        limit = 3000 * max(abs(q[i] - self.target[i]) for i in range(6)) / self.speed + 2000
        while max(abs(q[i] - self.target[i]) for i in range(5)) > .3:
            if self.time.ticks_diff(self.time.ticks_ms(), t0) > limit:
                raise RuntimeError('wait joints timeout')
            if hud is not None:
                hud.tick(q)
            q = self.api.joint_angles(True, 10)
        if hud is None:
            self.time.sleep_ms(ms)
            return list(q)
        hud.set_stage('FEEDBACK')
        end = self.time.ticks_add(self.time.ticks_ms(), ms)
        while True:
            left = self.time.ticks_diff(end, self.time.ticks_ms())
            if left <= 0:
                break
            if left > hud.cost + 5:
                hud.tick(q)
                left = self.time.ticks_diff(end, self.time.ticks_ms())
            if left > 0:
                self.time.sleep_ms(min(left, 20))
        return list(q)

    def detect(self, roi):
        from media.sensor import CAM_CHN_ID_2
        self.last_box = None
        if self.hud is not None:
            self.hud.set_stage('SENSE')
        img = self.s.snapshot(chn=CAM_CHN_ID_2, timeout=1500)
        hit = _vs_blob(img, self.color, tuple(roi))
        img = None
        if hit is None:
            return None
        self.last_box = list(hit[2:6])
        # 与电脑端 feature() 同口径：左右沿中点 x、上沿 y
        return (hit[2] + hit[4] / 2, hit[3])

    def emit(self, ev):
        # 每次迭代一行，电脑端边读边解析（实时显示、记录）；结束符前的最后一行是 AP= 结果
        print('APEV ' + repr(ev))
        if self.hud is not None:
            self.hud.event(ev)          # 只记状态，下一次空档再画（不拖慢下一次下发）

    def close(self):
        if self.s is None:
            return
        if self.lent:
            _hud_return(self.hud)       # 借来的相机：归还普通视觉，不关
        else:
            _vs_close(self.s)
        self.s = None

    def hold(self):
        # 闭环在夹取位结束（不退回）：相机与伺服界面保持，抓取 / 抬升 / 退回阶段继续显示，电脑端开视觉前释放
        if self.s is not None and self.hud is not None and self.hud.ok:
            _hud_hold(self.s, self.hud, self.lent)
            self.s = None
        else:
            self.close()

def _ap_retreat(p, io, off, k):
    for j in range(k, -1, -1):
        io.move([p['q'][j][i] + p['jq'][j][i][0] * off[0] + p['jq'][j][i][1] * off[1] for i in range(6)])
        q = io.wait(0)
        io.emit({'t': io.now(), 'k': j, 's': 'RETREAT', 'q': [round(v, 2) for v in q], 'why': 'retreat', 'v': j})

def _ap_roll(p, io, res, roll):
    # 收敛后原地转正手指：只动 J6（相机在 J6 之前、夹爪中心在 J6 轴上，画面与位置不变），到位后再看一帧确认
    hud = getattr(io, 'hud', None)
    k, off = res['last_step'], res['offset_mm']
    q = [p['q'][k][i] + p['jq'][k][i][0] * off[0] + p['jq'][k][i][1] * off[1] for i in range(6)]
    q[5] = roll
    if hud is not None:
        hud.note('Aligning Gripper', 'Rolling fingers to %+.1f deg to match the cube faces' % roll, 'accent')
    io.move(q)
    qm = io.wait(0)
    api = getattr(io, 'api', None)
    if api is not None:
        # _ApIO.wait 只等 J1～J5 到位；这里只动 J6，要单独等它（10-22 实机：只等了 dwell，闭合时 J6 还在转）
        t_end = io.time.ticks_add(io.time.ticks_ms(), int(3000 * abs(roll - qm[5]) / io.speed) + 2000)
        while abs(qm[5] - roll) > .5:
            if io.time.ticks_diff(t_end, io.time.ticks_ms()) < 0:
                raise RuntimeError('wait J6 roll timeout')
            qm = list(api.joint_angles(True, 10))
    qm = io.wait(p['dwell_ms'])
    hit = io.detect(_ap_roi(p['roi'][k], getattr(io, 'last_box', None)))
    now = io.now() - res['t0_ms']
    e = None if hit is None else [hit[0] - p['feature'][k][0], hit[1] - p['feature'][k][1]]
    err = None if e is None else (e[0] ** 2 + e[1] ** 2) ** .5
    ok = err is not None and err <= 2 * p['tol_px']
    res.update(rolled_j6=roll, roll_err_px=None if err is None else round(err, 2), elapsed_ms=now)
    if not ok:
        res.update(status='lost' if err is None else 'not_converged', why='roll_lost' if err is None else 'roll_moved',
                   why_value=None if err is None else round(err, 2))
    io.emit({'t': now, 'k': k, 's': 'APPROACH', 'q': [round(v, 2) for v in qm],
             'box': getattr(io, 'last_box', None) if hit is not None else None, 'e': None if e is None else
             [round(e[0], 2), round(e[1], 2)], 'off': [round(off[0], 2), round(off[1], 2)],
             'why': 'roll' if ok else res['why'], 'v': roll if ok else res.get('why_value')})

def _ap_run(p, color, speed, retreat=True):
    io = _ApIO(color, speed)
    hud = getattr(io, 'hud', None)           # 伺服界面（servo_hud）；仿真 IO 没有
    io.c.arm_motion('I_UNDERSTAND_MOTION', p['arm_s'])
    res = None
    try:
        io.api.set_joint_speed(speed)
        if hud is not None:
            hud.control(p, color)
        res = _ap_servo(p, io)
        res['last_box'] = getattr(io, 'last_box', None)
        if not retreat and res.get('status') == 'converged' and p.get('final_roll_j6') is not None:
            _ap_roll(p, io, res, p['final_roll_j6'])
            res['last_box'] = getattr(io, 'last_box', None)
        if hud is not None:
            hud.finish(res)
        if retreat:
            _ap_retreat(p, io, res['offset_mm'], res['last_step'])
        res['retreated'] = retreat
        # 最后一帧距今（板端同一时钟）：电脑端闭合前据此判断收敛结果是否已过期
        res['since_final_ms'] = io.now() - (res['t0_ms'] + res['elapsed_ms'])
        return res
    except Exception as error:
        if hud is not None:
            hud.finish({'status': 'error'})
        return {'status': 'error', 'error': repr(error), 'partial': res}
    finally:
        io.c.disarm()
        if retreat or not hasattr(io, 'hold'):
            io.close()
        else:
            io.hold()

def _ap_back(p, off, k, speed):
    io = _ApIO(None, speed, camera=False)
    hud = getattr(io, 'hud', None)
    io.c.arm_motion('I_UNDERSTAND_MOTION', p['arm_s'])
    try:
        io.api.set_joint_speed(speed)
        if hud is not None:
            hud.note('Recovery', 'Retracing servo path to approach start', 'amber')
        _ap_retreat(p, io, off, k)
        if hud is not None:
            hud.note('Recovery', 'Back at approach start', 'amber')
        return {'retreated': True}
    except Exception as error:
        if hud is not None:
            hud.note('Recovery Fault', 'Retreat failed - arm holds position', 'coral')
        return {'retreated': False, 'error': repr(error)}
    finally:
        io.c.disarm()
        if _HUD is None:
            _hud_release()          # 发代码前暂停了普通视觉、又没有界面会话持有相机：归还
'''


EVENT_PREFIX = b"APEV "

STATE_LABELS = {"APPROACH": "接近", "TRACK": "跟随等待", "RETREAT": "原路退回"}
# 板端原因代码 → 中文（v 为附带数值）
REASONS = {
    "start": "开始", "miss": "未检测到方块，原地重拍", "edge": "方块框被画面边界截断，本帧不用",
    "edge_adv": "方块上沿出画面（比预测更远），往前补并前进到第 {v} 点",
    "edge_nudge": "方块上沿仍出画面，沿接近方向往前补（修正 {v} mm）",
    "roll": "原地转正手指（J6 {v}°），方块仍对准", "roll_lost": "转正手指后看不到方块",
    "roll_moved": "转正手指后方块偏离目标（{v} px）",
    "size": "检测框宽度与预测不符（{v} 倍），本帧不用", "lost": "连续 {v} ms 未检测到方块",
    "adv": "对准，前进一点", "align": "修正中，暂不前进", "final": "夹取位对准中（误差 {v} px）",
    "converged": "夹取位收敛（误差 {v} px）", "not_converged": "夹取位未收敛（误差 {v} px）",
    "suspect": "疑似移动（{v}），停下等下一帧确认", "moving": "方块移动（{v}），暂停接近、横向跟随", "track": "横向跟随，接近方向不前进",
    "fast": "方块移动过快（{v} mm/s），保持不追", "backoff": "保持安全间距，沿原路退到第 {v} 点",
    "stable": "方块已稳定（散布 {v} mm），用最新位置重新对准",
    "jump": "需修正 {v} mm 超出范围，等下一帧确认", "replan": "方块需修正 {v} mm，超出跟随范围，退回重新定位",
    "unstable": "方块持续移动 {v} ms 未稳定", "restless": "方块反复移动（第 {v} 次），退回重新定位",
    "timeout": "闭环超时（{v} ms）", "retreat": "原路退回第 {v} 点",
}
# 需要电脑端退回观察位、重新定位方块的结束状态（error 不在此列：板端异常时停在原地）
REACQUIRE_STATUSES = ("replan", "lost", "unstable", "timeout", "not_converged")


def describe_event(event):
    """一条板端事件的中文说明：状态 · 原因。"""
    why = event.get("why")
    text = REASONS.get(why, str(why)).replace("{v}", "%s" % event.get("v"))
    return "%s · %s" % (STATE_LABELS.get(event.get("s"), event.get("s")), text)


def _stream_result(repl, timeout_s, on_event):
    """raw REPL 的输出段（到第一个 \\x04）边读边按行处理：APEV 行解析后交给 on_event，其余行照常收集。

    板端闭环期间电脑端不再“黑屏等结果”：每次迭代的关节、检测框、状态都能实时显示与记录。"""
    deadline = time.monotonic() + timeout_s
    out = bytearray()

    def take(line):
        out.extend(line)
        text = line.strip()
        if text.startswith(EVENT_PREFIX) and on_event is not None:
            try:
                event = ast.literal_eval(text[len(EVENT_PREFIX):].decode("utf-8", "replace"))
            except (ValueError, SyntaxError):
                return
            event["pc_time"] = time.time()
            try:
                on_event(event)
            except Exception:                      # 显示出错不影响闭环结果的读取
                pass

    while True:
        end = repl.buffer.find(b"\x04")
        stop = end if end >= 0 else len(repl.buffer)
        newline = repl.buffer.find(b"\n", 0, stop)
        while newline >= 0:
            take(bytes(repl.buffer[:newline + 1]))
            del repl.buffer[:newline + 1]
            stop -= newline + 1
            end = end - (newline + 1) if end >= 0 else end
            newline = repl.buffer.find(b"\n", 0, stop)
        if end >= 0:
            take(bytes(repl.buffer[:end]))
            del repl.buffer[:end + 1]
            break
        if time.monotonic() >= deadline:
            raise TimeoutError("等待板端闭环结果超时；最后收到 %r" % bytes(out[-200:]))
        chunk = repl.port.read(repl.port.in_waiting or 1)
        if chunk:
            repl.buffer += chunk
    err = repl._read_until(b"\x04", timeout_s)[:-1]
    repl._read_until(b">", timeout_s)
    if err.strip():
        raise RuntimeError(err.decode("utf-8", "replace"))
    return bytes(out).decode("utf-8", "replace")


# 短命令：普通视觉在跑就借出相机（识别循环在帧边界暂停）；不支持借用或没在跑则什么都不做
PAUSE_VISION = ("(lambda vm: vm.lend_camera() if vm is not None and hasattr(vm, 'lend_camera') else None)"
                "(__import__('sys').modules.get('vision_main'))")


def compact_source(source):
    """去掉注释与空行再粘贴（板端代码一半是中文注释，UTF-8 下很占串口时间）；字符串内容不动。"""
    import io
    import tokenize

    lines = source.splitlines()
    cut = {}
    for token in tokenize.generate_tokens(io.StringIO(source).readline):
        if token.type == tokenize.COMMENT:
            cut[token.start[0] - 1] = token.start[1]
    out = []
    for index, line in enumerate(lines):
        line = line[:cut[index]].rstrip() if index in cut else line.rstrip()
        if line.strip():
            body = line.lstrip(" ")
            # 缩进 4 空格一级 → 1 空格一级（板端代码没有跨行字符串；括号内续行的缩进不影响语法）
            out.append(" " * ((len(line) - len(body)) // 4) + body)
    return "\n".join(out) + "\n"


def board_source():
    """_board_call 粘贴的整段板端代码（去注释）与版本标记。"""
    import hashlib

    from tools.servo.feasibility import COMMON
    from tools.servo.servo_hud import HUD

    source = compact_source(COMMON + ALIGN + HUD + BOARD_IO)
    return source, hashlib.sha1(source.encode("utf-8")).hexdigest()[:12]


def _board_call(port, call, timeout_s, on_event=None):
    from tools.nn.fast_upload import RawRepl

    source, tag = board_source()
    repl = RawRepl(port)
    repl.enter()
    try:
        # 普通视觉在跑时板子串口接收会丢字节（10-21 实测：大段 raw-paste 被中止、普通 raw 模式收到乱码）。
        # 先用一条短命令让识别循环暂停（借出相机，相机与屏幕不关），再发大段代码；伺服结束后归还。
        for attempt in range(3):
            try:
                repl.exec(PAUSE_VISION)
                break
            except RuntimeError:
                if attempt == 2:
                    raise
        # 板上已有同一版本的代码（同一次上电、没软复位）就不再粘贴（约 40 KB，115200 波特率下 3～4 s）
        if ("V=%r" % tag) not in repl.exec("print('V=' + repr(globals().get('_AP_SRC_TAG')))"):
            repl.exec(source + "_AP_SRC_TAG = %r\n" % tag)
        repl._result = lambda timeout: _stream_result(repl, max(timeout, timeout_s), on_event)
        out = repl.exec("print('AP=' + repr(%s))" % call)
    finally:
        repl.exit()
    match = re.search(r"^AP=(.*)", out, re.S | re.M)
    if not match:
        raise RuntimeError("板端没有返回结果：%r" % out[-400:])
    return ast.literal_eval(match.group(1).strip())


def locate_target(port, runner, ag, color, board):
    """主观察位定位，与正式抓取同口径：拟合方块 + 主观察位常量补偿，并把结果写回 target["geometry"]。"""
    from tools.grasp import position_bias
    from tools.grasp.cube_localization import fit_cube

    runner.start_vision(color)
    try:
        raw = ag._collect(port, color, timeout_ms=8000)
    finally:
        runner.stop_vision()
    if raw is None:
        raise GraspPreflightError("主观察位未锁定 %s" % color)
    joints = np.asarray(raw["geometry"]["joints_deg"], float)
    fit = fit_cube(raw, joints, allow_adjacent_tabletop=True)
    fit, bias = position_bias.apply(fit, joints, board)
    geometry = dict(raw["geometry"], board_surface_mm=fit["board_top_center_mm"],
                    base_mm=fit["base_top_center_mm"], camera_mm=fit["camera_top_center_mm"],
                    pixel_source=fit["method"])
    return dict(raw, geometry=geometry, cube_fit=fit), fit, bias


def close_test_at_grasp(port, runner, ag, params, result, record, speed):
    """验收：闭环在夹取位收敛才闭合→张开（只夹不提），再让板端原路退回；没收敛就不开合、直接退回。"""
    from tools.servo.capture_reference import OPEN_PULSE_US, set_gripper

    n = len(params["q"])
    off, k = result["offset_mm"], result["last_step"]
    if result.get("status") == "converged" and k == n - 1:
        commanded = np.asarray(params["q"][k]) + np.asarray(params["jq"][k]) @ np.asarray(off)
        here = np.asarray(ag._stable_joints(port), float)
        if np.max(np.abs(here[:5] - commanded[:5])) > .5:
            raise GraspPreflightError("收敛后关节不在末点（%s），停在原地，未开合夹爪" % np.round(here, 2).tolist())
        record["grasp_joints_measured"] = here.tolist()
        runner.arm()
        try:
            record["gripper_commands"] += 1
            set_gripper(runner, ag.GRASP_PULSE_US, ag.GRIP_CLOSE_SETTLE_S, "闭合")
            record["closed"] = True
            record["gripper_commands"] += 1
            set_gripper(runner, OPEN_PULSE_US, ag.GRIP_OPEN_SETTLE_S, "张开")
        finally:
            runner.lock()
    else:
        record["closed"] = False
        print("闭环未在夹取位收敛（%s，停在第 %d 点），不开合夹爪，直接退回" % (result.get("status"), k))
    back = _board_call(port, "_ap_back(%r, %r, %d, %r)" % (params, off, k, speed), timeout_s=params["arm_s"] + 30)
    record["retreat"] = back
    if not back.get("retreated"):
        raise GraspPreflightError("原路退回失败（%s），停在原地等待人工处理" % back.get("error"))


def load_reference(path):
    """夹住摆正方块时实拍的特征 {"feature": [u, v]}（1f 拍摄）。"""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    ref = np.asarray(data["feature"], float)
    if ref.shape != (2,) or not np.isfinite(ref).all():
        raise ValueError("参考帧文件须含 feature: [u, v]")
    return ref


def load_reference_bias(path):
    """参考帧里的模型偏差 model_bias_px（实拍特征 − 模型在参考位姿的预测）；没有返回 None（退回旧口径）。"""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    bias = data.get("model_bias_px")
    if bias is None:
        return None
    bias = np.asarray(bias, float)
    if bias.shape != (2,) or not np.isfinite(bias).all() or np.abs(bias).max() > 40:
        raise ValueError("参考帧 model_bias_px 无效：%s" % bias.tolist())
    return bias


def reference_model_bias(reference, board_at_capture, model=None):
    """参考帧实拍特征 − 模型在拍摄位姿、拍摄时纸面下的预测特征（只用于生成参考帧文件里的 model_bias_px）。"""
    model = dict(model or _model(), T_base_board=np.asarray(board_at_capture, float).tolist())
    box = _box(reference["cube_board_mm"][:2], reference.get("cube_yaw_deg", 0.0), reference["grasp_joints"], model)
    return np.asarray(reference["feature"], float) - feature(box)


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf8")
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--color", default="RED")
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--execute", default="", help="会动臂：须填 I_UNDERSTAND_MOTION")
    parser.add_argument("--plan-only", action="store_true", help="只定位、规划与检查，不动臂")
    parser.add_argument("--reference", help="参考帧特征 json（1f 拍摄）；不给则末段目标用模型预测")
    parser.add_argument("--stop-before-end", type=int, default=3,
                        help="提前几个点停下（默认 3 = 停在斜线末端、不做末段水平推进）")
    parser.add_argument("--gain", type=float, default=.5)
    parser.add_argument("--max-mm", type=float, default=10.0)     # 与 auto_grasp.SERVO_MAX_MM 一致
    parser.add_argument("--dwell-ms", type=int, default=250)
    parser.add_argument("--speed", type=float, default=5.0, help="闭环逐点运动的关节速度 °/s")
    parser.add_argument("--close-test", action="store_true",
                        help="验收：走到底收敛后在夹取位闭合→张开（只夹不提），退回后复测方块位移")
    args = parser.parse_args(argv)
    if not args.plan_only and args.execute != "I_UNDERSTAND_MOTION":
        parser.error("会动臂：须 --execute I_UNDERSTAND_MOTION（或用 --plan-only）")
    if (not 0 < args.gain <= .8 or not 0 < args.max_mm <= 10 or not 0 < args.speed <= 10
            or args.stop_before_end < 0):
        parser.error("增益 ≤ 0.8、修正限幅 ≤ 10 mm、速度 ≤ 10°/s、提前停点 ≥ 0")
    if args.close_test and (args.stop_before_end != 0 or not args.reference):
        parser.error("--close-test 须 --stop-before-end 0 并给 --reference")
    reference = load_reference(args.reference) if args.reference else None
    bias = load_reference_bias(args.reference) if args.reference else None

    from tools.grasp import auto_grasp as ag

    ag.require_no_board_alignment_hold()
    profile = ag.require_operator_override_evidence()

    import serial
    from upload_canmv_files import BAUDRATE, enter_friendly_repl, prepare_hot_deploy

    color = args.color.upper()
    record = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "color": color, "status": "started",
              "mode": "operator_override_unverified", "gripper_commands": 0, "args": vars(args),
              "reference_feature": None if reference is None else reference.tolist()}
    port = serial.Serial(port=None, baudrate=BAUDRATE, timeout=.2, write_timeout=60)
    port.dtr, port.rts, port.port = False, False, args.port
    port.open()
    runner = ag.GraspRunner(port, emit=print)
    board = load_board_transform()
    observation = np.asarray(ag.BOARD_OBSERVATION_POSES[0], float)
    try:
        enter_friendly_repl(port)
        if runner.value("__import__('dummy_controller').get_controller().state") != "READY":
            raise GraspPreflightError("Dummy 未就绪")
        prepare_hot_deploy(port, stop_vision=True)
        current = np.asarray(ag._stable_joints(port), float)
        if np.max(np.abs(current - observation)) > START_TOLERANCE_DEG:
            raise GraspPreflightError("起点须在主观察位 %s 附近（当前 %s）" %
                                      (observation.tolist(), np.round(current, 2).tolist()))
        grip = runner.value("__import__('local_gripper').status()")
        record["gripper_status"] = grip
        if not args.plan_only and (grip.get("last_cli_pulse_us") != 2000 or not grip.get("pwm_active")):
            raise GraspPreflightError("夹爪未确认张开（%s）；本脚本不发夹爪指令，请先张开" % grip)
        raw, fit, bias = locate_target(port, runner, ag, color, board)
        if not fit["footprint_inside_board"]:
            raise GraspPreflightError("只处理标定纸面内的方块")
        xy = np.asarray(fit["board_top_center_mm"][:2], float)
        yaw = (float(fit.get("cube_yaw_deg", 0.0)) + 45.0) % 90.0 - 45.0     # 正方体每 90° 对称
        record.update(cube_board_mm=fit["board_top_center_mm"], cube_yaw_deg=yaw, position_bias=bias)
        obstacles = ag._scene_obstacles(raw, current, allow_adjacent_tabletop=True)
        steps, start_point, problems = choose_checked_path(xy, yaw, observation, profile, args.max_mm, board=board,
                                                           obstacles=obstacles, start=current)
        record["start_point_mm"] = start_point
        if steps is None:
            raise GraspPreflightError("找不到全程看得见方块的斜向接近路径，放弃，未动臂")
        params = servo_params(steps, reference_feature=reference, reference_bias=bias, gain=args.gain,
                              max_mm=args.max_mm, dwell_ms=args.dwell_ms, stop_before_end=args.stop_before_end)
        params["arm_s"] = int(len(steps) * 8 + params["final_iters"] * 3 + 60)
        stop = steps[-1 - args.stop_before_end]
        record.update(steps=steps, params=params, problems=problems)
        print("方块 %s mm、偏航 %.1f°；路径 %d 点，停在第 %d 点（后撤 %.1f mm、离纸 %.1f mm）" %
              (np.round(xy, 1).tolist(), yaw, len(steps), len(steps) - 1 - args.stop_before_end,
               stop["back_mm"], stop["height_mm"]))
        if problems:
            raise GraspPreflightError("规划检查未通过，未动臂：" + "；".join(problems))
        print("可见性、纸面扫掠、其他物块、目标方块（含 ±%.0f mm 修正范围）检查通过" % args.max_mm)
        if args.plan_only:
            record["status"] = "planned"
            return 0
        q0 = np.asarray(steps[0]["q"], float)
        runner.arm()
        try:
            runner.value("__import__('dummy_controller').robot_enable(True)")
            runner.move(q0, ag.OBSERVATION_MOTION_SPEED_DEG_S, "移到接近起点",
                        max_joint_delta_deg=110, max_j2_delta_deg=140, max_j3_delta_deg=140)
        finally:
            runner.lock()
        result = _board_call(port, "_ap_run(%r, %r, %r, %r)" % (params, color, args.speed, not args.close_test),
                             timeout_s=params["arm_s"] + 30)
        record["result"] = result
        print("闭环：%s，修正 %s mm，末点像素误差 %s，饱和 %s" %
              (result.get("status"), result.get("offset_mm"), result.get("final_err_px"), result.get("saturated")))
        if args.close_test and result.get("status") != "error":
            close_test_at_grasp(port, runner, ag, params, result, record, args.speed)
        after = np.asarray(ag._stable_joints(port), float)
        record["after_servo_joints"] = after.tolist()
        if result.get("status") == "error" or np.max(np.abs(after - q0)) > 3:
            raise GraspPreflightError("板端闭环异常或未退回起点（%s），停在原地等待人工处理" % result.get("error"))
        ag._validate_swept_path(after, observation, profile, board, "回主观察位")
        ag._validate_obstacle_path(after, observation, profile, board, obstacles, "回主观察位")
        runner.arm()
        try:
            runner.move(observation, ag.OBSERVATION_MOTION_SPEED_DEG_S, "回主观察位",
                        max_joint_delta_deg=110, max_j2_delta_deg=140, max_j3_delta_deg=140)
        finally:
            runner.lock()
        if args.close_test and record.get("closed"):
            _, fit_after, _ = locate_target(port, runner, ag, color, board)
            moved = np.asarray(fit_after["board_top_center_mm"][:2]) - xy
            record.update(cube_after_mm=fit_after["board_top_center_mm"],
                          cube_displacement_mm=np.round(moved, 2).tolist(),
                          cube_displacement_norm_mm=round(float(np.linalg.norm(moved)), 2))
            print("验收：闭合前方块 %s mm → 张开退回后 %s mm，位移 %s mm（%.2f mm；开环对照 5.5 mm）" %
                  (np.round(xy, 2).tolist(), np.round(fit_after["board_top_center_mm"][:2], 2).tolist(),
                   record["cube_displacement_mm"], record["cube_displacement_norm_mm"]))
        record["status"] = "completed"
    except BaseException as error:
        record.update(status="aborted", error="%s: %s" % (type(error).__name__, error))
        print("斜向接近停止：%s（夹爪保持当前状态，未自动开合）" % error)
        try:
            runner.lock()
        except Exception:
            pass
        raise
    finally:
        try:
            runner.stop_vision()
        except Exception:
            pass
        port.close()
        record["motion_commands_sent"] = runner.motion_count
        OUT.mkdir(parents=True, exist_ok=True)
        path = OUT / ("approach_%s.json" % time.strftime("%Y%m%d_%H%M%S"))
        path.write_text(json.dumps(record, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
        print("记录：", path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
