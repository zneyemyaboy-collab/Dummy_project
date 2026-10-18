#!/usr/bin/env python3
"""斜向接近、一路视觉闭环到夹取位（第一版实机：只接近、不闭合夹爪）。

    .venv-workbench/Scripts/python.exe tools/servo/approach_servo.py --color RED --plan-only      # 只规划与检查，不动臂
    .venv-workbench/Scripts/python.exe tools/servo/approach_servo.py --color RED --stop-before-end 3 --execute I_UNDERSTAND_MOTION

10-18：夹取高度时相机能同时看到两指尖与方块顶面，夹爪越低方块越进画面。因此不再“悬停 → 闭眼垂直下探”，
而是 TCP 从“沿纸面 x 后撤 back0、离纸 h0”沿斜线到“后撤 slide、离纸 h1（夹取高度）”，再水平推进到夹取位，
全程看着方块修正。夹取高度时两指沿纸面 y 分开，方块只能从正前方（纸面 −x 侧）滑进两指之间。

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

TOOL = [0, 0, 125]
STEP_MM = 5.0
GRASP_TCP_HEIGHT_MM = 28.0
FINGER_GAP_X = (88.0, 288.0)          # 两指尖在画面中的内侧范围（与夹爪手指遮挡区一致）
MIN_VISIBLE_HEIGHT_PX = 30.0         # 方块下部可以出画面，但画面内至少留这么高
START_CANDIDATES = [(60, 65), (50, 65), (50, 58), (45, 55), (70, 65), (40, 50)]   # (back0, h0) 依次试
OUT = ROOT / "build" / "servo_approach"
REFERENCE_PATH = ROOT / "calibration_data" / "results" / "approach_servo_reference.json"
START_TOLERANCE_DEG = 0.5


def _tcp_board(cube_xy, back_mm, height_mm):
    return np.array([cube_xy[0] - back_mm, cube_xy[1], -height_mm])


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


def plan_path(cube_xy, yaw_deg, seed, *, board=None, model=None, **path_kw):
    board = load_board_transform() if board is None else board
    cube_xy = np.asarray(cube_xy, float)
    steps, q_prev = [], np.asarray(seed, float)
    for back, height in path_points(**path_kw):
        def ik(offset):
            p = (board @ [*(_tcp_board(cube_xy, back, height)[:2] + offset), -height, 1])[:3]
            return np.asarray(solve_position_ik(p, q_prev, TOOL)["joints_deg"], float)

        q = ik(np.zeros(2))
        box = _box(cube_xy, yaw_deg, q, model)
        jq, jfeat = np.zeros((6, 2)), np.zeros((2, 2))
        for axis in (0, 1):
            e = np.zeros(2)
            e[axis] = 1.0
            jq[:, axis] = (ik(e) - ik(-e)) / 2.0
            # 方块相对 TCP 平移 1 mm 的特征变化（TCP 不动、方块动）
            jfeat[:, axis] = (feature(_box(cube_xy + e, yaw_deg, q, model)) -
                              feature(_box(cube_xy - e, yaw_deg, q, model))) / 2.0
        steps.append({"back_mm": float(back), "height_mm": float(height), "q": q.tolist(),
                      "box": box.tolist(), "feature": feature(box).tolist(), "jq": jq.tolist(),
                      "jfeat": jfeat.tolist(), "jfeat_inv": np.linalg.inv(jfeat).tolist()})
        q_prev = q
    return steps


def check_visibility(steps):
    problems = []
    for i, s in enumerate(steps):
        x0, y0, x1, y1 = s["box"]
        if not np.isfinite(s["box"]).all() or y0 < 2 or x0 < 2 or x1 > 398 or y1 - y0 < MIN_VISIBLE_HEIGHT_PX:
            problems.append((i, "方块框出画面 %s" % np.round(s["box"]).tolist()))
        elif x0 < FINGER_GAP_X[0] or x1 > FINGER_GAP_X[1]:
            problems.append((i, "方块框伸到手指区域 %s" % np.round(s["box"]).tolist()))
    return problems


def choose_path(cube_xy, yaw_deg, seed, *, board=None, model=None):
    """依次试 START_CANDIDATES 的起点，返回第一条全程可见的路径 (steps, (back0, h0))；都不行返回 (None, None)。"""
    for back0, h0 in START_CANDIDATES:
        try:
            steps = plan_path(cube_xy, yaw_deg, seed, board=board, model=model, back0=back0, h0=h0)
        except (GraspPreflightError, ValueError):
            continue
        if not check_visibility(steps):
            return steps, (back0, h0)
    return None, None


def check_target_clearance(qs, profile, cube_xy, yaw_deg, *, board=None, margin_mm=1.0, step_deg=.1):
    """沿关节路径逐点检查夹爪各部件与目标方块不相交；返回 (是否安全, 第一处冲突)。"""
    from tools.grasp import auto_grasp as ag

    board = load_board_transform() if board is None else board
    frame = ag.board_transform(board.tolist())
    a = np.radians(yaw_deg)
    half_xy = 12.5 * (abs(np.cos(a)) + abs(np.sin(a))) + margin_mm
    cube_center = [cube_xy[0], cube_xy[1], -12.5]
    cube_half = [half_xy, half_xy, 12.5 + margin_mm]
    previous = np.asarray(qs[0], float)
    for index, goal in enumerate(qs):
        goal = np.asarray(goal, float)
        count = max(1, int(np.ceil(np.max(np.abs(goal - previous)) / step_deg)))
        for q in np.linspace(previous, goal, count + 1):
            pose = forward_kinematics(q)
            for component in profile["components"]:
                center, rotation, half = ag._box_in_board(component, pose, frame)
                if ag._boxes_intersect(center, rotation, half, cube_center, cube_half):
                    return False, {"step": index, "component": component["name"], "joints": q.tolist()}
        previous = goal
    return True, None


ALIGN = r'''
def _ap_servo(p, io):
    import math
    log = []
    off = [0.0, 0.0]
    lost, status, saturated = 0, 'completed', False
    n = len(p['q'])
    for k in range(n):
        q = [p['q'][k][i] + p['jq'][k][i][0] * off[0] + p['jq'][k][i][1] * off[1] for i in range(6)]
        io.move(q)
        io.wait(p['dwell_ms'])
        hit = io.detect(p['roi'][k])
        target = p['feature'][k]
        if hit is None:
            lost += 1
            log.append((k, None, None, round(off[0], 3), round(off[1], 3)))
            if lost > p['max_lost']:
                status = 'lost'
                break
            continue
        lost = 0
        e = [hit[0] - target[0], hit[1] - target[1]]
        inv = p['jfeat_inv'][k]
        r = [inv[0][0] * e[0] + inv[0][1] * e[1], inv[1][0] * e[0] + inv[1][1] * e[1]]
        off = [off[0] + p['gain'] * r[0], off[1] + p['gain'] * r[1]]
        norm = math.sqrt(off[0] ** 2 + off[1] ** 2)
        if norm > p['max_mm']:
            off = [off[0] * p['max_mm'] / norm, off[1] * p['max_mm'] / norm]
            saturated = True
        log.append((k, round(e[0], 2), round(e[1], 2), round(off[0], 3), round(off[1], 3)))
        if k >= n - 1 - p.get('stop_before_end', 0):
            break
    # 末点收敛：停在最后一点反复看、反复修，直到特征误差连续在容差内（参考帧在这里起决定作用）
    good, err = 0, None
    if status == 'completed':
        for j in range(p['final_iters']):
            q = [p['q'][k][i] + p['jq'][k][i][0] * off[0] + p['jq'][k][i][1] * off[1] for i in range(6)]
            io.move(q)
            io.wait(p['dwell_ms'])
            hit = io.detect(p['roi'][k])
            if hit is None:
                lost += 1
                if lost > p['max_lost']:
                    status = 'lost'
                    break
                continue
            target = p['feature'][k]
            e = [hit[0] - target[0], hit[1] - target[1]]
            err = math.sqrt(e[0] ** 2 + e[1] ** 2)
            log.append((k, round(e[0], 2), round(e[1], 2), round(off[0], 3), round(off[1], 3)))
            good = good + 1 if err <= p['tol_px'] else 0
            if good >= p['settle']:
                break
            inv = p['jfeat_inv'][k]
            r = [inv[0][0] * e[0] + inv[0][1] * e[1], inv[1][0] * e[0] + inv[1][1] * e[1]]
            off = [off[0] + p['gain'] * r[0], off[1] + p['gain'] * r[1]]
            norm = math.sqrt(off[0] ** 2 + off[1] ** 2)
            if norm > p['max_mm']:
                off = [off[0] * p['max_mm'] / norm, off[1] * p['max_mm'] / norm]
                saturated = True
        if status == 'completed':
            status = 'converged' if good >= p['settle'] else 'not_converged'
    return {'status': status, 'offset_mm': off, 'saturated': saturated, 'log': log,
            'last_step': k, 'final_err_px': err}
'''


def servo_params(steps, *, reference_feature=None, blend_steps=4, gain=.5, max_mm=8.0, dwell_ms=250,
                 max_lost=3, roi_margin=1.0, stop_before_end=0, final_iters=20, tol_px=1.5, settle=3):
    """把规划打包成板端参数。reference_feature：夹住摆正方块时实拍的特征（末段目标，不依赖标定）。"""
    features = [list(s["feature"]) for s in steps]
    if reference_feature is not None:
        # 参考帧在夹取位拍；它与模型预测之差（相机模型误差 + 夹爪实际中线偏移）沿末段近似不变，
        # 在实际停点之前 blend_steps 个点内逐渐加满，停点（提前停时也一样）用完整平移
        shift = np.asarray(reference_feature, float) - np.asarray(steps[-1]["feature"], float)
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
    return {"q": [s["q"] for s in steps], "jq": [s["jq"] for s in steps], "jfeat_inv": [s["jfeat_inv"] for s in steps],
            "feature": features, "roi": rois, "gain": gain, "max_mm": max_mm, "dwell_ms": dwell_ms,
            "max_lost": max_lost, "stop_before_end": stop_before_end, "final_iters": final_iters,
            "tol_px": tol_px, "settle": settle}


class SimIO:
    """电脑端仿真：真实方块 = 估计 + true_offset；“真实相机”可带安装误差；观测有噪声。

    delay=0 对应板端“下发后停留 dwell_ms 等运动结束再取帧”；delay>0 模拟停留不够、拍到上一点的姿态。"""

    def __init__(self, cube_xy, yaw_deg, true_offset, *, mount_delta=None, delay=0, noise=.3, seed=0,
                 lose_after=None):
        self.true_xy = np.asarray(cube_xy, float) + np.asarray(true_offset, float)
        self.yaw, self.mount, self.noise = yaw_deg, mount_delta, noise
        self.history, self.delay = [], delay
        self.rng = np.random.default_rng(seed)
        self.moves, self.lose_after = [], lose_after

    def move(self, q):
        self.moves.append(list(q))
        self.history.append(list(q))

    def wait(self, ms):
        pass

    def detect(self, roi):
        if self.lose_after is not None and len(self.moves) > self.lose_after:
            return None
        q = self.history[max(0, len(self.history) - 1 - self.delay)]
        f = feature(_box(self.true_xy, self.yaw, q, mount_delta=self.mount))
        return tuple(f + self.rng.normal(0, self.noise, 2))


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


def simulate(cube_xy, yaw_deg, seed, true_offset, *, mount_delta=None, reference=True, **kw):
    """跑一遍仿真闭环，返回末点 TCP 相对真实方块的偏差与日志。"""
    steps = plan_path(cube_xy, yaw_deg, seed)
    ref = None
    if reference:
        # 参考帧：真实相机下“TCP 正对真实方块”时的特征——实机由夹住摆正方块实拍得到
        true_xy = np.asarray(cube_xy, float) + np.asarray(true_offset, float)
        board = load_board_transform()
        p = (board @ [true_xy[0], true_xy[1], -GRASP_TCP_HEIGHT_MM, 1])[:3]
        q_true = solve_position_ik(p, steps[-1]["q"], TOOL)["joints_deg"]
        ref = feature(_box(true_xy, yaw_deg, q_true, mount_delta=mount_delta))
    params = servo_params(steps, reference_feature=ref, **{k: v for k, v in kw.items()
                                                           if k in ("gain", "max_mm", "blend_steps")})
    io = SimIO(cube_xy, yaw_deg, true_offset, mount_delta=mount_delta,
               **{k: v for k, v in kw.items() if k in ("delay", "noise", "lose_after")})
    result = board_servo()(params, io)
    final = io.moves[-1] if io.moves else steps[0]["q"]
    result["final_tcp_error_mm"] = tcp_error_mm(final, io.true_xy)
    result["moves"] = io.moves
    return result, steps, params


def offset_corner_paths(steps, max_mm):
    """修正量取到限幅四角时整条路径的关节序列（闭环在任意一点修过头时手指的最坏位置）。"""
    out = []
    for sx in (1, -1):
        for sy in (1, -1):
            off = np.array([sx, sy]) * max_mm / np.sqrt(2)
            out.append([np.asarray(st["q"]) + np.asarray(st["jq"]) @ off for st in steps])
    return out


def check_plan(steps, profile, cube_xy, yaw_deg, max_mm, *, board=None, obstacles=None, start=None):
    """规划的全部安全检查；返回问题列表（空 = 通过）。"""
    from tools.grasp import auto_grasp as ag

    board = load_board_transform() if board is None else board
    problems = ["可见性：第 %d 点 %s" % item for item in check_visibility(steps)]
    qs = [np.asarray(st["q"], float) for st in steps]
    paths = [("标称路径", qs)] + [("修正四角 %d" % i, path)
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
        self.dc, self.c, self.api = _vs_api()
        self.color, self.speed, self.target = color, speed, None
        self.s = _vs_sensor() if camera else None

    def move(self, q):
        self.target = list(q)
        self.api.move_j(*q)

    def wait(self, ms):
        # 先等关节到位（J1～J5 0.3° 内；超时 = 最大角度差/速度 ×3 + 2 s），再停 ms 让相机跟上
        t0 = self.time.ticks_ms()
        q = self.api.joint_angles(True, 10)
        limit = 3000 * max(abs(q[i] - self.target[i]) for i in range(6)) / self.speed + 2000
        while max(abs(q[i] - self.target[i]) for i in range(5)) > .3:
            if self.time.ticks_diff(self.time.ticks_ms(), t0) > limit:
                raise RuntimeError('wait joints timeout')
            q = self.api.joint_angles(True, 10)
        self.time.sleep_ms(ms)

    def detect(self, roi):
        from media.sensor import CAM_CHN_ID_2
        img = self.s.snapshot(chn=CAM_CHN_ID_2, timeout=1500)
        hit = _vs_blob(img, self.color, tuple(roi))
        if hit is None:
            return None
        self.last_box = hit[2:6]
        # 与电脑端 feature() 同口径：左右沿中点 x、上沿 y
        return (hit[2] + hit[4] / 2, hit[3])

    def close(self):
        if self.s is not None:
            _vs_close(self.s)

def _ap_retreat(p, io, off, k):
    for j in range(k, -1, -1):
        io.move([p['q'][j][i] + p['jq'][j][i][0] * off[0] + p['jq'][j][i][1] * off[1] for i in range(6)])
        io.wait(0)

def _ap_run(p, color, speed, retreat=True):
    io = _ApIO(color, speed)
    io.c.arm_motion('I_UNDERSTAND_MOTION', p['arm_s'])
    res = None
    try:
        io.api.set_joint_speed(speed)
        res = _ap_servo(p, io)
        res['last_box'] = getattr(io, 'last_box', None)
        if retreat:
            _ap_retreat(p, io, res['offset_mm'], res['last_step'])
        res['retreated'] = retreat
        return res
    except Exception as error:
        return {'status': 'error', 'error': repr(error), 'partial': res}
    finally:
        io.c.disarm()
        io.close()

def _ap_back(p, off, k, speed):
    io = _ApIO(None, speed, camera=False)
    io.c.arm_motion('I_UNDERSTAND_MOTION', p['arm_s'])
    try:
        io.api.set_joint_speed(speed)
        _ap_retreat(p, io, off, k)
        return {'retreated': True}
    except Exception as error:
        return {'retreated': False, 'error': repr(error)}
    finally:
        io.c.disarm()
'''


def _board_call(port, call, timeout_s):
    from tools.nn.fast_upload import RawRepl
    from tools.servo.feasibility import COMMON

    repl = RawRepl(port)
    repl.enter()
    try:
        repl.exec(COMMON + ALIGN + BOARD_IO)
        old = repl._result
        repl._result = lambda timeout: old(max(timeout, timeout_s))
        out = repl.exec("print('AP=' + repr(%s))" % call)
    finally:
        repl.exit()
    match = re.search(r"AP=(.*)", out, re.S)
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
    parser.add_argument("--max-mm", type=float, default=8.0)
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
        steps, start_point = choose_path(xy, yaw, observation, board=board)
        record["start_point_mm"] = start_point
        if steps is None:
            raise GraspPreflightError("找不到全程看得见方块的斜向接近路径，放弃，未动臂")
        obstacles = ag._scene_obstacles(raw, current, allow_adjacent_tabletop=True)
        problems = check_plan(steps, profile, xy, yaw, args.max_mm, board=board, obstacles=obstacles,
                              start=current)
        params = servo_params(steps, reference_feature=reference, gain=args.gain, max_mm=args.max_mm,
                              dwell_ms=args.dwell_ms, stop_before_end=args.stop_before_end)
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
