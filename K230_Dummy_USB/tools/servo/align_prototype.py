#!/usr/bin/env python3
"""后撤位视觉闭环对准原型（第一版：只对准，不下探、不夹取、不碰夹爪）。

    .venv-workbench/Scripts/python.exe tools/servo/align_prototype.py --color BLUE --execute I_UNDERSTAND_MOTION

为什么在“后撤位”对准（10-18 计算）：相机装在 J5 上朝前下方看，夹爪悬停在方块正上方 65 mm
时方块落在画面最下方、夹爪手指之间，越高越出画面，正上方不可观测。把 TCP 沿纸面 x 往回退
约 60 mm、同样 65 mm 高，方块正好在画面中上部，约 2 像素/mm。

流程：
1. 放行门与 grasp override 相同（操作者放行、纸面定位无暂停），在接管串口之前检查；
2. 起点须在主观察位；视觉锁定目标、拟合方块，抓取规划得到悬停位作 IK 初值；
3. 选后撤位：预测方块框须完整落在画面中上部 (120,40)–(280,140)；找不到（方块靠底座一侧）
   就放弃，不动臂；
4. 运动前检查：当前位 → 后撤位、后撤位 → 修正范围四角（±max_mm），都做纸面扫掠与
   物块（含目标块）避碰检查；
5. 以 10°/s 移到后撤位；板端内存里跑闭环（不写 SD）：先静止取 5 帧记录初始误差，再以
   小增益积分修正（回路总延迟约 160 ms），修正量限幅，连续 10 帧在容差内即收敛；
   超时 10 s 或连续 10 帧丢目标就停在原地；
6. 锁回授权，检查路径后回主观察位；记录写 build/servo_align/align_<时间>.json。
初始误差 = 现有“先看后动”定位误差（方块实际位置与估计位置之差，mm）。10-18 五位置实测一致约
(6.1, 1.6) mm、像素上方块总比预测高约 12 px；为区分“色块框口径偏差”与“标定真偏差”，
记录静止初始帧的实际色块框并与预测几何框逐边比较（summary.box_compare）。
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
for path in (ROOT, ROOT / "tools"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from tools.grasp.cube_localization import MODEL_PATH, CubeLocalizationError, fit_cube  # noqa: E402
from tools.grasp.grasp_planner import GraspPreflightError, load_board_transform, solve_position_ik  # noqa: E402
from tools.grasp.outcome_verification import projected_cube_bbox  # noqa: E402

OUT = ROOT / "build" / "servo_align"
TOOL = [0, 0, 125]
STANDOFF_HEIGHT_MM = 65.0             # TCP 高出方块顶面，与抓取悬停位相同
STANDOFF_OFFSETS_MM = [(dx, dy) for dx in (-60, -50, -70, -40, -80) for dy in (0, 10, -10, 20, -20)]
VIEW_REGION = (120, 40, 280, 140)     # 方块框须完整落在这里：避开画面下方夹爪/手指屏蔽区
START_TOLERANCE_DEG = 0.5

ALIGN = r'''
def _al_mul(m, v):
    return [m[0][0] * v[0] + m[0][1] * v[1], m[1][0] * v[0] + m[1][1] * v[1]]

def _al_servo(p, io):
    import math
    log = []
    off = [0.0, 0.0]
    roi = list(p['roi'])
    u0, v0 = p['desired']
    t0 = io.ticks_ms()
    init, miss, boxes, last_boxes = [], 0, [], []
    while len(init) < p['pre_frames']:
        hit = io.detect(roi)
        if hit is None:
            miss += 1
            if miss > p['max_miss']:
                return {'status': 'lost_initial', 'log': log}
            continue
        init.append((hit[0], hit[1]))
        boxes.append((hit[2], hit[3], hit[2] + hit[4], hit[3] + hit[5]))
        roi = io.track_roi(hit)
    e0 = [sum(h[0] for h in init) / len(init) - u0, sum(h[1] for h in init) / len(init) - v0]
    d0 = _al_mul(p['kinv'], e0)
    good, miss, status, saturated, frames = 0, 0, 'timeout', False, 0
    err = math.sqrt(e0[0] ** 2 + e0[1] ** 2)
    while io.ticks_diff(io.ticks_ms(), t0) < p['timeout_ms']:
        hit = io.detect(roi)
        t = io.ticks_diff(io.ticks_ms(), t0)
        if hit is None:
            miss += 1
            if miss > p['max_miss']:
                status = 'lost'
                break
            continue
        miss = 0
        frames += 1
        roi = io.track_roi(hit)
        last_boxes = (last_boxes + [(hit[2], hit[3], hit[2] + hit[4], hit[3] + hit[5])])[-5:]
        e = [hit[0] - u0, hit[1] - v0]
        err = math.sqrt(e[0] ** 2 + e[1] ** 2)
        log.append((t, round(hit[0], 2), round(hit[1], 2), round(off[0], 3), round(off[1], 3)))
        good = good + 1 if err <= p['tol_px'] else 0
        if good >= p['settle']:
            status = 'converged'
            break
        d = _al_mul(p['kinv'], e)
        off = [off[0] + p['gain'] * d[0], off[1] + p['gain'] * d[1]]
        norm = math.sqrt(off[0] ** 2 + off[1] ** 2)
        if norm > p['max_mm']:
            off = [off[0] * p['max_mm'] / norm, off[1] * p['max_mm'] / norm]
            saturated = True
        q = [p['q_s'][i] + p['jq'][i][0] * off[0] + p['jq'][i][1] * off[1] for i in range(6)]
        io.move(q)
    mean_box = lambda bs: [sum(b[k] for b in bs) / len(bs) for k in range(4)] if bs else None
    return {'status': status, 'e0_px': e0, 'd0_mm': d0, 'offset_mm': off, 'final_err_px': err,
            'initial_box': mean_box(boxes), 'final_box': mean_box(last_boxes),
            'frames': frames, 'elapsed_ms': io.ticks_diff(io.ticks_ms(), t0), 'saturated': saturated,
            'log': log}
'''

BOARD_IO = r'''
class _AlIO:
    def __init__(self, color):
        import time
        self.time = time
        self.dc, self.c, self.api = _vs_api()
        self.color = color
        self.s = _vs_sensor()

    def ticks_ms(self):
        return self.time.ticks_ms()

    def ticks_diff(self, a, b):
        return self.time.ticks_diff(a, b)

    def detect(self, roi):
        from media.sensor import CAM_CHN_ID_2
        img = self.s.snapshot(chn=CAM_CHN_ID_2, timeout=1500)
        hit = _vs_blob(img, self.color, tuple(roi))
        if hit is None:
            return None
        # 用外接框中心（与电脑端投影的方块框中心同一口径），而非像素质心
        return (hit[2] + hit[4] / 2, hit[3] + hit[5] / 2) + tuple(hit[2:])

    def track_roi(self, hit):
        return _vs_track_roi(hit)

    def move(self, q):
        self.api.move_j(*q)

    def close(self):
        _vs_close(self.s)

def _al_run(p, color, speed):
    io = _AlIO(color)
    io.c.arm_motion('I_UNDERSTAND_MOTION', int(p['timeout_ms'] / 1000) + 30)
    try:
        io.api.set_joint_speed(speed)
        return _al_servo(p, io)
    finally:
        io.c.disarm()
        io.close()
'''


def bbox_center(box):
    return np.array([(box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0])


def inside_view(box, region=VIEW_REGION):
    return (box is not None and box[0] >= region[0] and box[1] >= region[1] and
            box[2] <= region[2] and box[3] <= region[3])


def _tcp_base(board, xy, offset, height):
    return (board @ [xy[0] + offset[0], xy[1] + offset[1], -(25.0 + height), 1])[:3]


def choose_standoff(cube_xy, yaw_deg, seed_q, *, board=None, model_path=MODEL_PATH):
    """找方块框完整落在画面中上部的后撤位；找不到返回 None（如方块靠底座一侧）。"""
    board = load_board_transform() if board is None else board
    for offset in STANDOFF_OFFSETS_MM:
        try:
            q = solve_position_ik(_tcp_base(board, cube_xy, offset, STANDOFF_HEIGHT_MM), seed_q, TOOL)["joints_deg"]
        except (GraspPreflightError, ValueError):
            continue
        box = projected_cube_bbox(cube_xy, q, yaw_deg=yaw_deg, model_path=model_path)
        if inside_view(box):
            return {"q": list(map(float, q)), "offset_mm": list(offset), "height_mm": STANDOFF_HEIGHT_MM,
                    "predicted_bbox": [float(v) for v in box], "desired_px": bbox_center(box).tolist()}
    return None


def jacobians(cube_xy, yaw_deg, standoff, *, board=None, model_path=MODEL_PATH, step_mm=1.0):
    """jq：TCP 沿纸面 x/y 平移 1 mm 的关节变化（6×2）；jimg：同样平移时方块框中心的像素变化（2×2）；
    kinv = -jimg⁻¹：像素误差 → 需要的 TCP 修正（mm），闭环用它。
    jcube：TCP 不动、方块沿纸面 x/y 移 1 mm 时的像素变化；kcube = jcube⁻¹ 把初始像素误差换算成
    方块实际相对估计位置的偏差。两者不相等：位置 IK 让 J1 转动时相机朝向也跟着转（实测约差 14%）。"""
    board = load_board_transform() if board is None else board
    q_s = np.asarray(standoff["q"], float)
    jq, jimg = np.zeros((6, 2)), np.zeros((2, 2))
    for axis in (0, 1):
        qs, cs = [], []
        for sign in (1, -1):
            offset = np.asarray(standoff["offset_mm"], float)
            offset[axis] += sign * step_mm
            q = np.asarray(solve_position_ik(_tcp_base(board, cube_xy, offset, standoff["height_mm"]),
                                             q_s, TOOL)["joints_deg"], float)
            qs.append(q)
            cs.append(bbox_center(projected_cube_bbox(cube_xy, q, yaw_deg=yaw_deg, model_path=model_path)))
        jq[:, axis] = (qs[0] - qs[1]) / (2 * step_mm)
        jimg[:, axis] = (cs[0] - cs[1]) / (2 * step_mm)
    jcube = np.zeros((2, 2))
    for axis in (0, 1):
        shift = np.zeros(2)
        shift[axis] = step_mm
        plus = bbox_center(projected_cube_bbox(np.asarray(cube_xy) + shift, q_s, yaw_deg=yaw_deg, model_path=model_path))
        minus = bbox_center(projected_cube_bbox(np.asarray(cube_xy) - shift, q_s, yaw_deg=yaw_deg, model_path=model_path))
        jcube[:, axis] = (plus - minus) / (2 * step_mm)
    return {"jq": jq.tolist(), "jimg": jimg.tolist(), "kinv": (-np.linalg.inv(jimg)).tolist(),
            "jcube": jcube.tolist(), "kcube": np.linalg.inv(jcube).tolist()}


def servo_params(standoff, jac, *, gain=.08, max_mm=8.0, tol_px=1.5, settle=10,
                 timeout_ms=10000, pre_frames=5, max_miss=10):
    box = standoff["predicted_bbox"]
    w, h = box[2] - box[0], box[3] - box[1]
    roi = [max(0, box[0] - w), max(8, box[1] - h), min(400, box[2] + w), min(240, box[3] + h)]
    return {"q_s": standoff["q"], "jq": jac["jq"], "kinv": jac["kinv"], "desired": standoff["desired_px"],
            "gain": gain, "max_mm": max_mm, "tol_px": tol_px, "settle": settle, "timeout_ms": timeout_ms,
            "pre_frames": pre_frames, "max_miss": max_miss,
            "roi": [int(roi[0]), int(roi[1]), int(roi[2] - roi[0]), int(roi[3] - roi[1])]}


def correction_corners(standoff, jac, max_mm):
    q_s, jq = np.asarray(standoff["q"], float), np.asarray(jac["jq"], float)
    return [q_s + jq @ [sx * max_mm, sy * max_mm] for sx in (1, -1) for sy in (1, -1)]


def summarize(result, jac, standoff):
    jimg = np.asarray(jac["jimg"], float)
    px_per_mm = float(np.mean(np.linalg.svd(np.asarray(jac["jcube"], float), compute_uv=False)))
    out = {"status": result.get("status"), "standoff_offset_mm": standoff["offset_mm"],
           "px_per_mm": round(px_per_mm, 2)}
    if "e0_px" in result:
        # 初始误差按“方块移动”的雅可比换算（板端 d0_mm 是按 TCP 雅可比的修正量，仅供闭环）
        d0 = np.asarray(jac["kcube"], float) @ np.asarray(result["e0_px"], float)
        out.update(initial_error_px=[round(v, 2) for v in result["e0_px"]],
                   initial_error_mm=[round(v, 2) for v in d0.tolist()],
                   initial_error_norm_mm=round(float(np.linalg.norm(d0)), 2),
                   final_error_px=round(float(result["final_err_px"]), 2),
                   final_error_mm=round(float(result["final_err_px"]) / px_per_mm, 2),
                   final_offset_mm=[round(v, 2) for v in result["offset_mm"]],
                   frames=result["frames"], elapsed_s=round(result["elapsed_ms"] / 1000, 2),
                   saturated=result["saturated"])
    if result.get("initial_box"):
        out["box_compare"] = compare_boxes(result["initial_box"], standoff["predicted_bbox"])
    if result.get("final_box"):
        out["final_box_size_px"] = [round(result["final_box"][2] - result["final_box"][0], 1),
                                    round(result["final_box"][3] - result["final_box"][1], 1)]
    return out


def compare_boxes(observed, predicted):
    """后撤位静止时实际色块框 vs 预测几何框：尺寸比与四边差（像素，实际 − 预测）。
    宽对得上、高明显偏小且下边上移 → 暗侧面被阈值裁掉（测量口径偏差）；
    尺寸都对得上、整体平移 → 标定或定位的真偏差。"""
    o, q = np.asarray(observed, float), np.asarray(predicted, float)
    size_o, size_q = o[2:] - o[:2], q[2:] - q[:2]
    return {"observed_box": np.round(o, 1).tolist(), "predicted_box": np.round(q, 1).tolist(),
            "width_ratio": round(float(size_o[0] / size_q[0]), 3),
            "height_ratio": round(float(size_o[1] / size_q[1]), 3),
            "edge_delta_px": {"left": round(float(o[0] - q[0]), 1), "top": round(float(o[1] - q[1]), 1),
                              "right": round(float(o[2] - q[2]), 1), "bottom": round(float(o[3] - q[3]), 1)},
            "center_delta_px": np.round((o[:2] + o[2:]) / 2 - (q[:2] + q[2:]) / 2, 1).tolist()}


def _board_call(port, call, timeout_s):
    from tools.nn.fast_upload import RawRepl
    from tools.servo.feasibility import COMMON

    repl = RawRepl(port)
    repl.enter()
    try:
        repl.exec(COMMON + ALIGN + BOARD_IO)
        old = repl._result
        repl._result = lambda timeout: old(max(timeout, timeout_s))
        out = repl.exec("print('AL=' + repr(%s))" % call)
    finally:
        repl.exit()
    match = re.search(r"AL=(.*)", out, re.S)
    if not match:
        raise RuntimeError("板端没有返回结果：%r" % out[-400:])
    return ast.literal_eval(match.group(1).strip())


def check_route(start, goal, profile, board, obstacles, label):
    from tools.grasp import auto_grasp as ag

    ag._validate_swept_path(start, goal, profile, board, label)
    ag._validate_obstacle_path(start, goal, profile, board, obstacles, label)


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf8")
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--color", default="BLUE")
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--execute", default="", help="会动臂：须填 I_UNDERSTAND_MOTION")
    parser.add_argument("--gain", type=float, default=.08,
                        help="积分增益；10-18 实测 0.15 超调 33～60%%（回路延迟约 5～6 帧），0.08 无饱和")
    parser.add_argument("--max-mm", type=float, default=8.0)
    parser.add_argument("--tol-px", type=float, default=1.5)
    parser.add_argument("--speed", type=float, default=5.0, help="闭环修正时的关节速度 °/s")
    args = parser.parse_args(argv)
    if args.execute != "I_UNDERSTAND_MOTION":
        parser.error("对准原型会动臂：须 --execute I_UNDERSTAND_MOTION")
    if not 0 < args.gain <= .3 or not 0 < args.max_mm <= 10 or not 0 < args.speed <= 10:
        parser.error("增益 ≤ 0.3、修正限幅 ≤ 10 mm、速度 ≤ 10°/s")

    from tools.grasp import auto_grasp as ag

    # 与 grasp override 相同的放行门，接管串口之前检查
    ag.require_no_board_alignment_hold()
    profile = ag.require_operator_override_evidence()

    import serial
    from upload_canmv_files import BAUDRATE, enter_friendly_repl, prepare_hot_deploy

    color = args.color.upper()
    record = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "color": color, "status": "started",
              "mode": "operator_override_unverified", "gripper_commands": 0}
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
        runner.start_vision(color)
        raw = ag._collect(port, color, timeout_ms=8000)
        runner.stop_vision()
        if raw is None:
            raise GraspPreflightError("主观察位未锁定 %s" % color)
        fit = fit_cube(raw, raw["geometry"]["joints_deg"])
        if not fit["footprint_inside_board"]:
            raise GraspPreflightError("原型只处理标定纸面内的方块")
        xy, yaw = fit["board_top_center_mm"][:2], fit.get("cube_yaw_deg", 0.0)
        _, grasp = ag.make_plan(raw, current)
        standoff = choose_standoff(xy, yaw, grasp["pregrasp"]["joints_deg"], board=board)
        record.update(cube_board_mm=fit["board_top_center_mm"], cube_yaw_deg=yaw,
                      pregrasp_joints=grasp["pregrasp"]["joints_deg"], standoff=standoff)
        if standoff is None:
            raise GraspPreflightError("找不到能看清方块的后撤位（方块可能靠底座一侧），放弃，未动臂")
        jac = jacobians(xy, yaw, standoff, board=board)
        params = servo_params(standoff, jac, gain=args.gain, max_mm=args.max_mm, tol_px=args.tol_px)
        record.update(jacobians=jac, params=params)
        obstacles = ag._scene_obstacles(raw, current, allow_adjacent_tabletop=True)
        obstacles[(color, "target")] = np.asarray(fit["board_top_center_mm"]) + [0, 0, 12.5]
        q_s = np.asarray(standoff["q"], float)
        check_route(current, q_s, profile, board, obstacles, "移到后撤位")
        for corner in correction_corners(standoff, jac, args.max_mm):
            check_route(q_s, corner, profile, board, obstacles, "后撤位修正范围")
        print("后撤位 %s mm，预测方块框 %s，期望像素 %s；路径与修正范围检查通过" %
              (standoff["offset_mm"], np.round(standoff["predicted_bbox"]).tolist(),
               np.round(standoff["desired_px"], 1).tolist()))
        runner.arm()
        try:
            runner.value("__import__('dummy_controller').robot_enable(True)")
            runner.move(q_s, ag.OBSERVATION_MOTION_SPEED_DEG_S, "移到后撤位",
                        max_joint_delta_deg=110, max_j2_delta_deg=140, max_j3_delta_deg=140)
        finally:
            runner.lock()
        params["q_s"] = [float(v) for v in ag._stable_joints(port)]   # 以实测到位角为基准
        result = _board_call(port, "_al_run(%r, %r, %r)" % (params, color, args.speed),
                             timeout_s=int(params["timeout_ms"] / 1000) + 60)
        record["result"] = result
        record["summary"] = summarize(result, jac, standoff)
        print(json.dumps(record["summary"], ensure_ascii=False, indent=1))
        after = np.asarray(ag._stable_joints(port), float)
        record["after_servo_joints"] = after.tolist()
        check_route(after, observation, profile, board, obstacles, "回主观察位")
        runner.arm()
        try:
            runner.move(observation, ag.OBSERVATION_MOTION_SPEED_DEG_S, "回主观察位",
                        max_joint_delta_deg=110, max_j2_delta_deg=140, max_j3_delta_deg=140)
        finally:
            runner.lock()
        record["status"] = "completed"
    except BaseException as error:
        record.update(status="aborted", error="%s: %s" % (type(error).__name__, error))
        print("对准原型停止：%s" % error)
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
        path = OUT / ("align_%s.json" % time.strftime("%Y%m%d_%H%M%S"))
        path.write_text(json.dumps(record, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
        print("记录：", path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
