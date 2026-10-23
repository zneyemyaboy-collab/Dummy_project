#!/usr/bin/env python3
"""拍斜向接近闭环的参考帧：夹爪在夹取位闭合、把方块夹正时，方块在画面里的顶面特征。

    .venv-workbench/Scripts/python.exe tools/servo/capture_reference.py --color RED --plan-only
    .venv-workbench/Scripts/python.exe tools/servo/capture_reference.py --color RED --execute I_UNDERSTAND_MOTION

相机与夹爪刚性相连（都在 J5 之后，只有 J6 转夹爪），J6 = 0 时“方块夹正”在画面里的位置与臂姿态无关，
拍一次就能当伺服末段目标，不依赖手眼标定。方块放在纸面上、方向摆正（偏航 ≤ 3°）。
1. 放行门同 grasp override；起点须在主观察位；定位与正式抓取同口径（含主观察位常量补偿）；
2. 规划悬停位与夹取位（make_plan），做与正式抓取相同的路径、抬升与其他物块检查；夹取位 J6 须在 0 ± 1°；
3. 夹爪未张开则先张开（2000 μs）→ 10°/s 到悬停位 → 10°/s 下到夹取位；
4. 张开状态拍 --frames 帧 → 闭合（GRASP_PULSE_US）→ 稳定后拍 --frames 帧 → 张开（2000 μs）；
5. 张开后 10°/s 抬回悬停位、回主观察位（方块留在纸面原处，不搬运）；
6. 写 build/servo_approach/reference_<时间>.json（feature = 闭合帧特征中位数，可直接给 approach_servo --reference）
   与两张 JPEG。任何异常都锁住并停在原地，不动夹爪。
"""

from __future__ import annotations

import argparse
import ast
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
for _path in (ROOT, ROOT / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

from tools.grasp.grasp_planner import GraspPreflightError, load_board_transform  # noqa: E402
from tools.servo import approach_servo as ap  # noqa: E402

OUT = ap.OUT
MAX_YAW_DEG = 3.0
MAX_J6_DEG = 1.0
OPEN_PULSE_US = 2000

CAPTURE = r'''
def _cr_capture(color, roi, n):
    from media.sensor import CAM_CHN_ID_2
    global _cr_jpeg
    s = _vs_sensor()
    hits = []
    try:
        img = None
        for i in range(n):
            img = s.snapshot(chn=CAM_CHN_ID_2, timeout=1500)
            hits.append(_vs_blob(img, color, tuple(roi)))
        _cr_jpeg = bytes(memoryview(img.compress(quality=95)))
        img = None
    finally:
        _vs_close(s)
    return {'hits': hits, 'size': len(_cr_jpeg)}
'''


def capture_roi(box, margin=.5):
    x0, y0, x1, y1 = box
    w, h = x1 - x0, y1 - y0
    rx0, ry0 = max(0, x0 - margin * w), max(0, y0 - margin * h)
    rx1, ry1 = min(400, x1 + margin * w), min(240, y1 + margin * h)
    return [int(rx0), int(ry0), int(rx1 - rx0), int(ry1 - ry0)]


def summarize_hits(hits):
    """板端色块 (cx, cy, x, y, w, h, pixels) → 特征（左右沿中点 x、上沿 y）中位数与离散度。"""
    good = [h for h in hits if h is not None]
    if not good:
        return None
    feats = np.array([(h[2] + h[4] / 2.0, h[3]) for h in good], float)
    boxes = np.array([(h[2], h[3], h[2] + h[4], h[3] + h[5]) for h in good], float)
    return {"feature": np.median(feats, axis=0).round(2).tolist(),
            "feature_spread_px": (feats.max(axis=0) - feats.min(axis=0)).round(2).tolist(),
            "box": np.median(boxes, axis=0).round(1).tolist(), "frames": len(good), "missed": len(hits) - len(good)}


def board_capture(port, color, roi, n, name, stem):
    from tools.nn.fast_upload import RawRepl
    from tools.servo.feasibility import COMMON
    from tools.servo.snap_frame import _call, fetch_bytes

    repl = RawRepl(port)
    repl.enter()
    try:
        repl.exec(COMMON + CAPTURE)
        out = ast.literal_eval(_call(repl, "_cr_capture(%r, %r, %d)" % (color, roi, n), "CR"))
        jpeg = fetch_bytes(repl, "_cr_jpeg", out["size"])
    finally:
        repl.exit()
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / ("%s_%s.jpg" % (stem, name))
    path.write_bytes(jpeg)
    summary = summarize_hits(out["hits"])
    return {"hits": out["hits"], "summary": summary, "jpeg": str(path)}


def set_gripper(runner, pulse, settle_s, label):
    grip = runner.value("__import__('local_gripper').set_pulse_us(%d)" % pulse)
    if grip.get("last_cli_pulse_us") != pulse or not grip.get("pwm_active"):
        raise GraspPreflightError("夹爪%s %d μs 未确认：%s" % (label, pulse, grip))
    time.sleep(settle_s)
    return grip


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf8")
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--color", default="RED")
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--frames", type=int, default=10)
    parser.add_argument("--execute", default="", help="会动臂、开合夹爪：须填 I_UNDERSTAND_MOTION")
    parser.add_argument("--plan-only", action="store_true", help="只定位、规划与检查，不动臂不动夹爪")
    # 斜向接近参考用张开帧特征，方块要摆正（默认 3°）；跟踪参考（track_servo）只用闭合帧，平行夹爪闭合会把
    # 方块推正，可放宽到 6°（10-23）
    parser.add_argument("--max-yaw", type=float, default=MAX_YAW_DEG, help="方块偏航上限 °（≤ 6）")
    args = parser.parse_args(argv)
    if not 0 < args.max_yaw <= 6:
        parser.error("--max-yaw 须在 0～6°")
    if not args.plan_only and args.execute != "I_UNDERSTAND_MOTION":
        parser.error("会动臂和开合夹爪：须 --execute I_UNDERSTAND_MOTION（或用 --plan-only）")
    if not 3 <= args.frames <= 30:
        parser.error("--frames 须在 3～30")

    from tools.grasp import auto_grasp as ag

    ag.require_no_board_alignment_hold()
    profile = ag.require_operator_override_evidence()

    import serial
    from upload_canmv_files import BAUDRATE, enter_friendly_repl, prepare_hot_deploy

    color = args.color.upper()
    stem = "reference_%s" % time.strftime("%Y%m%d_%H%M%S")
    record = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "color": color, "status": "started",
              "mode": "operator_override_unverified", "args": vars(args), "gripper_commands": []}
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
        if np.max(np.abs(current - observation)) > ap.START_TOLERANCE_DEG:
            raise GraspPreflightError("起点须在主观察位 %s 附近（当前 %s）" %
                                      (observation.tolist(), np.round(current, 2).tolist()))
        record["gripper_status_before"] = runner.value("__import__('local_gripper').status()")
        target, fit, bias = ap.locate_target(port, runner, ag, color, board)
        yaw = (float(fit.get("cube_yaw_deg", 0.0)) + 45.0) % 90.0 - 45.0     # 正方体每 90° 对称
        record.update(cube_board_mm=fit["board_top_center_mm"], cube_yaw_deg=yaw, position_bias=bias)
        if not fit["footprint_inside_board"]:
            raise GraspPreflightError("只处理标定纸面内的方块")
        if abs(yaw) > args.max_yaw:
            raise GraspPreflightError("方块偏航 %.1f°，请摆正（≤ %.0f°）" % (yaw, args.max_yaw))
        targets, plan = ag.make_plan(target, current)
        hover = np.asarray(plan["pregrasp"]["joints_deg"], float)
        grasp = np.asarray(plan["descent"][-1]["joints_deg"], float)
        if abs(grasp[5]) > MAX_J6_DEG:
            raise GraspPreflightError("夹取位 J6 = %.2f°，参考帧须 J6 = 0" % grasp[5])
        path = ag.validate_collision_path(plan, targets, current, profile)
        ag._lift_check(grasp, hover, profile, board)
        obstacles = ag._scene_obstacles(target, current, allow_adjacent_tabletop=True)
        ag._check_other_blocks(current, plan, profile, board, obstacles)
        xy = np.asarray(fit["board_top_center_mm"][:2], float)
        predicted = ap._box(xy, yaw, grasp)
        roi = capture_roi(predicted)
        record.update(hover_joints=hover.tolist(), grasp_joints=grasp.tolist(),
                      predicted_box=np.round(predicted, 1).tolist(), roi=roi,
                      predicted_feature=np.round(ap.feature(predicted), 2).tolist(),
                      collision_check={k: v for k, v in path.items() if not isinstance(v, (list, dict))})
        print("方块 %s mm、偏航 %.1f°（补偿 %s）；悬停位 %s；夹取位 %s；预测方块框 %s" %
              (np.round(xy, 1).tolist(), yaw, "已加" if bias.get("applied") else "未加",
               np.round(hover, 2).tolist(), np.round(grasp, 2).tolist(), np.round(predicted).tolist()))
        print("路径、抬升、其他物块检查通过")
        if args.plan_only:
            record["status"] = "planned"
            return 0

        runner.arm()
        try:
            runner.value("__import__('dummy_controller').robot_enable(True)")
            grip = record["gripper_status_before"]
            if grip.get("last_cli_pulse_us") != OPEN_PULSE_US or not grip.get("pwm_active"):
                record["gripper_commands"].append("open_before")
                set_gripper(runner, OPEN_PULSE_US, ag.GRIP_OPEN_SETTLE_S, "张开")
            runner.move(hover, ag.OBSERVATION_MOTION_SPEED_DEG_S, "移到悬停位",
                        max_joint_delta_deg=110, max_j2_delta_deg=140, max_j3_delta_deg=140)
            runner.move(grasp, ag.GRASP_MOTION_SPEED_DEG_S, "下到夹取位")
        finally:
            runner.lock()
        record["at_grasp_joints"] = ag._stable_joints(port).tolist()
        record["open"] = board_capture(port, color, roi, args.frames, "open", stem)
        runner.arm()
        try:
            record["gripper_commands"].append("close")
            set_gripper(runner, ag.GRASP_PULSE_US, ag.GRIP_CLOSE_SETTLE_S, "闭合")
        finally:
            runner.lock()
        record["closed"] = board_capture(port, color, roi, args.frames, "closed", stem)
        runner.arm()
        try:
            record["gripper_commands"].append("open_after")
            set_gripper(runner, OPEN_PULSE_US, ag.GRIP_OPEN_SETTLE_S, "张开")
            runner.move(hover, ag.GRASP_MOTION_SPEED_DEG_S, "张开后抬回悬停位")
        finally:
            runner.lock()
        after = np.asarray(ag._stable_joints(port), float)
        ag._validate_swept_path(after, observation, profile, board, "回主观察位")
        ag._validate_obstacle_path(after, observation, profile, board, obstacles, "回主观察位")
        runner.arm()
        try:
            runner.move(observation, ag.OBSERVATION_MOTION_SPEED_DEG_S, "回主观察位",
                        max_joint_delta_deg=110, max_j2_delta_deg=140, max_j3_delta_deg=140)
        finally:
            runner.lock()
        closed = record["closed"]["summary"]
        if closed is None:
            raise GraspPreflightError("闭合后没检测到方块，参考帧无效（臂已回主观察位）")
        record["feature"] = closed["feature"]
        record["status"] = "completed"
        for name in ("open", "closed"):
            s = record[name]["summary"]
            print("%s：特征 %s（波动 %s px，%s/%d 帧）框 %s  %s" % (
                "张开" if name == "open" else "闭合", s and s["feature"], s and s["feature_spread_px"],
                s and s["frames"], args.frames, s and s["box"], record[name]["jpeg"]))
        print("预测（模型）特征 %s；参考特征 = 闭合帧中位数 %s" % (record["predicted_feature"], record["feature"]))
    except BaseException as error:
        record.update(status="aborted", error="%s: %s" % (type(error).__name__, error))
        print("参考帧拍摄停止：%s（夹爪保持当前状态，未自动开合）" % error)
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
        out = OUT / (stem + ".json")
        out.write_text(json.dumps(record, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
        print("记录：", out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
