#!/usr/bin/env python3
"""视觉伺服可行性验证：在现有 K230 + Dummy V2 上实测闭环所需的几项硬件指标。

    .venv-workbench/Scripts/python.exe tools/servo/feasibility.py readonly [--color BLUE]
    .venv-workbench/Scripts/python.exe tools/servo/feasibility.py motion --execute I_UNDERSTAND_MOTION [--color BLUE]

背景（2026-10-18 读固件源码 dummy-ref-core-fw）：
* Fibre ``move_j`` 只改写目标关节角，固件 200 Hz 控制线程每 5 ms 把最新目标发给电机，
  新目标立即覆盖旧目标、不等到位 → 原理上支持连续小步下发；每次 move_j 按 jointSpeed
  重新分配各轴速度，使各轴同时到达；
* 使能状态下关节角只在主机查询（update_angle → CAN 查询 → 电机回包）后更新；
  现有 joint_angles() 每次查询后固定等 60 ms，单次读取 ≥ 60 ms。

readonly（只用相机与 USB 读取，不动臂、不写 SD 卡）：
  A1 关节读取：refresh 后等 0/5/10/20/30/60 ms 各读 30 次，看耗时与读数是否一致（静止时）；
  A2 视觉循环：chn2 400×240 RGB565 取帧 + 单色 find_blobs（全 ROI / 跟踪小 ROI）的帧率；
  A3 组合循环：取帧 + 小 ROI find_blobs + 读关节，作为板端闭环一拍的耗时上限参考。
motion（会动臂，需授权；只动 J1、幅度 ≤ 2°、速度 ≤ 10°/s，起点须在主观察位附近）：
  B1 阶跃响应：J1 +1° 单步，快速读关节看延迟/上升时间/超调，再回起点；
  B2 连续小步：以 10 Hz 下发 J1 正弦目标（±amp，周期 4 s），同时每帧记录方块像素中心与关节，
     离线求“下发 → 关节”跟随延迟、“关节 → 图像”延迟与运动中检测丢帧率；最后回起点。
所有板端代码经 raw-paste 在内存执行，不写文件；结果写 build/servo_feasibility/<时间>_<阶段>.json。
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

OUT = ROOT / "build" / "servo_feasibility"
MAX_AMPLITUDE_DEG = 2.0
MAX_SPEED_DEG_S = 10.0
START_TOLERANCE_DEG = 0.5

COMMON = r'''
def _vs_api():
    dc = __import__('dummy_controller')
    return dc, dc.get_controller(), dc.get_controller().robot_api()

try:
    _vs_lcd_on      # 重新粘贴不能清掉：保持中的相机开着 LCD，关闭时要据此释放显示
except NameError:
    _vs_lcd_on = False

def _vs_sensor(lcd=False, warmup=20):
    # lcd=True：与常规视觉同口径，chn0 YUV 由硬件直送 LCD 视频层（不经 CPU）
    global _vs_lcd_on
    release = globals().get('_hud_release')       # 伺服界面保持着相机时先释放（servo_hud）
    if release is not None:
        release()
    import config
    from media.sensor import Sensor, CAM_CHN_ID_2
    from media.media import MediaManager
    s = Sensor()
    s.reset()
    if config.ROTATE_180:
        s.set_hmirror(True)
        s.set_vflip(True)
    if lcd:
        from media.display import Display
        s.set_framesize(width=config.LCD_W, height=config.LCD_H)
        s.set_pixformat(Sensor.YUV420SP)
        Display.bind_layer(**s.bind_info(), layer=Display.LAYER_VIDEO1)
        _vs_lcd_on = True
        Display.init(Display.ST7701, width=config.LCD_W, height=config.LCD_H, to_ide=True, osd_num=4)
    s.set_framesize(width=config.PROC_W, height=config.PROC_H, chn=CAM_CHN_ID_2)
    s.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_2)
    MediaManager.init()
    s.run()
    s.auto_exposure(config.AUTO_EXPOSURE)
    for _ in range(warmup):            # warmup=0：调用方自己预热（伺服界面边预热边显示进度）
        s.snapshot(chn=CAM_CHN_ID_2, timeout=1500)
    return s

def _vs_close(s):
    global _vs_lcd_on
    from media.media import MediaManager
    try:
        s.stop()
    except Exception:
        pass
    if _vs_lcd_on:
        try:
            from media.display import Display
            Display.deinit()
        except Exception:
            pass
        _vs_lcd_on = False
    try:
        MediaManager.deinit()
    except Exception:
        pass
    __import__('gc').collect()

def _vs_blob(img, color, roi):
    import config
    blobs = img.find_blobs([config.COLOR_THRESHOLDS[color]], roi=roi,
                           pixels_threshold=config.PIXELS_THRESHOLD,
                           area_threshold=config.AREA_THRESHOLD, merge=False, margin=config.MARGIN)
    if not blobs:
        return None
    b = max(blobs, key=lambda x: x.pixels())
    return (b.cx(), b.cy(), b.x(), b.y(), b.w(), b.h(), b.pixels())

def _vs_track_roi(hit):
    import config
    x, y, w, h = hit[2], hit[3], hit[4], hit[5]
    x0 = max(0, x - w); y0 = max(config.DETECTION_ROI[1], y - h)
    x1 = min(config.PROC_W, x + 2 * w); y1 = min(config.PROC_H, y + 2 * h)
    return (x0, y0, x1 - x0, y1 - y0)
'''

READONLY = r'''
def _vs_readonly(color, waits, n, seconds):
    import time, config
    from media.sensor import CAM_CHN_ID_2
    dc, c, api = _vs_api()
    res = {'joint': {}, 'vision': {}, 'combined': {}}
    for w in waits:
        ts, qs = [], []
        for _ in range(n):
            a = time.ticks_us()
            q = api.joint_angles(True, w)
            ts.append(time.ticks_diff(time.ticks_us(), a))
            qs.append([round(v, 4) for v in q])
        res['joint'][w] = {'us': ts, 'q': qs}
    a = time.ticks_us()
    cached = api.joint_angles(False, 0)
    res['joint_cached_us'] = time.ticks_diff(time.ticks_us(), a)
    s = _vs_sensor()
    try:
        for mode in ('full', 'track'):
            frames, snap, blob, hits = 0, 0, 0, 0
            roi = config.DETECTION_ROI
            begin = time.ticks_ms()
            while time.ticks_diff(time.ticks_ms(), begin) < seconds * 1000:
                a = time.ticks_us()
                img = s.snapshot(chn=CAM_CHN_ID_2, timeout=1500)
                b0 = time.ticks_us()
                hit = _vs_blob(img, color, roi)
                b1 = time.ticks_us()
                snap += time.ticks_diff(b0, a); blob += time.ticks_diff(b1, b0); frames += 1
                if hit:
                    hits += 1
                    if mode == 'track':
                        roi = _vs_track_roi(hit)
                elif mode == 'track':
                    roi = config.DETECTION_ROI
                img = None
            elapsed = time.ticks_diff(time.ticks_ms(), begin)
            res['vision'][mode] = {'frames': frames, 'fps': round(frames * 1000 / elapsed, 2),
                                   'snap_ms': round(snap / frames / 1000, 2),
                                   'blob_ms': round(blob / frames / 1000, 2), 'hit_ratio': round(hits / frames, 3),
                                   'last_roi': roi}
        for w in (waits[0], 10, 60):
            frames, total, jt = 0, 0, 0
            roi = config.DETECTION_ROI
            begin = time.ticks_ms()
            while time.ticks_diff(time.ticks_ms(), begin) < seconds * 1000:
                a = time.ticks_us()
                img = s.snapshot(chn=CAM_CHN_ID_2, timeout=1500)
                hit = _vs_blob(img, color, roi)
                roi = _vs_track_roi(hit) if hit else config.DETECTION_ROI
                j0 = time.ticks_us()
                api.joint_angles(True, w)
                b = time.ticks_us()
                jt += time.ticks_diff(b, j0); total += time.ticks_diff(b, a); frames += 1
                img = None
            res['combined'][w] = {'frames': frames, 'hz': round(frames * 1e6 / total, 2),
                                  'joint_ms': round(jt / frames / 1000, 2),
                                  'loop_ms': round(total / frames / 1000, 2)}
    finally:
        _vs_close(s)
    return res
'''

MOTION = r'''
def _vs_wait_joints(api, target, timeout_ms, wait):
    import time
    begin = time.ticks_ms()
    q = api.joint_angles(True, wait)
    while time.ticks_diff(time.ticks_ms(), begin) < timeout_ms:
        if max(abs(q[i] - target[i]) for i in range(5)) <= .3:
            return q, True
        q = api.joint_angles(True, wait)
    return q, False

def _vs_motion(color, amp, period_s, rate_hz, duration_s, speed, wait):
    import time, math, config
    from media.sensor import CAM_CHN_ID_2
    dc, c, api = _vs_api()
    q0 = list(api.joint_angles(True, 60))
    res = {'q0': q0, 'step': [], 'cmd': [], 'joint': [], 'image': [], 'returned': None}
    s = _vs_sensor()
    c.arm_motion('I_UNDERSTAND_MOTION', int(duration_s + 60))
    try:
        api.set_joint_speed(speed)
        # B1 单步 +1°
        target = list(q0); target[0] = q0[0] + 1.0
        t0 = time.ticks_us()
        api.move_j(*target)
        res['step_cmd_us'] = time.ticks_diff(time.ticks_us(), t0)
        while time.ticks_diff(time.ticks_us(), t0) < 1500000:
            a = time.ticks_us()
            q = api.joint_angles(True, wait)
            res['step'].append((time.ticks_diff(a, t0), time.ticks_diff(time.ticks_us(), t0), round(q[0], 4)))
        api.move_j(*q0)
        _vs_wait_joints(api, q0, 8000, wait)
        # B2 连续小步正弦 + 运动中视觉
        roi = config.DETECTION_ROI
        t0 = time.ticks_us()
        next_cmd = 0
        dt_cmd = int(1e6 / rate_hz)
        while True:
            now = time.ticks_diff(time.ticks_us(), t0)
            if now > duration_s * 1e6:
                break
            if now >= next_cmd:
                j1 = q0[0] + amp * math.sin(2 * math.pi * now / 1e6 / period_s)
                target = list(q0); target[0] = j1
                a = time.ticks_diff(time.ticks_us(), t0)
                api.move_j(*target)
                res['cmd'].append((a, time.ticks_diff(time.ticks_us(), t0), round(j1, 4)))
                next_cmd += dt_cmd
            a = time.ticks_diff(time.ticks_us(), t0)
            img = s.snapshot(chn=CAM_CHN_ID_2, timeout=1500)
            b = time.ticks_diff(time.ticks_us(), t0)
            hit = _vs_blob(img, color, roi)
            roi = _vs_track_roi(hit) if hit else config.DETECTION_ROI
            res['image'].append((a, b, hit[0] if hit else None, hit[1] if hit else None,
                                 hit[6] if hit else 0))
            img = None
            a = time.ticks_diff(time.ticks_us(), t0)
            q = api.joint_angles(True, wait)
            res['joint'].append((a, time.ticks_diff(time.ticks_us(), t0), round(q[0], 4)))
        api.move_j(*q0)
        q, ok = _vs_wait_joints(api, q0, 10000, wait)
        res['returned'] = (ok, [round(v, 4) for v in q])
    finally:
        try:
            api.move_j(*q0)
        except Exception:
            pass
        c.disarm()
        _vs_close(s)
    return res
'''


def _board_call(port, code, call, timeout_s=120):
    from tools.nn.fast_upload import RawRepl

    repl = RawRepl(port)
    repl.enter()
    try:
        repl.exec(COMMON + code)
        old = repl._result

        def patient(timeout):              # board calls can exceed the default 60 s
            return old(max(timeout, timeout_s))
        repl._result = patient
        out = repl.exec("print('VS=' + repr(%s))" % call)
    finally:
        repl.exit()
    match = re.search(r"VS=(.*)", out, re.S)
    if not match:
        raise RuntimeError("板端没有返回结果：%r" % out[-400:])
    return ast.literal_eval(match.group(1).strip())


def summarize_readonly(res):
    joint = {}
    reference = np.asarray(res["joint"][max(res["joint"])]["q"], float)
    for w, data in sorted(res["joint"].items()):
        q = np.asarray(data["q"], float)
        joint[w] = {"mean_ms": round(float(np.mean(data["us"])) / 1000, 2),
                    "p95_ms": round(float(np.percentile(data["us"], 95)) / 1000, 2),
                    "max_spread_deg": round(float(np.max(q.max(0) - q.min(0))), 4),
                    "max_diff_vs_60ms_deg": round(float(np.max(np.abs(q.mean(0) - reference.mean(0)))), 4)}
    return {"joint_read": joint, "joint_cached_ms": round(res["joint_cached_us"] / 1000, 2),
            "vision": res["vision"], "combined": res["combined"]}


def summarize_motion(res):
    out = {"returned_to_start": res["returned"]}
    step = np.asarray(res["step"], float)
    if len(step):
        t = (step[:, 0] + step[:, 1]) / 2e3
        rel = step[:, 2] - res["q0"][0]
        moved = np.flatnonzero(np.abs(rel) > .02)
        reach = np.flatnonzero(rel >= .9)
        out["step"] = {"samples": len(step), "read_period_ms": round(float(np.mean(np.diff(t))), 1),
                       "first_motion_ms": round(float(t[moved[0]]), 1) if moved.size else None,
                       "reach_90pct_ms": round(float(t[reach[0]]), 1) if reach.size else None,
                       "peak_deg": round(float(rel.max()), 3)}
    cmd = np.asarray(res["cmd"], float)
    joint = np.asarray(res["joint"], float)
    image = res["image"]
    if len(cmd) and len(joint):
        tj = (joint[:, 0] + joint[:, 1]) / 2e6
        tc = cmd[:, 1] / 1e6
        best = None
        for lag in np.arange(0, .6, .005):
            pred = np.interp(tj - lag, tc, cmd[:, 2])
            err = float(np.sqrt(np.mean((joint[:, 2] - pred) ** 2)))
            if best is None or err < best[1]:
                best = (lag, err)
        out["command_to_joint"] = {"commands": len(cmd), "command_hz": round(len(cmd) / tc[-1], 1),
                                   "lag_ms": round(best[0] * 1000), "rms_after_lag_deg": round(best[1], 4),
                                   "joint_samples": len(joint),
                                   "joint_hz": round(len(joint) / tj[-1], 1)}
        hits = [(a, b, x) for a, b, x, y, n in image if x is not None]
        out["image"] = {"frames": len(image), "detect_ratio": round(len(hits) / max(1, len(image)), 3),
                        "fps": round(len(image) / (image[-1][1] / 1e6), 1) if image else None}
        if len(hits) > 20:
            ti = np.asarray([h[1] for h in hits], float) / 1e6
            px = np.asarray([h[2] for h in hits], float)
            best = None
            for lag in np.arange(-.2, .6, .005):
                j = np.interp(ti - lag, tj, joint[:, 2])
                design = np.c_[np.ones_like(j), j]
                coef, *_ = np.linalg.lstsq(design, px, rcond=None)
                err = float(np.sqrt(np.mean((design @ coef - px) ** 2)))
                if best is None or err < best[1]:
                    best = (lag, err, coef[1])
            out["joint_to_image"] = {"lag_ms": round(best[0] * 1000), "rms_px": round(best[1], 2),
                                     "px_per_deg_j1": round(float(best[2]), 2),
                                     "pixel_span_px": round(float(px.max() - px.min()), 1)}
    return out


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf8")
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("phase", choices=("readonly", "motion"))
    parser.add_argument("--color", default="BLUE")
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--execute", default="", help="motion 阶段必须填 I_UNDERSTAND_MOTION")
    parser.add_argument("--amp", type=float, default=2.0)
    parser.add_argument("--speed", type=float, default=10.0)
    parser.add_argument("--rate", type=float, default=10.0)
    parser.add_argument("--duration", type=float, default=12.0)
    parser.add_argument("--wait-ms", type=int, default=10, help="motion 阶段读关节时 refresh 后的等待")
    args = parser.parse_args(argv)
    if args.phase == "motion":
        if args.execute != "I_UNDERSTAND_MOTION":
            parser.error("motion 阶段会动臂：须 --execute I_UNDERSTAND_MOTION")
        if not 0 < args.amp <= MAX_AMPLITUDE_DEG or not 0 < args.speed <= MAX_SPEED_DEG_S:
            parser.error("幅度须 ≤ %.1f°、速度须 ≤ %.0f°/s" % (MAX_AMPLITUDE_DEG, MAX_SPEED_DEG_S))
        if not 1 <= args.rate <= 30 or not 2 <= args.duration <= 30:
            parser.error("下发频率 1～30 Hz、时长 2～30 s")

    import serial
    from tools.grasp import auto_grasp as ag
    from tools.grasp.grasp_planner import load_board_transform
    from upload_canmv_files import BAUDRATE, enter_friendly_repl, prepare_hot_deploy

    port = serial.Serial(port=None, baudrate=BAUDRATE, timeout=.2, write_timeout=60)
    port.dtr, port.rts, port.port = False, False, args.port
    port.open()
    stamp = time.strftime("%Y%m%d_%H%M%S")
    try:
        enter_friendly_repl(port)
        runner = ag.GraspRunner(port, emit=print)
        if runner.value("__import__('dummy_controller').get_controller().state") != "READY":
            raise SystemExit("Dummy 未就绪")
        prepare_hot_deploy(port, stop_vision=True)
        # 只读阶段不因关节超限拒绝（如电机失能下垂），但记录姿态与使能状态：
        # 固件失能时自己 200 Hz 刷新关节角，使能时只在主机查询后更新，读取耗时不可比。
        q = np.asarray(runner.value("__import__('dummy_controller').joint_angles(True,60)"), float)
        print("当前关节", np.round(q, 3).tolist())
        sagging = bool(q[1] < -75.25 or q[2] > 180.25)
        if args.phase == "motion" or not sagging:
            q = np.asarray(ag._stable_joints(port), float)
        if args.phase == "readonly":
            raw = _board_call(port, READONLY, "_vs_readonly(%r, (0, 5, 10, 20, 30, 60), 30, 6)" % args.color,
                              timeout_s=180)
            summary = summarize_readonly(raw)
            summary["start_joints"] = np.round(q, 3).tolist()
            summary["motors_sagging_disabled"] = sagging
        else:
            start = np.asarray(ag.BOARD_OBSERVATION_POSES[0], float)
            if np.max(np.abs(q - start)) > START_TOLERANCE_DEG:
                raise SystemExit("起点须在主观察位 %s 附近（当前 %s）" % (start.tolist(), np.round(q, 2).tolist()))
            profile = json.loads(ag.PROFILE_PATH.read_text(encoding="utf-8"))
            board = load_board_transform()
            for sign in (1, -1):
                end = q.copy()
                end[0] += sign * max(args.amp, 1.0)
                clearance = ag._board_clear_path(q, end, profile, board, 50)
            print("J1 ±%.1f° 扫掠离板净空 ≥ %.1f mm" % (max(args.amp, 1.0), clearance))
            call = "_vs_motion(%r, %r, 4.0, %r, %r, %r, %d)" % (
                args.color, args.amp, args.rate, args.duration, args.speed, args.wait_ms)
            raw = _board_call(port, MOTION, call, timeout_s=int(args.duration + 90))
            summary = summarize_motion(raw)
            final = np.asarray(ag._stable_joints(port), float)
            summary["final_joints"] = np.round(final, 3).tolist()
            summary["final_error_deg"] = round(float(np.max(np.abs(final - q))), 3)
    finally:
        port.close()
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / ("%s_%s.json" % (stamp, args.phase))
    path.write_text(json.dumps({"summary": summary, "raw": raw}, ensure_ascii=False, default=str),
                    encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=1, default=str))
    print("记录：", path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
