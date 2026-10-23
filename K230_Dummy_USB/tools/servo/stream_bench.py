#!/usr/bin/env python3
"""流式伺服实机验收（设计文档 FIRMWARE_STREAMING_SERVO_DESIGN.md §8 阶段 1）。

    .venv-workbench/Scripts/python.exe tools/servo/stream_bench.py readonly
    .venv-workbench/Scripts/python.exe tools/servo/stream_bench.py motion --execute I_UNDERSTAND_MOTION
    .venv-workbench/Scripts/python.exe tools/servo/stream_bench.py camlag --color BLUE --execute I_UNDERSTAND_MOTION

readonly（不动臂）：stream_state 往返耗时（对比 joint_angles）、使能后电机回包年龄、流式计数。
motion（只动 J1，起点须在主观察位；全程流式，最后点位模式回起点）：
  1. 跳变拒绝：保持中插一条 J1 +6° 的指令，主控应拒收、臂不动；
  2. 正弦台架：dummy_stream.bench_sine（J1 0→4°→0，0.5 Hz 两个周期，50 Hz 下发），按主控时间戳求“指令 → 实测”滞后；
  3. 看门狗：J1 以 5°/s 匀速走 0.4 s 后停止下发，主控应在 timeout 后自己减速停下并锁存“指令超时”。
camlag（只动 J1，须在主观察位画面里放一块方块）：J1 正弦 + 每帧检测方块，按主控时间戳求“关节 → 图像”滞后，
  即 track_servo 流式模式的 img_lag_ms。

板端代码经 raw-paste 在内存执行（不写 SD 卡），用板上已部署的 /sdcard/dummy_stream.py。
记录写 build/stream_bench/<时间>_<阶段>.json。判据见 CRITERIA。
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
for _path in (ROOT, ROOT / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

OUT = ROOT / "build" / "stream_bench"
START_TOLERANCE_DEG = 0.5
DEVICE_CLOCK_PERIOD = 1 << 32

# 设计文档 §8 阶段 1 验收标准
CRITERIA = {
    "state_rtt_p95_ms": 3.0,        # stream_state 单次往返
    "reply_age_max_ms": 10,         # 使能后电机回包年龄
    "sine_lag_ms": 40.0,            # 正弦“指令 → 实测”滞后（基线：move_j 连续下发 115 ms）
    "watchdog_extra_ms": 15.0,      # 停发后锁存时刻 − (最后一条指令 + timeout)
    "reject_motion_deg": .05,       # 跳变指令被拒后关节最大变动
}

MOTION_DEFAULTS = {
    "joint": 0, "timeout_ms": 100, "max_vel": 10.0, "max_acc": 30.0,
    "amp": 2.0, "freq": .5, "cycles": 2, "rate": 50,
    "reject_deg": 6.0, "wd_vel": 5.0, "wd_ramp_ms": 400, "wd_watch_ms": 700,
    "return_speed": 10.0, "arm_s": 90,
}

CAMLAG_DEFAULTS = {
    "joint": 0, "timeout_ms": 200, "max_vel": 10.0, "max_acc": 30.0,
    "amp": 2.0, "freq": .5, "cycles": 3, "return_speed": 10.0, "arm_s": 60,
}

BENCH = r'''
def _sb_ds():
    return __import__('dummy_stream')

def _sb_wait(api, target, timeout_ms):
    import time
    begin = time.ticks_ms()
    q = api.joint_angles(True, 10)
    while time.ticks_diff(time.ticks_ms(), begin) < timeout_ms:
        if max(abs(q[i] - target[i]) for i in range(5)) <= .3:
            return q, True
        q = api.joint_angles(True, 10)
    return q, False

def _sb_readonly(n):
    import time
    ds = _sb_ds()
    dc, c, api = _vs_api()
    res = {'rtt_us': [], 'age_ms': [], 'dev_us': [], 'ja_us': []}
    for _ in range(n):
        a = time.ticks_us()
        st = ds.read_state(api)
        res['rtt_us'].append(time.ticks_diff(time.ticks_us(), a))
        res['age_ms'].append(st.reply_age_ms)
        res['dev_us'].append(st.timestamp_us)
    for _ in range(10):
        a = time.ticks_us()
        api.joint_angles(True, 5)
        res['ja_us'].append(time.ticks_diff(time.ticks_us(), a))
    st = ds.read_state(api)
    res['joints'], res['enabled'], res['state'] = list(st.joints), st.enabled, st.state
    res['fault'], res['flags'], res['desc'] = st.fault, st.flags, st.describe()
    res['stats'] = ds.read_stats(api)
    return res

def _sb_reject(api, ds, p):
    import time
    j = p['joint']
    rows = []
    with ds.StreamSession(api, p['timeout_ms'], p['max_vel'], p['max_acc']) as s:
        q0 = list(s.last_state.joints)
        bad = list(q0)
        bad[j] += p['reject_deg']
        t0 = time.ticks_ms()
        k = 0
        while time.ticks_diff(time.ticks_ms(), t0) < 1500:
            st = s.exchange(bad if k == 10 else q0)
            rows.append((time.ticks_diff(time.ticks_ms(), t0), k == 10, st.rejected, st.state, st.fault,
                         st.joints[j], st.timestamp_us))
            k += 1
            time.sleep_ms(20)
    return {'q0': q0, 'rows': rows}

def _sb_watchdog(api, ds, p):
    import time
    j = p['joint']
    rows = []
    s = ds.StreamSession(api, p['timeout_ms'], p['max_vel'], p['max_acc'])
    with s:
        q0 = list(s.last_state.joints)
        last_q, last_dev = None, None
        t0 = time.ticks_ms()
        while True:
            e = time.ticks_diff(time.ticks_ms(), t0)
            if e > p['wd_ramp_ms']:
                break
            q = list(q0)
            v = [0.0] * 6
            q[j] = q0[j] + p['wd_vel'] * e / 1000.0
            v[j] = p['wd_vel']
            st = s.exchange(q, v)
            last_q, last_dev = q[j], st.timestamp_us
            rows.append(('cmd', e, st.timestamp_us, st.joints[j], st.state, st.fault))
            time.sleep_ms(20)
        t1 = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t1) < p['wd_watch_ms']:
            st = s.poll()
            rows.append(('poll', time.ticks_diff(time.ticks_ms(), t0), st.timestamp_us, st.joints[j], st.state,
                         st.fault))
            time.sleep_ms(5)
    return {'q0': q0, 'last_cmd_q': last_q, 'last_cmd_dev_us': last_dev, 'rows': rows,
            'end_state': s.last_state.describe()}

def _sb_motion(p):
    ds = _sb_ds()
    dc, c, api = _vs_api()
    st = ds.read_state(api)
    if not st.enabled:
        return {'error': 'Dummy 未使能'}
    q_start = list(st.joints)
    res = {'start': q_start}
    c.arm_motion('I_UNDERSTAND_MOTION', p['arm_s'])
    try:
        res['reject'] = _sb_reject(api, ds, p)
        res['sine'] = ds.bench_sine(api, p['joint'], p['amp'], p['freq'], p['cycles'], p['rate'],
                                    p['timeout_ms'], p['max_vel'], p['max_acc'])
        res['watchdog'] = _sb_watchdog(api, ds, p)
        res['stats'] = ds.read_stats(api)
    except Exception as error:
        res['error'] = repr(error)
    finally:
        try:
            api.set_joint_speed(p['return_speed'])
            api.move_j(*q_start)
            q, ok = _sb_wait(api, q_start, 15000)
            res['returned'] = (ok, [round(v, 4) for v in q])
        except Exception as error:
            res['return_error'] = repr(error)
        c.disarm()
    return res

def _sb_camlag(color, p):
    import time, math, config
    from media.sensor import CAM_CHN_ID_2
    ds = _sb_ds()
    dc, c, api = _vs_api()
    st = ds.read_state(api)
    if not st.enabled:
        return {'error': 'Dummy 未使能'}
    q0 = list(st.joints)
    j = p['joint']
    res = {'start': q0, 'frames': [], 'joints': []}
    s = _vs_sensor()
    c.arm_motion('I_UNDERSTAND_MOTION', p['arm_s'])
    try:
        omega = 2.0 * math.pi * p['freq']
        roi = config.DETECTION_ROI
        with ds.StreamSession(api, p['timeout_ms'], p['max_vel'], p['max_acc']) as ss:
            res['joints'].append((ss.last_state.timestamp_us, ss.last_state.joints[j]))
            t0 = time.ticks_us()
            while True:
                img = s.snapshot(chn=CAM_CHN_ID_2, timeout=1500)
                ts = time.ticks_us()
                hit = _vs_blob(img, color, roi)
                roi = _vs_track_roi(hit) if hit else config.DETECTION_ROI
                img = None
                e = time.ticks_diff(time.ticks_us(), t0) / 1e6
                if e > p['cycles'] / p['freq']:
                    break
                q = list(q0)
                v = [0.0] * 6
                q[j] = q0[j] + p['amp'] * (1.0 - math.cos(omega * e))
                v[j] = p['amp'] * omega * math.sin(omega * e)
                tx = time.ticks_us()
                st = ss.exchange(q, v)
                ty = time.ticks_us()
                res['joints'].append((st.timestamp_us, st.joints[j]))
                # 帧取回时刻换到主控时钟：状态时间戳 − 检测耗时 − 半个往返
                back = time.ticks_diff(tx, ts) + time.ticks_diff(ty, tx) // 2
                res['frames'].append((st.timestamp_us, back, hit[0] if hit else None, hit[1] if hit else None,
                                      hit[4] if hit else None, hit[6] if hit else 0))
                if st.halted:
                    res['halted'] = st.describe()
                    break
            for _ in range(20):
                st = ss.exchange(q0)
                res['joints'].append((st.timestamp_us, st.joints[j]))
                time.sleep_ms(20)
    except Exception as error:
        res['error'] = repr(error)
    finally:
        _vs_close(s)
        try:
            api.set_joint_speed(p['return_speed'])
            api.move_j(*q0)
            q, ok = _sb_wait(api, q0, 15000)
            res['returned'] = (ok, [round(v, 4) for v in q])
        except Exception as error:
            res['return_error'] = repr(error)
        c.disarm()
    return res
'''


# ---------------------------------------------------------------- 电脑端分析（纯函数，有单元测试）
def unwrap_device(values):
    """主控 32 位微秒时间戳展开成单调序列（相邻差按有符号 32 位解释）。"""
    out = []
    total = None
    last = None
    for raw in values:
        raw = int(raw) & (DEVICE_CLOCK_PERIOD - 1)
        if last is None:
            total = raw
        else:
            delta = (raw - last) & (DEVICE_CLOCK_PERIOD - 1)
            if delta >= DEVICE_CLOCK_PERIOD // 2:
                delta -= DEVICE_CLOCK_PERIOD
            total += delta
        last = raw
        out.append(total)
    return np.asarray(out, dtype=np.int64)


def best_lag(t_meas, y_meas, t_ref, y_ref, lags_ms):
    """y_meas(t) ≈ y_ref(t − τ)：在 lags_ms 里找 RMS 最小的 τ。时间单位 µs。"""
    best = None
    for lag in lags_ms:
        pred = np.interp(t_meas - lag * 1000.0, t_ref, y_ref)
        rms = float(np.sqrt(np.mean((y_meas - pred) ** 2)))
        if best is None or rms < best[1]:
            best = (float(lag), rms)
    return best


def analyze_readonly(raw):
    rtt = np.asarray(raw["rtt_us"], float) / 1000.0
    ja = np.asarray(raw["ja_us"], float) / 1000.0
    ages = np.asarray(raw["age_ms"], float)
    out = {
        "enabled": bool(raw["enabled"]),
        "state_rtt_ms": {"mean": round(float(rtt.mean()), 2), "p95": round(float(np.percentile(rtt, 95)), 2),
                         "max": round(float(rtt.max()), 2)},
        "joint_angles_ms": {"mean": round(float(ja.mean()), 2), "max": round(float(ja.max()), 2)},
        "reply_age_ms": {"mean": round(float(ages.mean()), 1), "max": int(ages.max())},
        "device_clock_monotonic": bool(np.all(np.diff(unwrap_device(raw["dev_us"])) > 0)),
        "stats": raw.get("stats"),
        "state": raw.get("desc"),
    }
    checks = {"state_rtt_p95": out["state_rtt_ms"]["p95"] <= CRITERIA["state_rtt_p95_ms"],
              "device_clock_monotonic": out["device_clock_monotonic"]}
    if out["enabled"]:
        # 失能时电机不回包（设计文档 §10.4 第 5 条），回包年龄只在使能后有意义
        checks["reply_age"] = out["reply_age_ms"]["max"] <= CRITERIA["reply_age_max_ms"]
    out["checks"] = checks
    return out


def analyze_reject(raw):
    rows = raw["rows"]
    q0 = raw["q0"]
    bad = [r for r in rows if r[1]]
    after = [r for r in rows if not r[1]]
    joint = [r[5] for r in rows]
    j0 = joint[0] if joint else 0.0
    moved = max(abs(v - j0) for v in joint) if joint else None
    faults = sorted({r[4] for r in rows if r[4]})
    out = {"commands": len(rows), "bad_sent": len(bad), "bad_rejected": bool(bad and bad[0][2]),
           "rejected_cleared_after": bool(after and not after[-1][2]), "max_motion_deg": moved,
           "faults": faults, "q0": q0}
    out["checks"] = {"bad_rejected": out["bad_rejected"],
                     "no_motion": moved is not None and moved <= CRITERIA["reject_motion_deg"],
                     "no_fault": not faults}
    return out


def analyze_sine(raw):
    samples = np.asarray([s[:5] for s in raw["samples"]], float)
    if len(samples) < 20:
        return {"error": "样本太少（%d）" % len(samples), "checks": {"enough_samples": False}}
    t_dev = unwrap_device([s[3] for s in raw["samples"]]).astype(float)
    q_cmd, q_meas = samples[:, 1], samples[:, 4]
    t_dev -= t_dev[0]
    # 指令在交换时被主控采纳，状态时间戳就是它的主控时刻；实测角是同一时刻的读数
    lag, rms = best_lag(t_dev, q_meas, t_dev, q_cmd, np.arange(0, 301, 1))
    no_lag_err = float(np.max(np.abs(q_meas - q_cmd)))
    states = [s[6] for s in raw["samples"]]
    faults = sorted({s[7] for s in raw["samples"] if s[7]})
    periods = np.diff(t_dev) / 1000.0
    out = {"samples": len(samples), "exchange_hz": round(float(1000.0 / np.median(periods)), 1),
           "exchange_period_max_ms": round(float(periods.max()), 1),
           "lag_ms": lag, "rms_after_lag_deg": round(rms, 4), "max_err_no_lag_deg": round(no_lag_err, 3),
           "span_deg": round(float(q_meas.max() - q_meas.min()), 3), "faults": faults,
           "halted": any(s == 3 for s in states), "max_rtt_us": raw.get("max_rtt_us"),
           "final_state": raw.get("final_state")}
    out["checks"] = {"lag": lag <= CRITERIA["sine_lag_ms"], "no_fault": not faults and not out["halted"],
                     "followed": out["span_deg"] >= 2 * raw["amplitude_deg"] * .9}
    return out


def analyze_watchdog(raw, timeout_ms):
    rows = raw["rows"]
    t = unwrap_device([r[2] for r in rows]).astype(float)
    last_cmd = max(i for i, r in enumerate(rows) if r[0] == "cmd")
    halted = [i for i, r in enumerate(rows) if r[0] == "poll" and r[4] == 3]
    out = {"timeout_ms": timeout_ms, "last_cmd_q": raw["last_cmd_q"], "end_state": raw.get("end_state")}
    if not halted:
        out.update(halted=False)
        out["checks"] = {"halted": False}
        return out
    first = halted[0]
    # 锁存发生在上一次轮询与这一次之间：取两次时间戳的中点，误差 ≤ 轮询间隔的一半
    t_halt = (t[first - 1] + t[first]) / 2.0 if first - 1 > last_cmd else t[first]
    delay = float(t_halt - t[last_cmd]) / 1000.0
    after = [r[3] for r in rows[last_cmd:]]
    travel = float(max(after) - raw["last_cmd_q"])
    tail = [r[3] for r in rows[-20:]]
    out.update(halted=True, fault=rows[first][5], halt_after_last_cmd_ms=round(delay, 1),
               overtravel_deg=round(travel, 3), still_at_end=bool(max(tail) - min(tail) <= .02))
    out["checks"] = {"halted": True, "fault_is_watchdog": rows[first][5] == 1,
                     "timely": timeout_ms - 5 <= delay <= timeout_ms + CRITERIA["watchdog_extra_ms"],
                     "stopped": out["still_at_end"]}
    return out


def analyze_camlag(raw):
    frames = [f for f in raw["frames"] if f[2] is not None]
    if len(frames) < 20:
        return {"error": "检出帧太少（%d / %d）" % (len(frames), len(raw["frames"])), "checks": {"frames": False}}
    joints = raw["joints"]
    tj = unwrap_device([j[0] for j in joints]).astype(float)
    qj = np.asarray([j[1] for j in joints], float)
    # 帧时间：与关节时间戳同一展开基准（拼在一起展开再拆开）
    all_t = unwrap_device([j[0] for j in joints] + [f[0] for f in frames]).astype(float)
    tf = all_t[len(joints):] - np.asarray([f[1] for f in frames], float)
    px = np.asarray([f[2] for f in frames], float)
    order = np.argsort(tj)
    tj, qj = tj[order], qj[order]
    best = None
    for lag in np.arange(-50, 251, 1):
        q = np.interp(tf - lag * 1000.0, tj, qj)
        design = np.c_[np.ones_like(q), q]
        coef, *_ = np.linalg.lstsq(design, px, rcond=None)
        rms = float(np.sqrt(np.mean((design @ coef - px) ** 2)))
        if best is None or rms < best[1]:
            best = (float(lag), rms, float(coef[1]))
    periods = np.diff(np.sort(tf)) / 1000.0
    out = {"frames": len(raw["frames"]), "detected": len(frames), "fps": round(float(1000.0 / np.median(periods)), 1),
           "img_lag_ms": best[0], "rms_px": round(best[1], 2), "px_per_deg": round(best[2], 2),
           "pixel_span_px": round(float(px.max() - px.min()), 1), "halted": raw.get("halted")}
    out["checks"] = {"frames": True, "fit": best[1] <= 2.0, "no_halt": not raw.get("halted")}
    return out


def verdict(summary):
    items = []
    for name, part in summary.items():
        if isinstance(part, dict) and "checks" in part:
            for check, ok in part["checks"].items():
                items.append(("%s.%s" % (name, check), bool(ok)))
    return items


# ---------------------------------------------------------------- 电脑端主程序
def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf8")
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("phase", choices=("readonly", "motion", "camlag"))
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--color", default="BLUE", help="camlag：画面里方块的颜色")
    parser.add_argument("--execute", default="", help="motion / camlag 会动臂：须填 I_UNDERSTAND_MOTION")
    parser.add_argument("--samples", type=int, default=100, help="readonly：stream_state 次数")
    parser.add_argument("--timeout-ms", type=int, default=None, help="流式看门狗 ms（20～500）")
    args = parser.parse_args(argv)
    if args.phase != "readonly" and args.execute != "I_UNDERSTAND_MOTION":
        parser.error("%s 会动臂：须 --execute I_UNDERSTAND_MOTION" % args.phase)
    if args.timeout_ms is not None and not 20 <= args.timeout_ms <= 500:
        parser.error("--timeout-ms 须在 20～500")

    import serial
    from tools.grasp import auto_grasp as ag
    from tools.grasp.grasp_planner import load_board_transform
    from tools.servo.feasibility import _board_call
    from upload_canmv_files import BAUDRATE, enter_friendly_repl, prepare_hot_deploy

    port = serial.Serial(port=None, baudrate=BAUDRATE, timeout=.2, write_timeout=60)
    port.dtr, port.rts, port.port = False, False, args.port
    port.open()
    stamp = time.strftime("%Y%m%d_%H%M%S")
    record = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "phase": args.phase, "args": vars(args)}
    try:
        enter_friendly_repl(port)
        runner = ag.GraspRunner(port, emit=print)
        if runner.value("__import__('dummy_controller').get_controller().state") != "READY":
            raise SystemExit("Dummy 未就绪")
        profile_name = runner.value("__import__('dummy_controller').get_controller().protocol.profile")
        if profile_name != "stream":
            raise SystemExit("主控固件没有流式接口（协议档案 %s），需要刷流式伺服版固件" % profile_name)
        prepare_hot_deploy(port, stop_vision=True)
        if args.phase == "readonly":
            raw = _board_call(port, BENCH, "_sb_readonly(%d)" % args.samples, timeout_s=60)
            summary = {"readonly": analyze_readonly(raw)}
        else:
            q = np.asarray(ag._stable_joints(port), float)
            start = np.asarray(ag.BOARD_OBSERVATION_POSES[0], float)
            if np.max(np.abs(q - start)) > START_TOLERANCE_DEG:
                raise SystemExit("起点须在主观察位 %s 附近（当前 %s）" % (start.tolist(), np.round(q, 2).tolist()))
            defaults = MOTION_DEFAULTS if args.phase == "motion" else CAMLAG_DEFAULTS
            p = dict(defaults)
            if args.timeout_ms is not None:
                p["timeout_ms"] = args.timeout_ms
            profile = json.loads(ag.PROFILE_PATH.read_text(encoding="utf-8"))
            board = load_board_transform()
            reach = 2 * p["amp"] + (p.get("reject_deg", 0) if args.phase == "motion" else 0) + 1.0
            end = q.copy()
            end[p["joint"]] += reach
            clearance = ag._board_clear_path(q, end, profile, board, 50)
            print("J%d 0 → +%.1f° 扫掠离板净空 ≥ %.1f mm" % (p["joint"] + 1, reach, clearance))
            record["params"] = p
            if args.phase == "motion":
                raw = _board_call(port, BENCH, "_sb_motion(%r)" % p, timeout_s=p["arm_s"] + 30)
                summary = {}
                if "reject" in raw:
                    summary["reject"] = analyze_reject(raw["reject"])
                if "sine" in raw:
                    summary["sine"] = analyze_sine(raw["sine"])
                if "watchdog" in raw:
                    summary["watchdog"] = analyze_watchdog(raw["watchdog"], p["timeout_ms"])
            else:
                raw = _board_call(port, BENCH, "_sb_camlag(%r, %r)" % (args.color.upper(), p),
                                  timeout_s=p["arm_s"] + 30)
                summary = {"camlag": analyze_camlag(raw)} if "frames" in raw else {}
            for key in ("error", "return_error", "returned", "stats"):
                if key in raw:
                    summary[key] = raw[key]
        record.update(summary=summary, raw=raw)
    finally:
        port.close()
        OUT.mkdir(parents=True, exist_ok=True)
        path = OUT / ("%s_%s.json" % (stamp, args.phase))
        path.write_text(json.dumps(record, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=1, default=str))
    items = verdict(summary)
    for name, ok in items:
        print("  %s %s" % ("通过" if ok else "未过", name))
    print("记录：", path)
    return 0 if items and all(ok for _, ok in items) and "error" not in summary else 1


if __name__ == "__main__":
    sys.exit(main())
