#!/usr/bin/env python3
"""实机记录一键汇总（10-24：现场每跑完一次立刻出结果，不让用户干等分析）。只读文件，不连串口。

    .venv-workbench/Scripts/python.exe tools/servo/summarize_runs.py              # 最近 1 次抓取 + 最近 1 次保持距离
    .venv-workbench/Scripts/python.exe tools/servo/summarize_runs.py --since 09:30 # 今天 09:30 之后的全部记录
    .venv-workbench/Scripts/python.exe tools/servo/summarize_runs.py --last 5
    .venv-workbench/Scripts/python.exe tools/servo/summarize_runs.py --installed --since 14:00   # 安装版的记录

抓取记录：calibration_data/grasp_runs/cli/grasp_*.json（模式 A 与普通抓取）；保持距离：build/servo_track/hold_*.json。
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from collections import Counter
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
GRASP_DIR = ROOT / "calibration_data" / "grasp_runs" / "cli"
HOLD_DIR = ROOT / "build" / "servo_track"


def _stage_times(timeline):
    """时间线 → 主要阶段耗时（s）。"""
    marks = {}
    for key, value in timeline or ():
        marks.setdefault(key, []).append(value)
    out = {}
    for name, a, b in (("跟踪", "track_start", "track_done"), ("斜向接近", "servo_start", "servo_done")):
        pairs = list(zip(marks.get(a, []), marks.get(b, [])))
        if pairs:
            out[name] = round(sum(y - x for x, y in pairs), 1)
    if timeline:
        out["全程"] = round(timeline[-1][1], 1)
    return out


def _waits(timeline, track):
    """用户感受到的等待（s）：点开始 → 臂开始动；到跟踪起点 → 进入板端跟踪循环（含电脑端算参数、板端调用开销、
    开相机界面 / 授权与开始流式 / 控制面板 init_ms）；进入循环 → 第一次锁定方块。"""
    marks = {}
    for key, value in timeline or ():
        marks.setdefault(key, []).append(value)
    out = {}
    moves = [v for k, v in timeline or () if k.startswith("move_start:")]
    if moves:
        out["点开始→臂开始动"] = round(moves[0], 1)
    track_start, track_done = marks.get("track_start", [None])[0], marks.get("track_done", [None])[0]
    if track_start is not None:
        arrived = [v for k, v in timeline if k.startswith("move_done:") and v <= track_start]
        host = track_start - arrived[-1] if arrived else None
        elapsed = (track or {}).get("elapsed_ms")
        overhead = None if track_done is None or elapsed is None else track_done - track_start - elapsed / 1000.0
        if host is not None and overhead is not None:
            out["到起点→进入跟踪"] = round(host + overhead, 2)
            out["（电脑端算参数 %.2f + 板端调用与开始 %.2f）" % (host, overhead)] = None
        init = (track or {}).get("init_ms")
        if init:
            out["板端 init_ms（相机界面 / 授权与流式 / 面板）"] = list(init)
        if (track or {}).get("locked_ms") is not None:
            out["进入跟踪→首次锁定"] = round(track["locked_ms"] / 1000.0, 2)
    return out


def _wait_line(timeline, track):
    waits = _waits(timeline, track)
    if not waits:
        return None
    return "等待：" + "，".join(k if v is None else "%s %s" % (k, v) for k, v in waits.items())


def _track_line(track):
    stream = track.get("stream") or {}
    events = track.get("events") or []
    limits = Counter(str(e.get("v")) for e in events if e.get("why") == "limit")
    locked, centered = track.get("locked_ms"), track.get("centered_ms")
    converge = None if centered is None or locked is None else (centered - locked) / 1000.0
    return ("跟踪 %s：%s Hz，锁定后 %s 收敛，末误差 %s px，安全限制 %s%s，丢帧 %s，下发 %s / 被拒 %s" % (
        track.get("status"), track.get("hz"), "—" if converge is None else "%.1f s" % converge,
        track.get("final_err_px"), track.get("limits"), (" %s" % dict(limits)) if limits else "",
        track.get("misses"), stream.get("sends"), stream.get("rejects")))


def summarize_grasp(path):
    r = json.loads(Path(path).read_text(encoding="utf-8"))
    try:
        when = datetime.fromisoformat(r["time_utc"]).astimezone().strftime("%m-%d %H:%M:%S")      # 本地时间
    except (KeyError, ValueError):
        when = "?"
    lines = ["抓取 %s  %s  颜色 %s  方式 %s" % (Path(path).name[:14], when,
                                            r.get("color"), r.get("acquire") or r.get("approach"))]
    lines.append("  结果：%s / %s%s" % (r.get("status"), r.get("result"),
                                    ("；失败：%s" % r.get("failure")) if r.get("failure") else ""))
    for track in r.get("track_attempts") or ():
        lines.append("  " + _track_line(track))
    for servo in r.get("servo_attempts") or ():
        lines.append("  斜向接近 %s（%s）：末误差 %s px，修正 %s mm，%s s" % (
            servo.get("status"), servo.get("execution"), servo.get("final_err_px"), servo.get("offset_mm"),
            None if servo.get("elapsed_ms") is None else round(servo["elapsed_ms"] / 1000.0, 1)))
    center = r.get("grasp_center_board_mm")
    if center:
        lines.append("  夹取位：夹爪中心纸面 (%.1f, %.1f)、离纸 %.1f mm" % (center[0], center[1], -center[2]))
    verification = r.get("grasp_verification") or {}
    if verification:
        lines.append("  抓取复查：%s（%s）" % (verification.get("state"), verification.get("reason")))
    if r.get("servo_reacquired"):
        lines.append("  重新定位 %s 次" % r["servo_reacquired"])
    lines.append("  耗时：%s" % _stage_times(r.get("timeline_s")))
    tracks = r.get("track_attempts") or [None]
    wait = _wait_line(r.get("timeline_s"), tracks[0])
    if wait:
        lines.append("  " + wait)
    return "\n".join(lines)


def summarize_hold(path):
    r = json.loads(Path(path).read_text(encoding="utf-8"))
    res = r.get("result") or {}
    events = r.get("events") or []
    offs = sorted(abs(e["off"][0]) for e in events if e.get("off") and e.get("s") != "SEARCH")
    median = offs[len(offs) // 2] if offs else None
    lines = ["保持距离 %s  %s  颜色 %s  距离 %s mm" % (Path(path).name, r.get("time"), r.get("color"),
                                               (r.get("settings") or {}).get("distance_mm"))]
    lines.append("  结果：%s%s" % (r.get("status"), ("；%s" % r.get("error")) if r.get("error") else ""))
    if res:
        lines.append("  " + _track_line(dict(res, events=events)))
    if median is not None:
        lines.append("  距离误差中位 %.1f mm（%d 帧）" % (median, len(offs)))
    wait = _wait_line(r.get("timeline_s"), res)
    if wait:
        lines.append("  " + wait)
    return "\n".join(lines)


def ui_errors(log_path, since):
    """工作台“界面刷新出错”日志（1.2.3 起渲染出错只记日志不退出；有就说明 3D 曾漏帧，需要查）。"""
    path = Path(log_path)
    if not path.exists():
        return None
    hits = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if "界面刷新出错" in line:
            try:
                when = datetime.fromisoformat(line[:19]).timestamp()
            except ValueError:
                when = None
            if since is None or when is None or when >= since:
                hits.append(line[:200])
    return hits


def _pick(directory, pattern, since, last):
    files = sorted(directory.glob(pattern), key=lambda p: p.stat().st_mtime)
    if since is not None:
        files = [p for p in files if p.stat().st_mtime >= since]
    return files[-last:] if last else files


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf8")
    parser = argparse.ArgumentParser(description="实机记录一键汇总（只读）")
    parser.add_argument("--since", default=None, help="今天 HH:MM 之后的记录")
    parser.add_argument("--last", type=int, default=None, help="各取最近 N 条（默认 1；给 --since 时默认全部）")
    parser.add_argument("--installed", action="store_true", help="读安装版（Dummy K230 Studio）的记录")
    args = parser.parse_args(argv)
    global GRASP_DIR, HOLD_DIR
    if args.installed:
        import os
        base = Path(os.environ.get("LOCALAPPDATA", "")) / "Programs" / "Dummy K230 Studio" / "_internal"
        GRASP_DIR, HOLD_DIR = base / "calibration_data" / "grasp_runs" / "cli", base / "build" / "servo_track"
    since = None
    if args.since:
        hh, mm = (int(v) for v in args.since.split(":"))
        since = datetime.now().replace(hour=hh, minute=mm, second=0, microsecond=0).timestamp()
    last = args.last if args.last is not None else (None if since else 1)
    grasps = _pick(GRASP_DIR, "grasp_*.json", since, last)
    holds = _pick(HOLD_DIR, "hold_*.json", since, last)
    for path in grasps:
        print(summarize_grasp(path))
    for path in holds:
        print(summarize_hold(path))
    if not grasps and not holds:
        print("没有找到记录（%s）" % time.strftime("%H:%M"))
    log = (GRASP_DIR.parents[1] / "cli_events.log") if args.installed else (ROOT / "calibration_data" / "cli_events.log")
    errors = ui_errors(log, since)
    if errors is not None:
        print("上位机界面刷新出错：%d 条%s" % (len(errors), "" if not errors else "（最近：%s）" % errors[-1]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
