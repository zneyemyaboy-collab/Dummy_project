"""汇总主动臂的跟随 / 枢轴标定记录（只读文件，不连任何设备）。

    python -m workbench.leader_report            # 最近 5 份记录
    python -m workbench.leader_report --last 1
    python -m workbench.leader_report a.json b.json

跟随记录最要紧的一项是回位一致性：主动臂每次停在同一姿态时，Dummy 目标关节是否是同一组值。
枢轴标定记录存了原始读数，这里按当前算法重算，现场没过的数据不用再去现场就能查原因。
"""

from __future__ import annotations

import argparse
import json
import os
import re
from collections import Counter
from pathlib import Path

import numpy as np

from workbench import leader as leader_arm
from workbench import robot_model

STOP_MIN_S = 0.5              # 主动臂停够这么久才算“停在一个姿态”
STOP_MAX_RANGE_DEG = 1.0      # 停住时各舵机的抖动上限
STOP_END_FRAMES = 3
SETTLED_MAX_RANGE_DEG = 0.5   # 目标关节已滑到位：停住的后半段几乎不变
SAME_POSE_DEG = 3.0           # 两次停住的舵机角差这么多以内算同一姿态
SAME_JOINTS_DEG = 5.0         # 同一姿态下目标关节差超过这么多判“回位不一致”


def record_folders():
    """开发目录和安装版各有一份记录。"""
    folders = [robot_model.ROOT / "build" / "leader_follow"]
    local = os.environ.get("LOCALAPPDATA")
    if local:
        folders.append(Path(local) / "Programs" / "Dummy K230 Studio" / "_internal" / "build" / "leader_follow")
    return folders


def latest_records(count, folders=None):
    paths = [path for folder in (folders or record_folders()) if folder.is_dir()
             for pattern in ("follow_*.json", "pivot_*.json") for path in folder.glob(pattern)]
    # 文件名里是时间：跟随记录和标定记录要按时间排在一起，不能按前缀
    return sorted(paths, key=lambda path: path.stem.split("_", 1)[1])[-count:]


def find_stops(frames):
    """主动臂停住的区间 → [(起帧, 止帧)]（止帧不含）。"""
    servo = np.array([frame["servo"] for frame in frames], float)
    times = np.array([frame["t"] for frame in frames], float)
    stops, start = [], 0
    for index in range(1, len(frames) + 1):
        window = servo[start:index]
        if index < len(frames) and float((window.max(axis=0) - window.min(axis=0)).max()) <= STOP_MAX_RANGE_DEG and \
                float(np.abs(servo[index] - window.mean(axis=0)).max()) <= STOP_MAX_RANGE_DEG:
            continue
        if times[index - 1] - times[start] >= STOP_MIN_S:
            stops.append((start, index))
        start = index
    return stops


def settled_stops(frames):
    """停住且目标关节已到位、映射精确的区间 → [(时间, 舵机角, 目标关节)]。"""
    result = []
    for start, stop in find_stops(frames):
        # 取后半段，去掉最后几帧：主动臂开始动了 1° 以内还算“停住”，目标关节已经在变
        tail = frames[(start + stop) // 2:stop - STOP_END_FRAMES]
        if not all(frame["ok"] and frame["q"] is not None for frame in tail):
            continue
        joints = np.array([frame["q"] for frame in tail], float)
        if float((joints.max(axis=0) - joints.min(axis=0)).max()) > SETTLED_MAX_RANGE_DEG:
            continue
        servo = np.array([frame["servo"] for frame in tail], float)
        result.append((frames[start]["t"], servo.mean(axis=0), joints.mean(axis=0)))
    return result


def return_consistency(frames):
    """回位一致性：返回 (比较过的姿态对数, 最大关节差, 差最大的关节号, 那一对的时间差 s)。"""
    stops = settled_stops(frames)
    pairs, worst, joint, apart = 0, 0.0, None, 0.0
    for index, (time_a, servo_a, joints_a) in enumerate(stops):
        for time_b, servo_b, joints_b in stops[index + 1:]:
            if float(np.abs(servo_a - servo_b).max()) > SAME_POSE_DEG:
                continue
            pairs += 1
            difference = np.abs(joints_a - joints_b)
            if float(difference.max()) > worst:
                worst, joint, apart = float(difference.max()), int(difference.argmax()) + 1, time_b - time_a
    return pairs, worst, joint, apart


def reason_shares(frames):
    """各类状态占的帧数比例（数字归一，同类合并）。"""
    counts = Counter()
    for frame in frames:
        for part in str(frame.get("why", "")).split("；"):
            counts[re.sub(r"\d+(\.\d+)?", "N", part)] += 1
    return [(reason, count / len(frames)) for reason, count in counts.most_common()]


def longest_not_ok_s(frames):
    longest, start = 0.0, None
    for frame in frames:
        if frame["ok"]:
            start = None
        elif start is None:
            start = frame["t"]
        else:
            longest = max(longest, frame["t"] - start)
    return longest


def summarize_follow(path):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    meta, frames = data["meta"], data["frames"]
    if len(frames) < 2:
        return ["跟随 %s：记录太短" % Path(path).name]
    duration = frames[-1]["t"] - frames[0]["t"]
    exact = sum(1 for frame in frames if frame["ok"]) / len(frames)
    times = [frame["ik_ms"] for frame in frames]
    tip = meta.get("tip_mm")
    lines = ["跟随 %s：%.0f s，%.0f Hz，缩放 %s，末端 %s" % (
        Path(path).name, duration, (len(frames) - 1) / max(duration, 1e-6), meta.get("scale"),
        "记录里没有" if tip is None else tuple(round(v, 1) for v in tip)),
        "  精确跟上 %.1f%%，最长连续没跟上 %.1f s，映射耗时均值 %.1f / 最长 %.0f ms" % (
            100.0 * exact, longest_not_ok_s(frames), float(np.mean(times)), max(times))]
    others = [(reason, share) for reason, share in reason_shares(frames) if reason != "跟随中"]
    if others:
        lines.append("  状态：" + "，".join("%s %.1f%%" % (reason, 100.0 * share) for reason, share in others[:5]))
    pairs, worst, joint, apart = return_consistency(frames)
    if not pairs:
        lines.append("  回位一致性：没有测到（主动臂要在同一姿态停 %.1f 秒以上至少两次）" % STOP_MIN_S)
    else:
        verdict = "通过" if worst <= SAME_JOINTS_DEG else "**不一致**"
        lines.append("  回位一致性：%s。比较 %d 对同姿态停留，关节最大差 %.1f°%s" % (
            verdict, pairs, worst, "" if joint is None else "（J%d，两次相隔 %.0f s）" % (joint, apart)))
    return lines


def summarize_pivot(path):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    meta, frames = data["meta"], data["frames"]
    saved = meta.get("result") or {}
    lines = ["枢轴标定 %s：%d 帧，当时%s%s" % (Path(path).name, len(frames), "通过" if saved.get("ok") else "未通过",
                                       "（%s）" % saved["reason"] if saved.get("reason") else "")]
    if not frames:
        return lines
    config = leader_arm.LeaderConfig(signs=tuple(meta.get("signs", (1.0,) * 6)),
                                     offsets_deg=tuple(meta.get("offsets_deg", (0.0,) * 6)))
    recorder = leader_arm.PivotRecorder(config, frames[0]["t"] - leader_arm.PIVOT_PREPARE_S)
    recorder.phase = lambda now: ("record", 0.0)      # 记录里的帧都在采集段内，不按时间再筛
    for frame in frames:
        recorder.add(frame["servo"], frame["grip"], frame["t"])
    result = recorder.solve()
    grips = [frame["grip"] for frame in frames]
    lines.append("  重算：%s，用 %d / %d 帧，残差 %.1f mm，转动幅度 %.0f°，扳手变化 %.0f°" % (
        "通过" if result.ok else "未通过（%s）" % result.reason, result.kept, result.samples, result.rms_mm,
        result.spread_deg, max(grips) - min(grips)))
    if result.tip_mm is not None:
        lines.append("  末端 (%.1f, %.1f, %.1f) mm，离腕部 %.0f mm；顶点 (%.0f, %.0f, %.0f) mm" % (
            result.tip_mm + (float(np.linalg.norm(result.tip_mm)),) + result.pivot_mm))
    return lines


def summarize(path):
    return summarize_pivot(path) if Path(path).name.startswith("pivot_") else summarize_follow(path)


def main(argv=None):
    parser = argparse.ArgumentParser(description="汇总主动臂跟随 / 枢轴标定记录")
    parser.add_argument("paths", nargs="*", help="记录文件；不给就取最近几份")
    parser.add_argument("--last", type=int, default=5, help="取最近几份（默认 5）")
    args = parser.parse_args(argv)
    paths = args.paths or latest_records(args.last)
    if not paths:
        print("没有找到记录：", ", ".join(str(folder) for folder in record_folders()))
        return 1
    for path in paths:
        print("\n".join(summarize(path)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
