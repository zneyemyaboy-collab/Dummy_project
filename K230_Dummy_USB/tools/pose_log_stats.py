#!/usr/bin/env python3
"""统计 K230 的 POSE/TCAM 单行日志，可比较两个静态采样段。

示例：python tools/pose_log_stats.py first.log --compare second.log
只把 state=FOUND 的姿态纳入数值统计；HOLD/LOST 计入有效帧率分母。
"""

import argparse
import math
from pathlib import Path
import statistics

import numpy as np


FIELDS = ("X", "Y", "Z", "Roll", "Pitch", "Yaw", "Err", "Amb")


def _rpy_zyx(roll_deg, pitch_deg, yaw_deg):
    r, p, y = (math.radians(value)
               for value in (roll_deg, pitch_deg, yaw_deg))
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.asarray(((cy * cp, cy * sp * sr - sy * cr,
                        cy * sp * cr + sy * sr),
                       (sy * cp, sy * sp * sr + cy * cr,
                        sy * sp * cr - cy * sr),
                       (-sp, cp * sr, cp * cr)), dtype=float)


def _mean_rotation(rotations):
    matrix = np.mean(np.stack(rotations), axis=0)
    u, _, vt = np.linalg.svd(matrix)
    result = u @ vt
    if np.linalg.det(result) < 0:
        u[:, -1] *= -1
        result = u @ vt
    return result


def _circular_stats(values_deg):
    """角度在 ±180° 附近会回绕；按圆周均值求偏差，避免假标准差。"""
    mean = math.degrees(math.atan2(
        sum(math.sin(math.radians(v)) for v in values_deg),
        sum(math.cos(math.radians(v)) for v in values_deg)))
    deviations = [(v - mean + 180.0) % 360.0 - 180.0 for v in values_deg]
    return (mean, statistics.pstdev(deviations),
            max(deviations) - min(deviations))


def parse_log(path):
    records, transforms = [], []
    for line in Path(path).read_text(encoding="utf-8", errors="replace").splitlines():
        index = line.find("POSE,")
        if index >= 0:
            fields = line[index:].strip().split(",")
            if len(fields) < 14:
                continue
            try:
                record = {"frame": int(fields[1]), "ticks": int(fields[2]),
                          "state": fields[3], "tag_id": int(fields[4])}
                record.update({name: (float(fields[5 + i])
                                      if fields[5 + i] else None)
                               for i, name in enumerate(FIELDS[:6])})
                record["Err"] = float(fields[11]) if fields[11] else None
                record["Amb"] = float(fields[12]) if fields[12] else None
                records.append(record)
            except (ValueError, IndexError):
                continue
        index = line.find("TCAM,")
        if index >= 0:
            fields = line[index:].strip().split(",")
            if len(fields) == 17:
                try:
                    transforms.append(np.asarray(
                        [float(value) for value in fields[1:]],
                        dtype=float).reshape(4, 4))
                except ValueError:
                    pass
    return records, transforms


def summarize(path):
    records, transforms = parse_log(path)
    if not records:
        raise ValueError("没有找到 POSE 记录：%s" % path)
    valid = [row for row in records if row["state"] == "FOUND" and
             all(row[name] is not None and math.isfinite(row[name])
                 for name in FIELDS[:6])]
    first, last = records[0], records[-1]
    duration_ms = last["ticks"] - first["ticks"]
    fps = ((last["frame"] - first["frame"]) * 1000.0 / duration_ms
           if duration_ms > 0 else None)
    stats = {}
    for name in FIELDS:
        values = [row[name] for row in valid
                  if row.get(name) is not None and math.isfinite(row[name])]
        if values and name in FIELDS[3:6]:
            stats[name] = _circular_stats(values)
        elif values:
            stats[name] = (statistics.mean(values),
                           statistics.pstdev(values), max(values) - min(values))
    if transforms:
        positions = [T[:3, 3] for T in transforms]
        mean_t = np.mean(np.stack(positions), axis=0)
        mean_R = _mean_rotation([T[:3, :3] for T in transforms])
    elif valid:
        mean_t = np.mean(np.asarray([(row["X"], row["Y"], row["Z"])
                                     for row in valid]), axis=0)
        mean_R = _mean_rotation([_rpy_zyx(row["Roll"], row["Pitch"],
                                          row["Yaw"]) for row in valid])
    else:
        mean_t = mean_R = None
    return {"path": path, "total": len(records), "valid": len(valid),
            "fps": fps, "stats": stats, "t": mean_t, "R": mean_R,
            "tcams": len(transforms)}


def print_summary(summary):
    print("日志: %s" % summary["path"])
    print("有效帧: %d/%d (%.1f%%)  平均 FPS: %s  TCAM: %d" %
          (summary["valid"], summary["total"],
           100.0 * summary["valid"] / summary["total"],
           "%.2f" % summary["fps"] if summary["fps"] is not None else "---",
           summary["tcams"]))
    for name in FIELDS:
        if name in summary["stats"]:
            mean, stdev, peak_to_peak = summary["stats"][name]
            unit = "px" if name == "Err" else ("mm" if name in FIELDS[:3]
                    else "deg" if name in FIELDS[3:6] else "")
            print("%-5s 均值=%+9.3f  标准差=%7.3f  峰峰值=%7.3f %s" %
                  (name, mean, stdev, peak_to_peak, unit))


def compare(first, second):
    if first["t"] is None or second["t"] is None:
        raise ValueError("两段日志都必须包含 FOUND 位姿")
    relative = first["R"].T @ second["R"]
    cosine = np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0)
    delta = second["t"] - first["t"]
    print("两段相对平移: dX=%+.3f dY=%+.3f dZ=%+.3f mm | 距离=%.3f mm" %
          (delta[0], delta[1], delta[2], np.linalg.norm(delta)))
    print("两段相对旋转: %.3f deg (SO(3) 旋转角，不单看 Yaw)" %
          math.degrees(math.acos(cosine)))


def split_placements(records, min_gap=3, settle_ms=2000, min_samples=5):
    """T6：按连续 >=min_gap 个非 FOUND 采样（拿走时丢码）切分放置段。

    每段丢弃前 settle_ms（手离开、滤波收敛），只保留 FOUND 采样；
    稳定采样少于 min_samples 的段（如中途手遮挡）被舍弃。
    """
    segments, current, gap = [], [], 0
    for row in records:
        if row["state"] == "FOUND":
            if gap >= min_gap and current:
                segments.append(current)
                current = []
            gap = 0
            current.append(row)
        else:
            gap += 1
    if current:
        segments.append(current)
    stable = []
    for segment in segments:
        start = segment[0]["ticks"]
        rows = [row for row in segment if row["ticks"] - start >= settle_ms and
                all(row[name] is not None for name in FIELDS[:6])]
        if len(rows) >= min_samples:
            stable.append(rows)
    return stable


def repeatability(path):
    records, _ = parse_log(path)
    placements = split_placements(records)
    if len(placements) < 2:
        raise ValueError("可用放置段不足 2 个：%d" % len(placements))
    positions, rotations = [], []
    print("日志: %s  放置段: %d" % (path, len(placements)))
    for index, rows in enumerate(placements, 1):
        t = np.mean([(r["X"], r["Y"], r["Z"]) for r in rows], axis=0)
        R = _mean_rotation([_rpy_zyx(r["Roll"], r["Pitch"], r["Yaw"])
                            for r in rows])
        positions.append(t)
        rotations.append(R)
        print("  #%-2d 采样=%3d  X=%+8.2f Y=%+8.2f Z=%+8.2f mm  "
              "Amb均值=%.2f" % (index, len(rows), t[0], t[1], t[2],
                                np.mean([r["Amb"] for r in rows])))
    positions = np.asarray(positions)
    mean_t = positions.mean(axis=0)
    mean_R = _mean_rotation(rotations)
    angles = [math.degrees(math.acos(np.clip(
        (np.trace(mean_R.T @ R) - 1.0) / 2.0, -1.0, 1.0))) for R in rotations]
    distances = np.linalg.norm(positions - mean_t, axis=1)
    std = positions.std(axis=0)
    print("位置标准差: X=%.3f Y=%.3f Z=%.3f mm；离均值最大 %.3f mm" %
          (std[0], std[1], std[2], distances.max()))
    print("旋转离均值: RMS=%.3f deg，最大 %.3f deg" %
          (math.sqrt(np.mean(np.square(angles))), max(angles)))
    return {"positions": positions, "angles": angles, "std": std}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("log", type=Path)
    parser.add_argument("--compare", type=Path)
    parser.add_argument("--repeat", action="store_true",
                        help="T6：按丢码间隔切分多次放置，统计重复定位")
    args = parser.parse_args()
    if args.repeat:
        repeatability(args.log)
        return
    first = summarize(args.log)
    print_summary(first)
    if args.compare:
        second = summarize(args.compare)
        print_summary(second)
        compare(first, second)


if __name__ == "__main__":
    main()
