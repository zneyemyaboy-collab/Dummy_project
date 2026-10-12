#!/usr/bin/env python3
"""以同一帧 PC AprilTag 角点，确认 CanMV tag.corners() 的 P0..P3 重排。

用法：python tools/solve_cube_corner_order.py frame.jpg --raw "((u0,v0),...)"
PC OpenCV 的检测角点顺序为码本规范的左上、右上、右下、左下；
本项目 P0..P3 为左下、右下、右上、左上，因此目标顺序 3,2,1,0。
超过 4 px 的同帧差异会拒绝自动确认，需复拍/检查图像。
"""

import argparse
import ast
import itertools
from pathlib import Path

import cv2
import numpy as np


def solve(path, raw_text):
    raw = ast.literal_eval(raw_text)
    if len(raw) != 4 or any(len(point) != 2 for point in raw):
        raise ValueError("--raw 必须是四个 (u,v) 角点")
    raw = np.asarray(raw, dtype=float)
    # Windows 上 OpenCV imread 对中文路径可能失败；由 Python 读取后解码。
    frame = cv2.imdecode(np.fromfile(path, dtype=np.uint8),
                         cv2.IMREAD_GRAYSCALE) if Path(path).is_file() else None
    if frame is None or frame.shape != (240, 400):
        raise ValueError("需要同帧 400x240 原图，当前图像不存在或尺寸不符")
    dictionary = cv2.aruco.getPredefinedDictionary(
        cv2.aruco.DICT_APRILTAG_16h5)
    corners, ids, _ = cv2.aruco.ArucoDetector(dictionary).detectMarkers(frame)
    matches = [] if ids is None else [corner[0] for corner, tag_id in
                                      zip(corners, ids.flatten()) if tag_id == 0]
    if len(matches) != 1:
        raise ValueError("同帧必须且只能有一枚 16h5 ID0，实际=%d" % len(matches))
    expected = np.asarray(matches[0], dtype=float)[[3, 2, 1, 0]]
    choices = []
    for order in itertools.permutations(range(4)):
        distances = [float(np.linalg.norm(raw[order[i]] - expected[i]))
                     for i in range(4)]
        choices.append((sum(distances), max(distances), order, distances))
    choices.sort()
    total, maximum, order, distances = choices[0]
    if maximum > 4.0:
        raise ValueError("最佳角点对应仍差 %.2f px，拒绝确认；需复拍/检查同帧" % maximum)
    return {"order": order, "mean_px": total / 4.0,
            "max_px": maximum, "per_corner_px": distances,
            "pc_p0_to_p3": expected.tolist()}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("frame", type=Path)
    parser.add_argument("--raw", required=True)
    args = parser.parse_args()
    result = solve(args.frame, args.raw)
    print("CORNER_ORDER = %s" % (result["order"],))
    print("同帧均差=%.3f px, 最大=%.3f px" %
          (result["mean_px"], result["max_px"]))
    for index, point in enumerate(result["pc_p0_to_p3"]):
        print("P%d OpenCV=%s, CanMV raw index=%d" %
              (index, point, result["order"][index]))


if __name__ == "__main__":
    main()
