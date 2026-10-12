#!/usr/bin/env python3
"""角点亚像素精化的离线 A/B：合成真值 + 实拍同帧，不访问串口。

合成：用 vision_geometry 的实测内参与 k1,k2 畸变，按已知 T_camera_marker
渲染 400x240 的 16h5 ID0 贴片（20 mm 黑框 + 2.5 mm 白边），超采样、模糊、
加噪声后，用“真值 + 高斯误差再取整”模拟 CanMV 整数角点。比较：
  integer   模拟的 CanMV 整数角点（当前板端行为）
  edge      marker_pose.refine_corners_by_edges（板端可运行的纯 Python）
  subpix    cv2.cornerSubPix（此前同帧已证实变差，作对照）
  truth     真值角点（PnP 能达到的上限）
关键指标是“误接受率”：双解比 >= 阈值却选错分支（旋转误差 > 5°），
这正是抓取下游最危险的情况。

实拍：python tools/eval_corner_refine.py --frame IMG --raw "((u,v),...)"
（raw 为 CanMV 原始顺序，按 CORNER_ORDER 重排后比较）。
"""

import argparse
import ast
import math
from pathlib import Path
import random
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "canmv"))

from marker_pose import (  # noqa: E402
    build_transform, estimate_marker_pose, marker_points, project_points,
    refine_corners_by_edges, rodrigues,
)
from vision_geometry import CAMERA_MATRIX, DIST_COEFFS  # noqa: E402
import cube_pose_config as pose_config  # noqa: E402

BLACK_MM = 20.0
TILE_MM = 25.0
WIDTH, HEIGHT = 400, 240
WRONG_BRANCH_DEG = 5.0


def tag_grid():
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_16h5)
    bitmap = cv2.aruco.generateImageMarker(dictionary, 0, 600, borderBits=1)
    return np.asarray([[bitmap[(r * 2 + 1) * 50, (c * 2 + 1) * 50] > 127
                        for c in range(6)] for r in range(6)])


def _undistort(xd, yd, iterations=10):
    k1, k2 = DIST_COEFFS[0], DIST_COEFFS[1]
    x, y = xd.copy(), yd.copy()
    for _ in range(iterations):
        r2 = x * x + y * y
        scale = 1.0 + k1 * r2 + k2 * r2 * r2
        x, y = xd / scale, yd / scale
    return x, y


def render(T_camera_marker, levels, blur_sigma, noise_sigma, rng,
           supersample=8):
    """按射线-平面求交渲染，只在贴片外接框内超采样。"""
    black, white, background = levels
    image = np.full((HEIGHT, WIDTH), float(background))
    tile = [p for p in project_points(T_camera_marker, (
        (-TILE_MM / 2, -TILE_MM / 2, 0), (TILE_MM / 2, -TILE_MM / 2, 0),
        (TILE_MM / 2, TILE_MM / 2, 0), (-TILE_MM / 2, TILE_MM / 2, 0)))]
    if any(p is None for p in tile):
        raise ValueError("tile behind camera")
    us = [p[0] for p in tile]
    vs = [p[1] for p in tile]
    x0, x1 = max(0, int(min(us)) - 3), min(WIDTH, int(max(us)) + 4)
    y0, y1 = max(0, int(min(vs)) - 3), min(HEIGHT, int(max(vs)) + 4)
    grid = tag_grid()
    offsets = (np.arange(supersample) + 0.5) / supersample - 0.5
    u = (np.arange(x0, x1)[:, None] + offsets[None, :]).ravel()
    v = (np.arange(y0, y1)[:, None] + offsets[None, :]).ravel()
    uu, vv = np.meshgrid(u, v)
    K = CAMERA_MATRIX
    x, y = _undistort((uu - K[0][2]) / K[0][0], (vv - K[1][2]) / K[1][1])
    T = np.asarray(T_camera_marker)
    R, t = T[:3, :3], T[:3, 3]
    rays = np.stack((x, y, np.ones_like(x)), axis=-1)
    normal = R[:, 2]
    scale = (normal @ t) / (rays @ normal)
    points = rays * scale[..., None] - t
    marker = points @ R  # R^T (P - t)，逐点行向量形式。
    X, Y = marker[..., 0], marker[..., 1]
    values = np.full(X.shape, float(background))
    in_tile = (np.abs(X) <= TILE_MM / 2) & (np.abs(Y) <= TILE_MM / 2)
    values[in_tile] = white
    in_black = (np.abs(X) < BLACK_MM / 2) & (np.abs(Y) < BLACK_MM / 2)
    cell = BLACK_MM / 6.0
    col = np.clip(((X + BLACK_MM / 2) / cell).astype(int), 0, 5)
    row = np.clip(((BLACK_MM / 2 - Y) / cell).astype(int), 0, 5)
    bits = grid[row, col]
    values[in_black] = np.where(bits[in_black], white, black)
    values[scale <= 0] = background
    h, w = y1 - y0, x1 - x0
    image[y0:y1, x0:x1] = values.reshape(
        h, supersample, w, supersample).mean(axis=(1, 3))
    if blur_sigma > 0:
        image = cv2.GaussianBlur(image, (0, 0), blur_sigma)
    image += rng.normal(0.0, noise_sigma, image.shape)
    return np.clip(np.round(image), 0, 255).astype(np.uint8)


def random_pose(rng):
    """视线与 Marker 法向夹角 10~60°，随机面内转角，整码在画面内。"""
    while True:
        z = rng.uniform(200.0, 500.0)
        t = np.asarray((rng.uniform(-0.25, 0.25) * z,
                        rng.uniform(-0.15, 0.15) * z, z))
        sight = t / np.linalg.norm(t)
        helper = np.asarray((1.0, 0.0, 0.0))
        perp = np.cross(sight, helper)
        perp /= np.linalg.norm(perp)
        axis_angle = rng.uniform(0, 2 * math.pi)
        axis = perp * math.cos(axis_angle) + np.cross(sight, perp) * math.sin(axis_angle)
        tilt = math.radians(rng.uniform(10.0, 60.0))
        z_axis = np.asarray(rodrigues(tuple(axis * tilt))) @ (-sight)
        x_ref = np.cross((0.0, 1.0, 0.0), z_axis)
        x_ref /= np.linalg.norm(x_ref)
        y_ref = np.cross(z_axis, x_ref)
        yaw = rng.uniform(-math.pi, math.pi)
        x_axis = math.cos(yaw) * x_ref + math.sin(yaw) * y_ref
        y_axis = np.cross(z_axis, x_axis)
        T = build_transform(np.column_stack((x_axis, y_axis, z_axis)), t)
        tile = project_points(T, ((-12.5, -12.5, 0), (12.5, 12.5, 0),
                                  (12.5, -12.5, 0), (-12.5, 12.5, 0)))
        if all(p is not None and 6 <= p[0] <= WIDTH - 7 and
               6 <= p[1] <= HEIGHT - 7 for p in tile):
            return T, math.degrees(tilt), z


def rotation_error_deg(first, second):
    delta = np.asarray(first)[:3, :3].T @ np.asarray(second)[:3, :3]
    return math.degrees(math.acos(np.clip((np.trace(delta) - 1) / 2, -1, 1)))


def subpix(gray, corners):
    points = np.asarray(corners, dtype=np.float32).reshape(4, 1, 2)
    refined = cv2.cornerSubPix(gray, points, (2, 2), (-1, -1), (
        cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
    return [tuple(map(float, p)) for p in refined.reshape(4, 2)]


def evaluate_methods(gray, integer_corners, T_true=None, truth=None):
    reader = lambda x, y: int(gray[y, x])  # noqa: E731
    edge = refine_corners_by_edges(integer_corners, reader, (WIDTH, HEIGHT))
    methods = {"integer": integer_corners,
               "edge": edge if edge is not None else integer_corners,
               "subpix": subpix(gray, integer_corners)}
    if truth is not None:
        methods["truth"] = truth
    rows = {}
    for name, corners in methods.items():
        row = {"corners": corners, "fallback": name == "edge" and edge is None}
        try:
            pose = estimate_marker_pose(list(corners), BLACK_MM,
                                         max_iterations=pose_config.MAX_PNP_ITERATIONS)
        except ValueError:
            row.update(ok=False)
            rows[name] = row
            continue
        accepted = (pose["reproj_err_px"] < pose_config.MAX_REPROJ_ERR_PX and
                    pose["ambiguity_ratio"] >= pose_config.AMBIGUITY_RATIO_MIN)
        row.update(ok=True, pose=pose, accepted=accepted)
        if truth is not None:
            row["corner_err"] = float(np.mean([math.dist(a, b) for a, b in
                                               zip(corners, truth)]))
            row["rot_err"] = rotation_error_deg(pose["T_camera_marker"], T_true)
            row["trans_err"] = float(np.linalg.norm(
                np.asarray(pose["T_camera_marker"])[:3, 3] -
                np.asarray(T_true)[:3, 3]))
        rows[name] = row
    return rows


def synthetic(trials, seed, corner_sigma):
    rng = np.random.default_rng(seed)
    random.seed(seed)
    names = ("integer", "edge", "subpix", "truth")
    totals = {name: {"corner": [], "rot_ok": [], "trans_ok": [], "accept": 0,
                     "wrong_accept": 0, "fail": 0, "fallback": 0}
              for name in names}
    for _ in range(trials):
        T_true, _tilt, _z = random_pose(rng)
        levels = (rng.uniform(15, 40), rng.uniform(85, 130), rng.uniform(25, 150))
        gray = render(T_true, levels, rng.uniform(0.4, 0.9),
                      rng.uniform(1.0, 3.0), rng)
        truth = project_points(T_true, marker_points(BLACK_MM))
        integer = [(int(round(u + rng.normal(0, corner_sigma))),
                    int(round(v + rng.normal(0, corner_sigma)))) for u, v in truth]
        rows = evaluate_methods(gray, integer, T_true, truth)
        for name in names:
            row, total = rows[name], totals[name]
            total["fallback"] += row["fallback"]
            if not row["ok"]:
                total["fail"] += 1
                continue
            total["corner"].append(row["corner_err"])
            if row["accepted"]:
                total["accept"] += 1
                if row["rot_err"] > WRONG_BRANCH_DEG:
                    total["wrong_accept"] += 1
                else:
                    total["rot_ok"].append(row["rot_err"])
                    total["trans_ok"].append(row["trans_err"])
    print("合成 %d 帧，CanMV 角点误差模型 N(0,%.2f px) 后取整" % (trials, corner_sigma))
    print("%-8s %9s %9s %9s %10s %11s %9s" % (
        "方法", "角点均差", "接受率", "误接受", "接受旋转", "接受平移", "回退"))
    for name in names:
        total = totals[name]
        print("%-8s %8.3fpx %8.1f%% %8d %8.2f° %9.2fmm %9d" % (
            name, np.mean(total["corner"]), 100.0 * total["accept"] / trials,
            total["wrong_accept"],
            np.median(total["rot_ok"]) if total["rot_ok"] else float("nan"),
            np.median(total["trans_ok"]) if total["trans_ok"] else float("nan"),
            total["fallback"]))
    return totals


def real_frame(path, raw_text):
    gray = cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
    if gray is None or gray.shape != (HEIGHT, WIDTH):
        raise ValueError("需要 400x240 同帧原图")
    raw = ast.literal_eval(raw_text)
    ordered = [tuple(raw[i]) for i in pose_config.CORNER_ORDER]
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(
        cv2.aruco.DICT_APRILTAG_16h5))
    detected, ids, _ = detector.detectMarkers(gray)
    reference = None
    if ids is not None:
        found = [c[0] for c, i in zip(detected, ids.flatten()) if i == 0]
        if len(found) == 1:
            # OpenCV 顺序左上、右上、右下、左下 → P0..P3 = 3,2,1,0。
            reference = [tuple(map(float, p)) for p in found[0][[3, 2, 1, 0]]]
    rows = evaluate_methods(gray, ordered)
    if reference is not None:
        pose = estimate_marker_pose(reference, BLACK_MM)
        rows["opencv"] = {"corners": reference, "ok": True, "pose": pose,
                          "fallback": False}
    print("实拍 %s" % path)
    for name, row in rows.items():
        if not row["ok"]:
            print("%-8s PnP 失败" % name)
            continue
        pose = row["pose"]
        diff = ("  与OpenCV角点均差 %.3f px" % np.mean(
            [math.dist(a, b) for a, b in zip(row["corners"], reference)])
            if reference is not None and name != "opencv" else "")
        print("%-8s err=%.3f px ratio=%.3f%s%s" % (
            name, pose["reproj_err_px"], pose["ambiguity_ratio"], diff,
            "  (精化失败→回退整数)" if row["fallback"] else ""))
        print("         corners=%s" % [tuple(round(c, 2) for c in p)
                                      for p in row["corners"]])
    return rows


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--trials", type=int, default=300)
    parser.add_argument("--seed", type=int, default=20261006)
    parser.add_argument("--corner-sigma", type=float, default=0.5)
    parser.add_argument("--frame", type=Path)
    parser.add_argument("--raw")
    args = parser.parse_args()
    if args.frame is not None:
        if not args.raw:
            parser.error("--frame 需要同帧 --raw")
        real_frame(args.frame, args.raw)
    else:
        synthetic(args.trials, args.seed, args.corner_sigma)


if __name__ == "__main__":
    main()
