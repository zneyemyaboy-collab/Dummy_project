#!/usr/bin/env python3
"""Compare integer CanMV corners with same-frame PC subpixel corners (visual only)."""

import argparse
import ast
import math
from pathlib import Path
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "canmv"))
from marker_pose import estimate_marker_pose


def rotation_difference_deg(first, second):
    a = np.asarray(first)[:3, :3]
    b = np.asarray(second)[:3, :3]
    cosine = max(-1.0, min(1.0, (np.trace(a.T @ b) - 1.0) / 2.0))
    return math.degrees(math.acos(cosine))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("frame", type=Path)
    parser.add_argument("--raw", required=True, help="same-frame raw CanMV corners")
    args = parser.parse_args()
    frame = cv2.imdecode(np.fromfile(args.frame, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
    if frame is None or frame.shape != (240, 400):
        raise ValueError("expected 400x240 camera frame")
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(
        cv2.aruco.DICT_APRILTAG_16h5))
    detected, ids, _ = detector.detectMarkers(frame)
    corners = [c[0] for c, i in zip(detected, ids.flatten()) if i == 0]
    if len(corners) != 1:
        raise ValueError("expected one AprilTag 16h5 ID0")
    raw = np.asarray(ast.literal_eval(args.raw), dtype=float)[[1, 0, 3, 2]]
    pc = np.asarray(corners[0], dtype=float)[[3, 2, 1, 0]]
    refined = cv2.cornerSubPix(frame, pc.astype(np.float32).reshape(4, 1, 2),
                               (2, 2), (-1, -1),
                               (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
                                30, 0.001)).reshape(4, 2)
    for label, points in (("CanMV integer", raw), ("OpenCV detector", pc),
                          ("OpenCV subpixel", refined)):
        pose = estimate_marker_pose(points.tolist(), 20.0)
        second = pose["T_camera_marker_second"]
        print("%s: points=%s err=%.4f px ratio=%.3f branch_angle=%s" % (
            label, np.round(points, 3).tolist(), pose["reproj_err_px"],
            pose["ambiguity_ratio"],
            "%.2f deg" % rotation_difference_deg(pose["T_camera_marker"], second)
            if second is not None else "none"))


if __name__ == "__main__":
    main()
