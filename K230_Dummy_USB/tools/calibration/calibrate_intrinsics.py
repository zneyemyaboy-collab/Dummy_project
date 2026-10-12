#!/usr/bin/env python3
"""从 AprilTag GridBoard 图片求 K230 相机内参和畸变。"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Iterable

import cv2
import numpy as np

try:
    from .board_model import load_board_manifest, make_board, make_dictionary
except ImportError:
    from board_model import (  # type: ignore
        load_board_manifest, make_board, make_dictionary)


IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp"}

# 400x240 的低分辨率图像不足以稳定估计自由 k3 和切向畸变。实测自由五参数
# 模型会在几乎不降低重投影误差的情况下产生很大的高阶系数。固定 p1、p2、k3
# 后保留 k1、k2，能避免高阶过拟合，并符合当前固定镜头/硬件缩放通道的用途。
CALIBRATION_FLAGS = cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K3
CALIBRATION_MODEL = "opencv_pinhole_k1_k2"
MAX_ACCEPTED_RMS_PX = 1.0
MAX_ACCEPTED_VIEW_RMS_PX = 1.5


def collect_image_paths(source: str | Path) -> list[Path]:
    path = Path(source)
    if path.is_dir():
        images = [item for item in path.iterdir()
                  if item.is_file() and item.suffix.lower() in IMAGE_SUFFIXES]
    elif path.is_file():
        images = [path]
    else:
        images = [Path(item) for item in sorted(path.parent.glob(path.name))]
    images = sorted(item.resolve() for item in images)
    if not images:
        raise ValueError("没有找到标定图片: %s" % source)
    return images


def detect_observations(image_paths: Iterable[Path], manifest: dict,
                        min_markers: int = 8,
                        debug_dir: str | Path | None = None,
                        corner_refinement: str = 'none'):
    if min_markers < 4:
        raise ValueError("min_markers 不能小于 4")
    config = manifest["board"]
    methods = {'none': cv2.aruco.CORNER_REFINE_NONE,
               'subpix': cv2.aruco.CORNER_REFINE_SUBPIX,
               'apriltag': cv2.aruco.CORNER_REFINE_APRILTAG}
    if corner_refinement not in methods:
        raise ValueError('Unknown corner refinement method')
    parameters = cv2.aruco.DetectorParameters()
    parameters.cornerRefinementMethod = methods[corner_refinement]
    detector = cv2.aruco.ArucoDetector(
        make_dictionary(config["dictionary"]),
        parameters,
    )
    valid_ids = set(range(
        config["first_id"],
        config["first_id"] + config["columns"] * config["rows"],
    ))
    output_dir = Path(debug_dir) if debug_dir else None
    if output_dir is not None:
        output_dir.mkdir(parents=True, exist_ok=True)

    observations = []
    image_size = None
    rejected = []
    for image_path in image_paths:
        frame = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
        if frame is None:
            rejected.append({"file": str(image_path), "reason": "读取失败"})
            continue
        current_size = (int(frame.shape[1]), int(frame.shape[0]))
        if image_size is None:
            image_size = current_size
        elif image_size != current_size:
            raise ValueError(
                "图片尺寸不一致: %s=%s，期望=%s" %
                (image_path, current_size, image_size))

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = detector.detectMarkers(gray)
        if ids is None:
            ids = np.empty((0, 1), dtype=np.int32)
            corners = []
        selected_corners = []
        selected_ids = []
        for marker_corners, marker_id in zip(corners, ids.reshape(-1)):
            if int(marker_id) in valid_ids:
                selected_corners.append(
                    np.asarray(marker_corners, dtype=np.float32))
                selected_ids.append(int(marker_id))

        if len(selected_ids) < min_markers:
            rejected.append({
                "file": str(image_path),
                "reason": "仅识别到 %d 个有效标签" % len(selected_ids),
            })
        else:
            observations.append({
                "file": str(image_path),
                "corners": selected_corners,
                "ids": np.asarray(selected_ids, dtype=np.int32).reshape(-1, 1),
            })

        if output_dir is not None:
            overlay = frame.copy()
            if selected_ids:
                cv2.aruco.drawDetectedMarkers(
                    overlay, selected_corners,
                    np.asarray(selected_ids, dtype=np.int32).reshape(-1, 1))
            cv2.imwrite(str(output_dir / image_path.name), overlay)

    if image_size is None:
        raise ValueError("所有图片均读取失败")
    return observations, image_size, rejected


def _view_reprojection_errors(observations, board, camera_matrix,
                              dist_coeffs, rvecs, tvecs):
    ids = np.asarray(board.getIds(), dtype=np.int32).reshape(-1)
    object_points = np.asarray(board.getObjPoints(), dtype=np.float32)
    by_id = {int(marker_id): object_points[index]
             for index, marker_id in enumerate(ids)}
    results = []
    for index, observation in enumerate(observations):
        object_rows = []
        image_rows = []
        for marker_corners, marker_id in zip(
                observation["corners"], observation["ids"].reshape(-1)):
            object_rows.extend(by_id[int(marker_id)])
            image_rows.extend(np.asarray(marker_corners).reshape(4, 2))
        object_array = np.asarray(object_rows, dtype=np.float32)
        image_array = np.asarray(image_rows, dtype=np.float32)
        projected, _ = cv2.projectPoints(
            object_array, rvecs[index], tvecs[index],
            camera_matrix, dist_coeffs)
        delta = projected.reshape(-1, 2) - image_array
        rms = math.sqrt(float(np.mean(np.sum(delta * delta, axis=1))))
        results.append({
            "file": observation.get("file", "synthetic-%d" % index),
            "markers": int(len(observation["ids"])),
            "points": int(len(image_array)),
            "rms_px": rms,
        })
    return results


def calibrate_observations(observations, image_size, board,
                           flags: int = CALIBRATION_FLAGS):
    if len(observations) < 3:
        raise ValueError("至少需要 3 帧有效观测才能求内参")
    all_corners = []
    all_ids = []
    counters = []
    for observation in observations:
        all_corners.extend(observation["corners"])
        all_ids.append(np.asarray(observation["ids"], dtype=np.int32))
        counters.append(len(observation["ids"]))
    rms, camera_matrix, dist_coeffs, rvecs, tvecs = (
        cv2.aruco.calibrateCameraAruco(
            all_corners,
            np.concatenate(all_ids, axis=0),
            np.asarray(counters, dtype=np.int32),
            board,
            tuple(image_size),
            None,
            None,
            flags=flags,
        )
    )
    per_view = _view_reprojection_errors(
        observations, board, camera_matrix, dist_coeffs, rvecs, tvecs)
    return {
        "rms_px": float(rms),
        "camera_matrix": np.asarray(camera_matrix, dtype=float).tolist(),
        "dist_coeffs": np.asarray(dist_coeffs, dtype=float).reshape(-1).tolist(),
        "per_view": per_view,
        "valid_frames": len(observations),
        "image_width": int(image_size[0]),
        "image_height": int(image_size[1]),
    }


def solve(images: str | Path, board_manifest: str | Path,
          output_path: str | Path, min_frames: int = 10,
          min_markers: int = 8, rotate_180: bool = True,
          debug_dir: str | Path | None = None,
          corner_refinement: str = 'none') -> dict:
    manifest = load_board_manifest(board_manifest)
    image_paths = collect_image_paths(images)
    observations, image_size, rejected = detect_observations(
        image_paths, manifest, min_markers=min_markers,
        debug_dir=debug_dir, corner_refinement=corner_refinement)
    if len(observations) < min_frames:
        raise ValueError(
            "有效标定图片不足: %d < %d；被拒绝=%d" %
            (len(observations), min_frames, len(rejected)))
    result = calibrate_observations(
        observations, image_size, make_board(manifest["board"]))
    max_view_rms = max(item["rms_px"] for item in result["per_view"])
    quality_accepted = (
        result["rms_px"] <= MAX_ACCEPTED_RMS_PX and
        max_view_rms <= MAX_ACCEPTED_VIEW_RMS_PX
    )
    output = {
        "schema_version": 1,
        "model": CALIBRATION_MODEL,
        "corner_refinement": corner_refinement,
        "model_constraints": {
            "estimated": ["fx", "fy", "cx", "cy", "k1", "k2"],
            "fixed_zero": ["p1", "p2", "k3"],
            "opencv_flags": int(CALIBRATION_FLAGS),
        },
        "image": {
            "width": result["image_width"],
            "height": result["image_height"],
            "rotate_180": bool(rotate_180),
            "channel": 2,
            "pixel_format": "RGB565",
        },
        "camera_matrix": result["camera_matrix"],
        "dist_coeffs": result["dist_coeffs"],
        "rms_px": result["rms_px"],
        "quality": {
            "accepted": bool(quality_accepted),
            "max_view_rms_px": float(max_view_rms),
            "thresholds": {
                "overall_rms_px": MAX_ACCEPTED_RMS_PX,
                "max_view_rms_px": MAX_ACCEPTED_VIEW_RMS_PX,
            },
        },
        "valid_frames": result["valid_frames"],
        "rejected_frames": rejected,
        "per_view": result["per_view"],
        "board_manifest": {
            "path": manifest["manifest_path"],
            "sha256": manifest["manifest_sha256"],
            "config": manifest["board"],
        },
    }
    destination = Path(output_path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(
        json.dumps(output, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    return output


def main() -> None:
    parser = argparse.ArgumentParser(description="求解 K230 相机内参")
    parser.add_argument("--images", default="calibration_data/intrinsics")
    parser.add_argument(
        "--board",
        default="calibration_data/board/apriltag_36h11_5x6_a4.json")
    parser.add_argument(
        "--output",
        default="calibration_data/results/camera_intrinsics.json")
    parser.add_argument("--min-frames", type=int, default=10)
    parser.add_argument("--min-markers", type=int, default=8)
    parser.add_argument("--debug-dir")
    parser.add_argument(
        "--rotate-180", action=argparse.BooleanOptionalAction, default=True,
        help="记录采集图像是否使用当前工程的 180 度翻转")
    arguments = parser.parse_args()
    result = solve(
        arguments.images, arguments.board, arguments.output,
        min_frames=arguments.min_frames,
        min_markers=arguments.min_markers,
        rotate_180=arguments.rotate_180,
        debug_dir=arguments.debug_dir,
    )
    print("内参求解完成：%s" % arguments.output)
    print("有效帧=%d  OpenCV RMS=%.4f px" %
          (result["valid_frames"], result["rms_px"]))
    print("最差单帧 RMS=%.4f px  质量验收=%s" % (
        result["quality"]["max_view_rms_px"],
        "通过" if result["quality"]["accepted"] else "未通过",
    ))
    if not result["quality"]["accepted"]:
        print("警告：标定质量未达到阈值，请检查板面平整度、清晰度和采集姿态。")


if __name__ == "__main__":
    main()

