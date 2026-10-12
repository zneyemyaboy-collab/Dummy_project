#!/usr/bin/env python3
"""用同步 Eye-in-Hand 照片中的 AprilTag 角点验证运行时像素投影链。"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np


PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT / "canmv") not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT / "canmv"))
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from canmv.vision_geometry import VisionGeometry  # noqa: E402
try:
    from .board_model import load_board_manifest, make_board, make_dictionary
except ImportError:
    from board_model import load_board_manifest, make_board, make_dictionary


def _board_points_by_id(board) -> dict[int, np.ndarray]:
    ids = np.asarray(board.getIds(), dtype=np.int32).reshape(-1)
    points = np.asarray(board.getObjPoints(), dtype=np.float64)
    return {int(marker_id): points[index]
            for index, marker_id in enumerate(ids)}


def validate_projection(image_path: str | Path,
                        metadata_path: str | Path,
                        board_path: str | Path) -> dict:
    image_file = Path(image_path).resolve()
    metadata_file = Path(metadata_path).resolve()
    metadata = json.loads(metadata_file.read_text(encoding="utf-8"))
    if metadata.get("camera_mount") != "eye_in_hand":
        raise ValueError("元数据不是 Eye-in-Hand 同步照片")
    if metadata.get("camera_mount_frame") != "wrist_before_j6":
        raise ValueError("元数据相机安装坐标系不是 wrist_before_j6")
    joints = metadata.get("joints_deg")
    if not isinstance(joints, list) or len(joints) != 6:
        raise ValueError("元数据缺少六轴同步角度")

    manifest = load_board_manifest(board_path)
    board = make_board(manifest["board"])
    points_by_id = _board_points_by_id(board)
    detector = cv2.aruco.ArucoDetector(
        make_dictionary(manifest["board"]["dictionary"]),
        cv2.aruco.DetectorParameters(),
    )
    image = cv2.imread(str(image_file), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise ValueError("无法读取验证图片: %s" % image_file)
    corners, ids, _ = detector.detectMarkers(image)
    if ids is None or len(ids) < 4:
        raise ValueError("运行时投影验证至少需要 4 个完整标签")

    geometry = VisionGeometry()
    records = []
    unique_ids = []
    for marker_corners, marker_id in zip(corners, ids.reshape(-1)):
        marker_id = int(marker_id)
        if marker_id not in points_by_id:
            continue
        unique_ids.append(marker_id)
        pixels = np.asarray(marker_corners, dtype=np.float64).reshape(4, 2)
        expected_points = points_by_id[marker_id]
        for corner_index, (pixel, expected) in enumerate(
                zip(pixels, expected_points)):
            projection = geometry.locate_pixel(pixel, joints)
            actual = np.asarray(
                projection["board_surface_mm"], dtype=np.float64)
            expected = np.asarray(expected, dtype=np.float64)
            delta = actual - expected
            error_xy = float(np.linalg.norm(delta[:2]))
            records.append({
                "marker_id": marker_id,
                "corner_index": corner_index,
                "pixel": pixel.tolist(),
                "expected_board_mm": expected.tolist(),
                "projected_board_mm": actual.tolist(),
                "error_xy_mm": error_xy,
                "inside_board": bool(projection["inside_board"]),
            })
    if len(set(unique_ids)) < 4 or len(records) < 16:
        raise ValueError("有效标签或角点不足，无法验证运行时投影")

    errors = np.asarray(
        [record["error_xy_mm"] for record in records], dtype=np.float64)
    rms = math.sqrt(float(np.mean(errors * errors)))
    median = float(np.median(errors))
    maximum = float(np.max(errors))
    thresholds = {
        # 外参独立检查最大平移误差为 6.596 mm；运行时角点验证还叠加
        # 标定板触碰坐标误差和单帧角点检测误差，因此保留明确余量。
        "rms_xy_mm": 10.0,
        "median_xy_mm": 10.0,
        "max_xy_mm": 18.0,
    }
    accepted = (
        rms <= thresholds["rms_xy_mm"] and
        median <= thresholds["median_xy_mm"] and
        maximum <= thresholds["max_xy_mm"]
    )
    return {
        "schema_version": 1,
        "status": "accepted" if accepted else "rejected",
        "validation_type": "runtime_eye_in_hand_pixel_to_board",
        "actuation_enabled": False,
        "image": str(image_file),
        "metadata": str(metadata_file),
        "joints_deg": [float(value) for value in joints],
        "quality": {
            "accepted": accepted,
            "unique_markers": len(set(unique_ids)),
            "corner_points": len(records),
            "rms_xy_mm": rms,
            "median_xy_mm": median,
            "max_xy_mm": maximum,
            "thresholds": thresholds,
        },
        "marker_ids": sorted(set(unique_ids)),
        "points": records,
    }


def main() -> None:
    parser = argparse.ArgumentParser(
        description="用 AprilTag 已知角点验证运行时像素到 Board 投影")
    parser.add_argument("--image", required=True)
    parser.add_argument("--metadata", required=True)
    parser.add_argument(
        "--board",
        default="calibration_data/board/apriltag_36h11_5x6_a4.json")
    parser.add_argument(
        "--output",
        default="calibration_data/results/runtime_projection_validation.json")
    arguments = parser.parse_args()
    result = validate_projection(
        arguments.image, arguments.metadata, arguments.board)
    destination = Path(arguments.output)
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    quality = result["quality"]
    print("运行时投影验证：%s" % destination)
    print("标签=%d 角点=%d RMS=%.3f mm 中位=%.3f mm 最大=%.3f mm 验收=%s" % (
        quality["unique_markers"], quality["corner_points"],
        quality["rms_xy_mm"], quality["median_xy_mm"],
        quality["max_xy_mm"],
        "通过" if quality["accepted"] else "未通过",
    ))
    if not quality["accepted"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()

