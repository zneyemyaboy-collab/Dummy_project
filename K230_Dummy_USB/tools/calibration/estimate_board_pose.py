#!/usr/bin/env python3
"""由同一静止相机姿态的图像求标定板 ``T_camera_board``。"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path

import cv2
import numpy as np

try:
    from .board_model import load_board_manifest, make_board, make_dictionary
    from .calibrate_intrinsics import collect_image_paths
except ImportError:
    from board_model import load_board_manifest, make_board, make_dictionary
    from calibrate_intrinsics import collect_image_paths


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(65536), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _load_intrinsics(path: str | Path):
    source = Path(path)
    data = json.loads(source.read_text(encoding="utf-8"))
    if not data.get("quality", {}).get("accepted", False):
        raise ValueError("相机内参未通过质量验收")
    matrix = np.asarray(data["camera_matrix"], dtype=np.float64)
    distortion = np.asarray(data["dist_coeffs"], dtype=np.float64)
    if matrix.shape != (3, 3) or distortion.size < 4:
        raise ValueError("相机内参矩阵格式错误")
    return source, data, matrix, distortion


def _board_points_by_id(board) -> dict[int, np.ndarray]:
    ids = np.asarray(board.getIds(), dtype=np.int32).reshape(-1)
    points = np.asarray(board.getObjPoints(), dtype=np.float32)
    return {int(marker_id): points[index]
            for index, marker_id in enumerate(ids)}


def _rotation_delta_deg(reference: np.ndarray, actual: np.ndarray) -> float:
    """返回两个旋转矩阵之间的最小夹角。"""

    cosine = (float(np.trace(reference.T @ actual)) - 1.0) * 0.5
    return math.degrees(math.acos(float(np.clip(cosine, -1.0, 1.0))))


def solve_board_pose(image_paths, intrinsics_path, board_manifest_path,
                     min_markers: int = 8, corner_refinement: str = 'none'):
    if min_markers < 4:
        raise ValueError("min_markers 不能小于 4")
    intrinsics_file, intrinsics, camera_matrix, distortion = (
        _load_intrinsics(intrinsics_path))
    manifest = load_board_manifest(board_manifest_path)
    board = make_board(manifest["board"])
    points_by_id = _board_points_by_id(board)
    methods = {'none': cv2.aruco.CORNER_REFINE_NONE,
               'subpix': cv2.aruco.CORNER_REFINE_SUBPIX,
               'apriltag': cv2.aruco.CORNER_REFINE_APRILTAG}
    if corner_refinement not in methods:
        raise ValueError('Unknown corner refinement method')
    parameters = cv2.aruco.DetectorParameters()
    parameters.cornerRefinementMethod = methods[corner_refinement]
    detector = cv2.aruco.ArucoDetector(
        make_dictionary(manifest["board"]["dictionary"]),
        parameters,
    )
    all_object = []
    all_image = []
    frames = []
    unique_ids = set()
    expected_size = (
        int(intrinsics["image"]["width"]),
        int(intrinsics["image"]["height"]),
    )
    for image_path in image_paths:
        image_path = Path(image_path).resolve()
        color = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
        frame = None if color is None else cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
        if frame is None:
            raise ValueError("无法读取图片: %s" % image_path)
        actual_size = (int(frame.shape[1]), int(frame.shape[0]))
        if actual_size != expected_size:
            raise ValueError(
                "图片尺寸不匹配: %s=%s，内参要求=%s" %
                (image_path, actual_size, expected_size))
        corners, ids, _ = detector.detectMarkers(frame)
        frame_count = 0
        frame_object = []
        frame_image = []
        if ids is not None:
            for marker_corners, marker_id in zip(corners, ids.reshape(-1)):
                marker_id = int(marker_id)
                if marker_id not in points_by_id:
                    continue
                all_object.extend(points_by_id[marker_id])
                all_image.extend(np.asarray(marker_corners).reshape(4, 2))
                frame_object.extend(points_by_id[marker_id])
                frame_image.extend(np.asarray(marker_corners).reshape(4, 2))
                unique_ids.add(marker_id)
                frame_count += 1
        if frame_count < min_markers:
            raise ValueError(
                "每张固定标定板照片至少需要识别 %d 个标签: %s=%d" %
                (min_markers, image_path, frame_count))
        frame_object = np.asarray(frame_object, dtype=np.float32)
        frame_image = np.asarray(frame_image, dtype=np.float32)
        # 所有点共面，直接用完整且已知的标签对应关系求解。对同一静止
        # 平面的多帧重复点使用 RANSAC，可能随机落入错误的平面位姿分支。
        success, frame_rvec, frame_tvec = cv2.solvePnP(
            frame_object,
            frame_image,
            camera_matrix,
            distortion,
            flags=cv2.SOLVEPNP_ITERATIVE,
        )
        if not success:
            raise RuntimeError("单帧 solvePnP 失败: %s" % image_path)
        frame_projected, _ = cv2.projectPoints(
            frame_object, frame_rvec, frame_tvec,
            camera_matrix, distortion)
        frame_delta = frame_projected.reshape(-1, 2) - frame_image
        frame_rms = math.sqrt(float(np.mean(np.sum(
            frame_delta * frame_delta, axis=1))))
        frame_rotation, _ = cv2.Rodrigues(frame_rvec)
        frames.append({
            "file": str(image_path),
            "sha256": _sha256(image_path),
            "markers": frame_count,
            "reprojection_rms_px": frame_rms,
            "rvec": frame_rvec.reshape(3).tolist(),
            "tvec_mm": frame_tvec.reshape(3).tolist(),
            "_rotation": frame_rotation,
            "_translation": frame_tvec.reshape(3),
        })
    if len(unique_ids) < min_markers:
        raise ValueError("至少需要识别到 %d 个不同标签" % min_markers)
    object_points = np.asarray(all_object, dtype=np.float32)
    image_points = np.asarray(all_image, dtype=np.float32)
    success, rvec, tvec = cv2.solvePnP(
        object_points,
        image_points,
        camera_matrix,
        distortion,
        flags=cv2.SOLVEPNP_ITERATIVE,
    )
    if not success:
        raise RuntimeError("solvePnP 未得到当前静止姿态下的标定板位姿")
    rvec, tvec = cv2.solvePnPRefineLM(
        object_points,
        image_points,
        camera_matrix,
        distortion,
        rvec,
        tvec,
    )
    projected, _ = cv2.projectPoints(
        object_points, rvec, tvec,
        camera_matrix, distortion)
    delta = projected.reshape(-1, 2) - image_points
    rms = math.sqrt(float(np.mean(np.sum(delta * delta, axis=1))))
    point_errors = np.linalg.norm(delta, axis=1)
    inlier_mask = point_errors <= 2.0
    rotation, _ = cv2.Rodrigues(rvec)
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = rotation
    transform[:3, 3] = tvec.reshape(3)
    inverse = np.linalg.inv(transform)
    inlier_points = int(np.count_nonzero(inlier_mask))
    inlier_ratio = float(inlier_points / len(object_points))
    max_translation_delta = 0.0
    max_rotation_delta = 0.0
    for frame in frames:
        translation_delta = float(np.linalg.norm(
            frame["_translation"] - tvec.reshape(3)))
        rotation_delta = _rotation_delta_deg(
            rotation, frame["_rotation"])
        frame["translation_delta_mm"] = translation_delta
        frame["rotation_delta_deg"] = rotation_delta
        max_translation_delta = max(max_translation_delta, translation_delta)
        max_rotation_delta = max(max_rotation_delta, rotation_delta)
        del frame["_rotation"]
        del frame["_translation"]
    accepted = (
        rms <= 1.5 and
        inlier_ratio >= 0.8 and
        max_translation_delta <= 2.0 and
        max_rotation_delta <= 0.5
    )
    return {
        "schema_version": 1,
        "corner_refinement": corner_refinement,
        "length_unit": "mm",
        "transform_convention": "column_vector; p_camera=T_camera_board*p_board",
        "T_camera_board": transform.tolist(),
        "T_board_camera": inverse.tolist(),
        "rvec": rvec.reshape(3).tolist(),
        "tvec_mm": tvec.reshape(3).tolist(),
        "quality": {
            "accepted": accepted,
            "reprojection_rms_px": rms,
            "inlier_ratio": inlier_ratio,
            "inlier_points": inlier_points,
            "total_points": int(len(object_points)),
            "unique_markers": int(len(unique_ids)),
            "minimum_markers_required": int(min_markers),
            "max_frame_translation_delta_mm": max_translation_delta,
            "max_frame_rotation_delta_deg": max_rotation_delta,
            "thresholds": {
                "reprojection_rms_px": 1.5,
                "point_inlier_ratio": 0.8,
                "frame_translation_delta_mm": 2.0,
                "frame_rotation_delta_deg": 0.5,
            },
        },
        "frames": frames,
        "intrinsics": {
            "path": str(intrinsics_file.resolve()),
            "sha256": _sha256(intrinsics_file),
            "model": intrinsics["model"],
        },
        "board": {
            "path": str(Path(board_manifest_path).resolve()),
            "sha256": manifest["manifest_sha256"],
            "coordinate_system": manifest["coordinate_system"],
        },
    }


def main() -> None:
    parser = argparse.ArgumentParser(
        description="求当前静止相机姿态下的 T_camera_board")
    parser.add_argument("--images", required=True)
    parser.add_argument(
        "--intrinsics",
        default="calibration_data/results/camera_intrinsics.json")
    parser.add_argument(
        "--board",
        default="calibration_data/board/apriltag_36h11_5x6_a4.json")
    parser.add_argument(
        "--output",
        default="calibration_data/results/board_pose_camera.json")
    parser.add_argument("--min-markers", type=int, default=8)
    arguments = parser.parse_args()
    result = solve_board_pose(
        collect_image_paths(arguments.images),
        arguments.intrinsics,
        arguments.board,
        min_markers=arguments.min_markers,
    )
    destination = Path(arguments.output)
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print("标定板相机位姿：%s" % destination)
    print("标签=%d  内点率=%.1f%%  RMS=%.4f px  帧漂移=%.3f mm/%.3f deg  验收=%s" % (
        result["quality"]["unique_markers"],
        result["quality"]["inlier_ratio"] * 100.0,
        result["quality"]["reprojection_rms_px"],
        result["quality"]["max_frame_translation_delta_mm"],
        result["quality"]["max_frame_rotation_delta_deg"],
        "通过" if result["quality"]["accepted"] else "未通过",
    ))
    if not result["quality"]["accepted"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
