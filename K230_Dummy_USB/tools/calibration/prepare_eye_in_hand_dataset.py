#!/usr/bin/env python3
"""把带同步关节角的末端相机照片整理成 Eye-in-Hand 样本集。"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path

try:
    from .calibrate_intrinsics import collect_image_paths
    from .estimate_board_pose import solve_board_pose
except ImportError:
    from calibrate_intrinsics import collect_image_paths
    from estimate_board_pose import solve_board_pose


def _relative_path(path: Path, parent: Path) -> str:
    return Path(os.path.relpath(path.resolve(), parent.resolve())).as_posix()


def prepare(images, intrinsics, board, output_dir,
            dataset_path, check_count: int, min_markers: int = 8) -> dict:
    image_paths = [Path(path).resolve()
                   for path in collect_image_paths(images)]
    if check_count < 2:
        raise ValueError("至少需要 2 个独立 check 姿态")
    if len(image_paths) - check_count < 6:
        raise ValueError("至少需要 6 个 fit 姿态和 2 个独立 check 姿态")
    output_dir = Path(output_dir).resolve()
    dataset_path = Path(dataset_path).resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    dataset_path.parent.mkdir(parents=True, exist_ok=True)

    samples = []
    for index, image_path in enumerate(image_paths):
        metadata_path = image_path.with_suffix(".json")
        if not metadata_path.exists():
            raise ValueError("照片缺少同步元数据: %s" % metadata_path)
        metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
        if metadata.get("camera_mount") != "eye_in_hand":
            raise ValueError("照片不是 Eye-in-Hand 同步样本: %s" % image_path)
        if metadata.get("board_fixed_in_base") is not True:
            raise ValueError("样本未声明标定板固定: %s" % image_path)
        joints = metadata.get("joints_deg")
        if not isinstance(joints, list) or len(joints) != 6:
            raise ValueError("样本缺少 6 个同步关节角: %s" % image_path)

        pose = solve_board_pose(
            [image_path], intrinsics, board, min_markers=min_markers)
        if not pose["quality"]["accepted"]:
            raise ValueError("单姿态标定板位姿未通过验收: %s" % image_path)
        pose_path = output_dir / (image_path.stem + "_board_pose.json")
        pose_path.write_text(
            json.dumps(pose, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )
        role = "check" if index >= len(image_paths) - check_count else "fit"
        samples.append({
            "name": image_path.stem,
            "role": role,
            "joints_deg": list(map(float, joints)),
            "image": _relative_path(image_path, dataset_path.parent),
            "board_pose": _relative_path(pose_path, dataset_path.parent),
        })

    dataset = {
        "schema_version": 1,
        "camera_mount": "eye_in_hand",
        "camera_mount_frame": "wrist_before_j6",
        "board_fixed_in_base": True,
        "minimum_markers_per_pose": int(min_markers),
        "collection_rule": (
            "Each image is bound to joints_deg from the same fully stopped "
            "pose; the board remains fixed while the robot-mounted camera moves."),
        "intrinsics": str(Path(intrinsics)),
        "board": str(Path(board)),
        "samples": samples,
    }
    dataset_path.write_text(
        json.dumps(dataset, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    return dataset


def main() -> None:
    parser = argparse.ArgumentParser(
        description="整理末端相机照片、同步关节角和逐姿态标定板位姿")
    parser.add_argument("--images", required=True)
    parser.add_argument(
        "--intrinsics",
        default="calibration_data/results/camera_intrinsics.json")
    parser.add_argument(
        "--board",
        default="calibration_data/board/apriltag_36h11_5x6_a4.json")
    parser.add_argument(
        "--pose-dir",
        default="calibration_data/eye_in_hand/poses")
    parser.add_argument(
        "--output",
        default="calibration_data/eye_in_hand/samples.json")
    parser.add_argument("--check-count", type=int, default=2)
    parser.add_argument(
        "--min-markers", type=int, default=8,
        help="每个高倾角姿态至少检测到的完整标签数（不得小于 4）")
    arguments = parser.parse_args()
    dataset = prepare(
        arguments.images,
        arguments.intrinsics,
        arguments.board,
        arguments.pose_dir,
        arguments.output,
        arguments.check_count,
        arguments.min_markers,
    )
    fit_count = sum(item["role"] == "fit" for item in dataset["samples"])
    check_count = sum(item["role"] == "check" for item in dataset["samples"])
    print("Eye-in-Hand 样本集：%s" % arguments.output)
    print("fit=%d  check=%d  标定板位姿=%s" %
          (fit_count, check_count, arguments.pose_dir))


if __name__ == "__main__":
    main()
