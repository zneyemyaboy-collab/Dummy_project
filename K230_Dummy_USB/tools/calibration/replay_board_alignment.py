#!/usr/bin/env python3
"""离线复放：用历史照片的 AprilTag 角点检查当前活动相机链。

只读取已保存的照片和关节记录，不打开串口，也不修改任何标定文件。
每张照片输出两组数值：

* ``pnp_rms_px``：只用本帧标签单独求纸面位姿的重投影误差，
  反映检测本身是否可信；
* ``model_rms_px``：用活动的 T_base_board、相机安装外参和该帧关节角
  直接预测标签角点，再与检测值比较，反映整条坐标链是否仍然成立。

``--fit`` 在选定照片上分别拟合几类单一假设（纸面整体移动、相机安装
变化、各关节零位变化），并按姿态做留一验证，用来判断失准来源。
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.calibration.board_model import (  # noqa: E402
    load_board_manifest, make_board, make_dictionary,
)
from tools.calibration.dummy_fk import forward_kinematics  # noqa: E402

from tools.active_calibration import VISION_MODEL_PATH  # noqa: E402
MODEL_PATH = VISION_MODEL_PATH
BOARD_MANIFEST = ROOT / "calibration_data/board/apriltag_36h11_5x6_a4.json"
IMAGE_SUFFIXES = (".jpg", ".png", ".pgm")
# 10-12 右上角蓝块的纸面顶面中心（只读重拟合值），用于把误差换算到目标处。
TARGET_BOARD_MM = np.array([157.47, 27.24, -25.0])


def _camera_transform(joints, model, joint_offsets=None, mount_delta=None):
    """与 tools.grasp.cube_localization._camera_transform 相同的相机链。"""

    joints = np.asarray(joints, float)
    if joint_offsets is not None:
        joints = joints + joint_offsets
    wrist = np.asarray(forward_kinematics(joints)["T_base_wrist_before_j6"], float)
    mount = np.asarray(model["T_wrist_camera_at_j5_60"], float)
    if mount_delta is not None:
        mount = mount @ mount_delta
    fraction = ((joints[4] - float(model["j5_pivot_deg"])) /
                float(model["j5_scale_deg"]))
    rotvec = np.radians(model["delta_rotation_slope_rotvec_deg"]) * fraction
    delta = np.eye(4)
    delta[:3, :3] = Rotation.from_rotvec(rotvec).as_matrix()
    delta[:3, 3] = np.asarray(model["delta_translation_slope_mm"], float) * fraction
    return wrist @ mount @ delta


def _pose_delta(vector):
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_rotvec(np.radians(vector[:3])).as_matrix()
    transform[:3, 3] = vector[3:6]
    return transform


def _metadata(image: Path):
    """返回 (关节角, 记录来源)；没有同步关节记录的照片跳过。"""

    sidecar = image.with_suffix(".json")
    if sidecar.exists():
        try:
            data = json.loads(sidecar.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            data = None
        if isinstance(data, dict) and data.get("joints_deg") is not None:
            return np.asarray(data["joints_deg"], float), data
    shared = image.parent / "joints.json"
    if image.suffix == ".png" and shared.exists():
        data = json.loads(shared.read_text(encoding="utf-8"))
        before = np.asarray(data["before"], float)
        after = np.asarray(data["after"], float)
        return (before + after) / 2.0, data
    return None, None


class Replay:
    def __init__(self, model_path=MODEL_PATH, refinement="apriltag"):
        self.model = json.loads(Path(model_path).read_text(encoding="utf-8"))
        self.k = np.asarray(self.model["camera_matrix"], float)
        self.dist = np.asarray(self.model["dist_coeffs"], float)
        self.T_base_board = np.asarray(self.model["T_base_board"], float)
        manifest = load_board_manifest(BOARD_MANIFEST)
        board = make_board(manifest["board"])
        ids = np.asarray(board.getIds()).reshape(-1)
        points = np.asarray(board.getObjPoints(), float)
        self.points = {int(i): points[n] for n, i in enumerate(ids)}
        parameters = cv2.aruco.DetectorParameters()
        parameters.cornerRefinementMethod = {
            "none": cv2.aruco.CORNER_REFINE_NONE,
            "subpix": cv2.aruco.CORNER_REFINE_SUBPIX,
            "apriltag": cv2.aruco.CORNER_REFINE_APRILTAG,
        }[refinement]
        self.detector = cv2.aruco.ArucoDetector(
            make_dictionary(manifest["board"]["dictionary"]), parameters)

    def detect(self, image: Path):
        frame = cv2.imread(str(image), cv2.IMREAD_GRAYSCALE)
        if frame is None or frame.shape != (240, 400):
            return None, None
        corners, ids, _ = self.detector.detectMarkers(frame)
        if ids is None:
            return np.zeros((0, 3)), np.zeros((0, 2))
        object_points, image_points = [], []
        for marker, marker_id in zip(corners, ids.reshape(-1)):
            if int(marker_id) in self.points:
                object_points.extend(self.points[int(marker_id)])
                image_points.extend(np.asarray(marker).reshape(4, 2))
        return np.asarray(object_points, float), np.asarray(image_points, float)

    def project(self, T_camera_board, object_points):
        rvec, _ = cv2.Rodrigues(T_camera_board[:3, :3])
        projected, _ = cv2.projectPoints(
            object_points, rvec, T_camera_board[:3, 3], self.k, self.dist)
        return projected.reshape(-1, 2)

    def sample(self, image: Path):
        joints, meta = _metadata(image)
        if joints is None:
            return None
        object_points, image_points = self.detect(image)
        if object_points is None or len(object_points) < 16:
            return None
        ok, rvec, tvec = cv2.solvePnP(object_points, image_points, self.k,
                                      self.dist, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            return None
        rvec, tvec = cv2.solvePnPRefineLM(object_points, image_points, self.k,
                                          self.dist, rvec, tvec)
        T_camera_board = np.eye(4)
        T_camera_board[:3, :3] = cv2.Rodrigues(rvec)[0]
        T_camera_board[:3, 3] = tvec.reshape(3)
        pnp = self.project(T_camera_board, object_points) - image_points
        T_base_camera = _camera_transform(joints, self.model)
        predicted = self.project(np.linalg.inv(T_base_camera) @ self.T_base_board,
                                 object_points) - image_points
        implied = T_base_camera @ T_camera_board
        target_old = (self.T_base_board @ np.r_[TARGET_BOARD_MM, 1])[:3]
        target_new = (implied @ np.r_[TARGET_BOARD_MM, 1])[:3]
        rotation = Rotation.from_matrix(
            self.T_base_board[:3, :3].T @ implied[:3, :3]).as_rotvec()
        return {
            "name": image.stem,
            "path": image,
            "time": datetime.fromtimestamp(image.stat().st_mtime),
            "joints": joints,
            "tags": len(object_points) // 4,
            "object_points": object_points,
            "image_points": image_points,
            "pnp_rms_px": float(np.sqrt(np.mean(np.sum(pnp ** 2, axis=1)))),
            "model_rms_px": float(np.sqrt(np.mean(np.sum(predicted ** 2, axis=1)))),
            "mean_pixel_offset": predicted.mean(axis=0) * -1.0,
            "T_base_board_implied": implied,
            "target_shift_base_mm": target_new - target_old,
            "board_rotation_deg": float(np.degrees(np.linalg.norm(rotation))),
        }


def _residuals(replay, samples, joint_offsets=None, mount_delta=None,
               board_delta=None):
    rows = []
    board = replay.T_base_board if board_delta is None else replay.T_base_board @ board_delta
    for sample in samples:
        T_base_camera = _camera_transform(sample["joints"], replay.model,
                                          joint_offsets, mount_delta)
        predicted = replay.project(np.linalg.inv(T_base_camera) @ board,
                                   sample["object_points"])
        rows.append((predicted - sample["image_points"]).reshape(-1))
    return np.concatenate(rows)


HYPOTHESES = {
    # name: (parameter names, builder(params) -> kwargs)
    "board_moved": (["rx", "ry", "rz", "x", "y", "z"],
                    lambda p: {"board_delta": _pose_delta(p)}),
    "camera_mount_moved": (["rx", "ry", "rz", "x", "y", "z"],
                           lambda p: {"mount_delta": _pose_delta(p)}),
    "joint_zero_J1": (["dJ1"], lambda p: {"joint_offsets": np.r_[p, 0, 0, 0, 0, 0]}),
    "joint_zero_J2": (["dJ2"], lambda p: {"joint_offsets": np.r_[0, p, 0, 0, 0, 0]}),
    "joint_zero_J3": (["dJ3"], lambda p: {"joint_offsets": np.r_[0, 0, p, 0, 0, 0]}),
    "joint_zero_J4": (["dJ4"], lambda p: {"joint_offsets": np.r_[0, 0, 0, p, 0, 0]}),
    "joint_zero_J5": (["dJ5"], lambda p: {"joint_offsets": np.r_[0, 0, 0, 0, p, 0]}),
    "joint_zero_J1_J5": (["dJ1", "dJ2", "dJ3", "dJ4", "dJ5"],
                         lambda p: {"joint_offsets": np.r_[p, 0]}),
}


def _rms(values):
    pairs = values.reshape(-1, 2)
    return float(np.sqrt(np.mean(np.sum(pairs ** 2, axis=1))))


def fit(replay, samples, hypothesis):
    names, build = HYPOTHESES[hypothesis]
    result = least_squares(
        lambda p: _residuals(replay, samples, **build(p)),
        np.zeros(len(names)), method="lm")
    return result.x, build


def pose_key(sample):
    return tuple(np.round(sample["joints"][:5], 0))


def run_fit(replay, samples, hypotheses):
    groups = {}
    for sample in samples:
        groups.setdefault(pose_key(sample), []).append(sample)
    report = {}
    for hypothesis in hypotheses:
        params, build = fit(replay, samples, hypothesis)
        per_image = {s["name"]: _rms(_residuals(replay, [s], **build(params)))
                     for s in samples}
        loo = {}
        if len(groups) >= 3:
            for key, held in groups.items():
                train = [s for s in samples if pose_key(s) not in {key}]
                held_params, held_build = fit(replay, train, hypothesis)
                for sample in held:
                    loo[sample["name"]] = _rms(
                        _residuals(replay, [sample], **held_build(held_params)))
        report[hypothesis] = {
            "parameters": dict(zip(HYPOTHESES[hypothesis][0],
                                   np.round(params, 3).tolist())),
            "fit_rms_px": _rms(_residuals(replay, samples, **build(params))),
            "fit_max_image_rms_px": max(per_image.values()),
            "loo_max_image_rms_px": max(loo.values()) if loo else None,
            "per_image_rms_px": per_image,
            "loo_rms_px": loo,
        }
    return report


def single_joint_fit(replay, sample, joint_index):
    """只放开一个关节零位，求该照片单独需要的偏移。"""

    def offsets(value):
        vector = np.zeros(6)
        vector[joint_index] = value
        return vector

    result = least_squares(
        lambda p: _residuals(replay, [sample], joint_offsets=offsets(p[0])),
        [0.0], method="lm")
    return float(result.x[0]), _rms(result.fun)


def write_overlay(replay, sample, joint_offsets, path):
    """红点=活动模型预测角点，绿点=加关节修正后的预测，蓝圈=实测角点。"""

    frame = cv2.cvtColor(cv2.imread(str(sample["path"]), cv2.IMREAD_GRAYSCALE),
                         cv2.COLOR_GRAY2BGR)
    for offsets, color in ((None, (0, 0, 255)), (joint_offsets, (0, 200, 0))):
        T_base_camera = _camera_transform(sample["joints"], replay.model, offsets)
        predicted = replay.project(np.linalg.inv(T_base_camera) @ replay.T_base_board,
                                   sample["object_points"])
        for point in predicted:
            cv2.circle(frame, tuple(int(round(v)) for v in point), 1, color, -1)
    for point in sample["image_points"]:
        cv2.circle(frame, tuple(int(round(v)) for v in point), 3, (255, 128, 0), 1)
    corrected = _rms(_residuals(replay, [sample], joint_offsets=joint_offsets))
    cv2.putText(frame, "red old %.1fpx  green J-offset %.1fpx" % (
        sample["model_rms_px"], corrected), (4, 232), cv2.FONT_HERSHEY_SIMPLEX,
        .4, (255, 255, 255), 1)
    cv2.imwrite(str(path), cv2.resize(frame, None, fx=2, fy=2,
                                      interpolation=cv2.INTER_NEAREST))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("paths", nargs="+", type=Path,
                        help="照片文件或目录（目录会递归查找）")
    parser.add_argument("--refinement", default="apriltag",
                        choices=("none", "subpix", "apriltag"))
    parser.add_argument("--fit", action="store_true",
                        help="在全部入选照片上拟合各单一失准假设")
    parser.add_argument("--after", help="只用该时间之后的照片拟合，格式 2026-10-11T03:30")
    parser.add_argument("--per-image-joint", type=int, choices=range(1, 6),
                        help="逐张照片单独拟合该关节零位偏移（1～5）")
    parser.add_argument("--joint-offset", nargs=6, type=float, metavar="dJ",
                        help="按给定六轴零位偏移重算每张照片误差（实际角=读数+偏移）")
    parser.add_argument("--overlay-dir", type=Path,
                        help="配合 --joint-offset，输出预测角点叠加图")
    parser.add_argument("--json", type=Path, help="把结果写入 JSON")
    arguments = parser.parse_args()

    replay = Replay(refinement=arguments.refinement)
    images = []
    for path in arguments.paths:
        if path.is_dir():
            images.extend(p for p in path.rglob("*") if p.suffix.lower() in IMAGE_SUFFIXES)
        else:
            images.append(path)
    samples = [s for s in (replay.sample(p) for p in sorted(set(images))) if s]
    samples.sort(key=lambda s: s["time"])

    print("%-16s %-34s %4s %7s %8s %-28s %s" % (
        "time", "image", "tags", "pnp_px", "model_px", "target_shift_base_mm",
        "joints_deg"))
    for s in samples:
        print("%-16s %-34s %4d %7.2f %8.2f %-28s %s" % (
            s["time"].strftime("%m-%d %H:%M:%S"), s["name"][:34], s["tags"],
            s["pnp_rms_px"], s["model_rms_px"],
            np.array2string(s["target_shift_base_mm"], precision=1,
                            suppress_small=True),
            np.array2string(s["joints"], precision=2, suppress_small=True)))

    output = {"images": [{
        "name": s["name"], "file": str(s["path"]), "time": s["time"].isoformat(),
        "joints_deg": s["joints"].tolist(), "tags": s["tags"],
        "pnp_rms_px": s["pnp_rms_px"], "model_rms_px": s["model_rms_px"],
        "target_shift_base_mm": s["target_shift_base_mm"].tolist(),
        "board_rotation_deg": s["board_rotation_deg"],
    } for s in samples]}

    if arguments.per_image_joint:
        index = arguments.per_image_joint - 1
        print("\n逐张拟合 J%d 零位偏移：" % arguments.per_image_joint)
        for s, item in zip(samples, output["images"]):
            offset, rms = single_joint_fit(replay, s, index)
            item["single_joint_fit"] = {"joint": arguments.per_image_joint,
                                        "offset_deg": offset, "rms_px": rms}
            print("%-16s %-34s dJ%d=%6.2f°  %6.2f -> %5.2f px" % (
                s["time"].strftime("%m-%d %H:%M:%S"), s["name"][:34],
                arguments.per_image_joint, offset, s["model_rms_px"], rms))

    if arguments.joint_offset:
        offsets = np.asarray(arguments.joint_offset, float)
        print("\n按偏移 %s 重算：" % offsets.tolist())
        if arguments.overlay_dir:
            arguments.overlay_dir.mkdir(parents=True, exist_ok=True)
        for s, item in zip(samples, output["images"]):
            rms = _rms(_residuals(replay, [s], joint_offsets=offsets))
            item["offset_corrected_rms_px"] = rms
            print("%-16s %-34s %6.2f -> %5.2f px" % (
                s["time"].strftime("%m-%d %H:%M:%S"), s["name"][:34],
                s["model_rms_px"], rms))
            if arguments.overlay_dir:
                write_overlay(replay, s, offsets, arguments.overlay_dir / (
                    "%s_%s_overlay.png" % (s["time"].strftime("%m%d_%H%M%S"), s["name"])))
        output["joint_offset_deg"] = offsets.tolist()

    if arguments.fit:
        chosen = samples
        if arguments.after:
            cutoff = datetime.fromisoformat(arguments.after)
            chosen = [s for s in samples if s["time"] >= cutoff]
        print("\n拟合照片 %d 张，姿态组 %d 个" % (
            len(chosen), len({pose_key(s) for s in chosen})))
        report = run_fit(replay, chosen, list(HYPOTHESES))
        for name, item in report.items():
            loo = item["loo_max_image_rms_px"]
            print("%-20s fit_rms=%6.2f px  worst_image=%6.2f px  loo_worst=%s  %s" % (
                name, item["fit_rms_px"], item["fit_max_image_rms_px"],
                "%6.2f px" % loo if loo is not None else "  n/a",
                item["parameters"]))
        output["fit"] = report
        output["fit_images"] = [s["name"] for s in chosen]

    if arguments.json:
        arguments.json.write_text(json.dumps(output, ensure_ascii=False, indent=2),
                                  encoding="utf-8")


if __name__ == "__main__":
    main()
