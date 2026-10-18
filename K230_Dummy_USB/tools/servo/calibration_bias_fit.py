#!/usr/bin/env python3
"""离线分析：哪种模型修正能让主观察位与后撤位同时对上标签格真值（只读已有记录，不连设备）。

    .venv-workbench/Scripts/python.exe tools/servo/calibration_bias_fit.py

数据：build/servo_align/truth_runs.txt 列出的对准记录（方块精确放在标签格中心）。每条给两个视角：
* 主观察位 BOARD_OBSERVATION_POSES[0]：观测框 ≈ 拟合结果的投影框（拟合残差 ≤ 0.5 px）；
* 后撤位：闭环前静止 5 帧的实际色块框（result.initial_box），关节为到位实测角 params.q_s。
用真值方块位置（标签格中心、纸面 z = 0～−25）按候选修正后的模型投影，与两个视角的观测框中心比较。
候选：
  mount6  相机安装位姿小修正（旋转 3 + 平移 3，作用在 T_wrist_camera 上）
  joint3  J1/J2/J3 零点偏移
  joint5  J1～J5 零点偏移
  both    mount6 + joint3
每个候选报告拟合残差与留一法（逐个留出一个标签格）预测残差（像素与按约 2 px/mm 换算的毫米）。
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.calibration.dummy_fk import forward_kinematics  # noqa: E402
from tools.grasp.cube_localization import MODEL_PATH  # noqa: E402

RUNS = ROOT / "build" / "servo_align" / "truth_runs.txt"
OBSERVATION_POSE = np.array([0.0, -45.0, 150.0, 2.742609, 10.0, 0.0])


def tag_center(tag):
    return np.array([15.0 + 38.0 * (tag % 5), 15.0 + 38.0 * (tag // 5)])


def camera_transform(joints, model, mount_delta=None):
    wrist = np.asarray(forward_kinematics(joints)["T_base_wrist_before_j6"], float)
    mount = np.asarray(model["T_wrist_camera_at_j5_60"], float)
    if mount_delta is not None:
        d = np.eye(4)
        d[:3, :3] = Rotation.from_rotvec(np.radians(mount_delta[:3])).as_matrix()
        d[:3, 3] = mount_delta[3:]
        mount = mount @ d
    fraction = (joints[4] - float(model["j5_pivot_deg"])) / float(model["j5_scale_deg"])
    delta = np.eye(4)
    delta[:3, :3] = Rotation.from_rotvec(np.radians(model["delta_rotation_slope_rotvec_deg"]) * fraction).as_matrix()
    delta[:3, 3] = np.asarray(model["delta_translation_slope_mm"], float) * fraction
    return wrist @ mount @ delta


def project_box(xy, yaw_deg, joints, model, mount_delta=None):
    a = np.radians(yaw_deg)
    rot = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    board = np.asarray(model["T_base_board"], float)
    pts = np.array([[*(rot @ [dx, dy] + xy), z, 1.0] for dx in (-12.5, 12.5)
                    for dy in (-12.5, 12.5) for z in (-25.0, 0.0)])
    cam = (np.linalg.inv(camera_transform(joints, model, mount_delta)) @ (board @ pts.T)).T[:, :3]
    uv = cam[:, :2] / cam[:, 2, None]
    r2 = np.sum(uv * uv, axis=1)
    k1, k2 = model["dist_coeffs"][:2]
    uv = uv * (1 + k1 * r2 + k2 * r2 ** 2)[:, None]
    k = np.asarray(model["camera_matrix"], float)
    px = uv * [k[0, 0], k[1, 1]] + [k[0, 2], k[1, 2]]
    return np.array([px[:, 0].min(), px[:, 1].min(), px[:, 0].max(), px[:, 1].max()])


def center(box):
    return np.array([(box[0] + box[2]) / 2, (box[1] + box[3]) / 2])


def load_samples(runs=RUNS, model=None):
    model = model or json.loads(Path(MODEL_PATH).read_text(encoding="utf-8"))
    samples = []
    for line in Path(runs).read_text(encoding="utf-8").split("\n"):
        if not line.strip():
            continue
        tag, color, name = line.split()
        r = json.loads((Path(runs).parent / name).read_text(encoding="utf-8"))
        yaw = float(r.get("cube_yaw_deg", 0.0))
        fit_xy = np.asarray(r["cube_board_mm"][:2], float)
        samples.append({
            "tag": int(tag), "color": color, "truth": tag_center(int(tag)), "yaw": yaw,
            "views": [
                {"name": "main", "q": OBSERVATION_POSE,
                 "observed": center(project_box(fit_xy, yaw, OBSERVATION_POSE, model))},
                {"name": "standoff", "q": np.asarray(r["params"]["q_s"], float),
                 "observed": center(np.asarray(r["result"]["initial_box"], float))},
            ]})
    return samples, model


CANDIDATES = {"none": 0, "mount6": 6, "joint3": 3, "joint5": 5, "both": 9}


def unpack(kind, p):
    mount, joints = None, np.zeros(6)
    if kind == "mount6":
        mount = p
    elif kind == "joint3":
        joints[:3] = p
    elif kind == "joint5":
        joints[:5] = p
    elif kind == "both":
        mount, joints[:3] = p[:6], p[6:]
    return mount, joints


def residuals(kind, p, samples, model):
    mount, dq = unpack(kind, p)
    out = []
    for s in samples:
        for v in s["views"]:
            out.append(center(project_box(s["truth"], s["yaw"], v["q"] + dq, model, mount)) - v["observed"])
    return np.concatenate(out)


def fit(kind, samples, model):
    n = CANDIDATES[kind]
    if n == 0:
        return np.zeros(0)
    # Small-correction prior keeps 28 equations from fitting nonsense.
    prior = 1e-3
    result = least_squares(lambda p: np.r_[residuals(kind, p, samples, model), prior * p],
                           np.zeros(n), x_scale=1.0, max_nfev=400)
    return result.x


def per_view_rms(res):
    pairs = res.reshape(-1, 2, 2)                     # sample, view, (u, v)
    return {name: float(np.sqrt(np.mean(np.sum(pairs[:, i] ** 2, axis=1))))
            for i, name in enumerate(("main", "standoff"))}


def evaluate(samples, model, px_per_mm=2.1):
    report = {}
    for kind in CANDIDATES:
        p = fit(kind, samples, model)
        fit_res = residuals(kind, p, samples, model)
        loo = []
        for i in range(len(samples)):
            train = samples[:i] + samples[i + 1:]
            q = fit(kind, train, model)
            loo.append(residuals(kind, q, [samples[i]], model))
        loo = np.concatenate(loo)
        mount, dq = unpack(kind, p)
        report[kind] = {
            "params": None if not len(p) else {
                "mount_rotvec_deg": None if mount is None else np.round(mount[:3], 3).tolist(),
                "mount_translation_mm": None if mount is None else np.round(mount[3:6], 2).tolist(),
                "joint_offsets_deg": np.round(dq[:5], 3).tolist()},
            "fit_rms_px": {k: round(v, 2) for k, v in per_view_rms(fit_res).items()},
            "loo_rms_px": {k: round(v, 2) for k, v in per_view_rms(loo).items()},
            "loo_rms_mm_approx": {k: round(v / px_per_mm, 2) for k, v in per_view_rms(loo).items()}}
    return report


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf8")
    samples, model = load_samples()
    print("样本：%d 个标签格（%s）" % (len(samples), ", ".join("%d%s" % (s["tag"], s["color"][0]) for s in samples)))
    report = evaluate(samples, model)
    for kind, r in report.items():
        print("%-7s 拟合 %s  留一 %s px ≈ %s mm  %s" % (kind, r["fit_rms_px"], r["loo_rms_px"],
                                                    r["loo_rms_mm_approx"], r["params"] or ""))
    out = ROOT / "build" / "servo_align" / "calibration_bias_fit.json"
    out.write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
    print("结果：", out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
