"""用既有 cam_top 机位做受约束的离线估计。只写 estimates，不改变活动标定。"""

from __future__ import annotations

import argparse
import json
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np

from tools.calibration.board_model import sha256_file
from tools.calibration.cam_top_intrinsics import FLAGS, IMAGE_SIZE, MIN_VIEWS, _board_points, _points
from tools.calibration.cam_top_plane import detect
from workbench.top_camera_store import CalibrationStore


ROOT = Path(__file__).resolve().parents[2]
CENTER = (319.5, 239.5)
ASPECT = (640 / 1920) / (480 / 1080)


def _fit(rows, aspect=ASPECT, center=CENTER, k2=False):
    """默认假设 1920×1080 完整缩放到 640×480、原始像素为正方形。"""
    obj, pixels = zip(*rows)
    K = np.eye(3)
    K[0, 0], K[1, 1] = 900 * (aspect or ASPECT), 900
    K[:2, 2] = center or CENTER
    flags = FLAGS if k2 else FLAGS | cv2.CALIB_FIX_K2
    if center is not None:
        flags |= cv2.CALIB_FIX_PRINCIPAL_POINT | cv2.CALIB_USE_INTRINSIC_GUESS
    if aspect is not None:
        flags |= cv2.CALIB_FIX_ASPECT_RATIO
    rms, K, d, r, _, _, _, errors = cv2.calibrateCameraExtended(
        obj, pixels, IMAGE_SIZE, K, None, flags=flags)
    normals = np.array([cv2.Rodrigues(v)[0][:, 2] for v in r])
    angles = np.degrees(np.arccos(np.clip(normals @ normals.T, -1, 1)))
    return K, d, {"rms_px": rms, "per_view_rms_px": errors.ravel().tolist(),
                  "max_normal_angle_deg": float(angles.max())}


def _pose(row, K, d):
    obj, uv = row
    ok, r, t = cv2.solvePnP(obj, uv, K, d)
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(r)[0]
    T[:3, 3] = t.ravel()
    if (not ok or not np.isfinite(T).all() or T[2, 2] <= 0
            or (obj @ T[2, :3] + T[2, 3] <= 0).any()):
        raise ValueError("无有效的正向板位姿")
    return T


def _verify(rows, K, d, T):
    """同一组外参投影到未参与拟合的帧，毫米误差只计算板面。"""
    r = cv2.Rodrigues(T[:3, :3])[0]
    inv = np.linalg.inv(T)
    pixels, plane, centers = [], [], []
    for obj, uv in rows:
        projected = cv2.projectPoints(obj, r, T[:3, 3], K, d)[0][:, 0]
        pixels.extend(np.linalg.norm(projected - uv, axis=1))
        norm = cv2.undistortPoints(uv.reshape(-1, 1, 2), K, d)[:, 0]
        rays = np.column_stack([norm, np.ones(len(obj))]) @ inv[:3, :3].T
        hit = inv[:3, 3] - rays * (inv[2, 3] / rays[:, 2:3])
        plane.extend(np.linalg.norm(hit[:, :2] - obj[:, :2], axis=1))
        centers.append(np.linalg.inv(_pose((obj, uv), K, d))[:3, 3])
    def stats(values):
        values = np.asarray(values, float)
        return {"rms": float(np.sqrt(np.mean(values**2))), "p95": float(np.percentile(values, 95)),
                "max": float(values.max())}
    return {"frames": len(rows), "corners": len(pixels), "reprojection_px": stats(pixels),
            "board_intersection_mm": stats(plane),
            "conditional_center_repeatability_mm": stats(np.linalg.norm(centers - inv[:3, 3], axis=1))}


def _median(samples):
    result = {}
    for i in set().union(*samples):
        points = [s[i] for s in samples if i in s]
        if len(points) >= max(1, len(samples) * .10):
            result[i] = np.median(points, axis=0)
    return result


def _inputs(store, reference, previous):
    board = _board_points(store.board)
    groups = []
    w, h = store.board["board_width_mm"], store.board["board_height_mm"]
    outline = np.float32([[[0, 0], [w, 0], [w, h], [0, h]]])
    def include(path):
        obs = detect(path.read_bytes(), store.board)
        if len(obs) < 8:
            return
        xyz, uv = _points(obs, board)
        H, _ = cv2.findHomography(xyz[:, :2], uv)
        if H is None:
            return
        error = np.linalg.norm(cv2.perspectiveTransform(xyz[None, :, :2], H)[0] - uv, axis=1)
        if np.percentile(error, 95) > 4:
            return
        projected = cv2.perspectiveTransform(outline, H)[0]
        for prior, entries in groups:
            if np.linalg.norm(prior - projected, axis=1).mean() < 6:
                entries.append((path, obs))
                return
        groups.append((projected, [(path, obs)]))

    for task in ("pick_blue_cube", "pick_blue_cube_v0_archive", "pick_cube_v2_dual"):
        for folder in sorted((ROOT / "datasets" / task).glob("episode_*/cam_top")):
            files = sorted(folder.glob("*.jpg"))
            for path in dict.fromkeys(files[:1] + files[-1:]):
                include(path)
    for path in sorted(previous.glob("*.jpg")):
        include(path)
    def current(group):
        for record in reference["batches"][group]:
            path = store.root / reference["version"] / record["path"]
            if sha256_file(path) != record["sha256"]:
                raise ValueError("俯视原图校验失败")
            yield path
    now = [detect(p.read_bytes(), store.board) for p in current("fit")]
    verify = [detect(p.read_bytes(), store.board) for p in current("verify")]
    # 当前位姿始终用本次原片，不能用旧照片代替。近似机位也不能重复计权。
    current_row = _points(_median(now), board)
    H, _ = cv2.findHomography(current_row[0][:, :2], current_row[1])
    target = cv2.perspectiveTransform(outline, H)[0]
    rows, evidence = [], []
    for corners, entries in groups:
        if len(entries) < 2 or np.linalg.norm(target - corners, axis=1).mean() < 6:
            continue
        obs = _median([o for _, o in entries])
        rows.append(_points(obs, board))
        evidence.append({"images": [{"file": p.relative_to(ROOT).as_posix(), "sha256": sha256_file(p)}
                                    for p, _ in entries], "tag_count": len(obs)})
    if len(rows) < 2:
        raise ValueError("历史机位不足，不能估计焦距")
    return rows + [current_row], [_points(o, board) for o in verify], evidence


def estimate(previous, use_base=False):
    store = CalibrationStore()
    ref = store.active("plane")
    if ref is None:
        raise ValueError("需要已启用的当前平面")
    rows, verify, sources = _inputs(store, ref, previous.resolve())
    K, d, fit = _fit(rows)
    T = _pose(rows[-1], K, d)
    inv = np.linalg.inv(T)
    cases = {}
    def compare(name, data, **kwargs):
        k, dc, score = _fit(data, **kwargs)
        t = _pose(rows[-1], k, dc)
        cases[name] = {**score, "camera_matrix": k.tolist(), "dist_coeffs": dc.ravel().tolist(),
                       "center_board_mm": np.linalg.inv(t)[:3, 3].tolist(),
                       "verification_rms_px": _verify(verify, k, dc, t)["reprojection_px"]["rms"]}
    compare("free_principal_and_aspect", rows, aspect=None, center=None, k2=True)
    compare("free_principal_only", rows, center=None, k2=True)
    compare("free_aspect_only", rows, aspect=None, k2=True)
    compare("centered_with_k2", rows, k2=True)
    for dy in (-20, 20):
        compare(f"principal_y_{dy:+d}_px", rows, center=(CENTER[0], CENTER[1] + dy))
    for i in range(len(rows)):
        compare(f"omit_pose_{i}", rows[:i] + rows[i+1:])
    record = {
        "camera": "cam_top", "image": ref["image"], "board": store.board,
        "source_plane": ref["version"], "manifest_sha256": ref["manifest_sha256"],
        "status": "historical_estimate_only", "quality": {"accepted": False,
            "reason": "机位和倾角不足，光心与焦距不能独立确定。只可用于离线分析，未通过真机标定验收。"},
        "assumptions": ["历史 cam_top 与当前镜头、焦距、裁剪相同，旧文件未记录镜头序列号",
                        "1920×1080 方形像素全幅缩放至 640×480，无裁剪。主点置于画面中心，fx/fy=0.75",
                        "仅拟合一阶径向畸变。重复机位按标签取角点中位数后各作为一个视图"],
        "model": "opencv_pinhole_k1_centered_fixed_aspect", "camera_matrix": K.tolist(),
        "dist_coeffs": d.ravel().tolist(), "units": {"length": "mm", "angle": "deg"},
        "transform_convention": "p_destination = T_destination_source @ p_source",
        "T_camera_board": T.tolist(), "T_board_camera": inv.tolist(),
        "camera_center_board_mm": inv[:3, 3].tolist(), "height_above_board_mm": float(-inv[2, 3]),
        "fit": {**fit, "view_count": len(rows), "required_distinct_views": MIN_VIEWS,
                "images_per_view": [len(v["images"]) for v in sources]+[ref["fit_frames"]]},
        "holdout": _verify(verify, K, d, T), "sensitivity": cases,
        "created_at": datetime.now(timezone.utc).isoformat(), "opencv": cv2.__version__,
    }
    if use_base:
        path = ROOT / "calibration_data/results/board_in_base_vision_active.json"
        base = json.loads(path.read_text(encoding="utf-8"))
        vision = json.loads((path.parent / "vision_calibration_active.json").read_text(encoding="utf-8"))
        B = np.asarray(base["T_base_board"], float)
        if (not base["quality"]["accepted"] or not np.allclose(B, vision["T_base_board"])
                or not np.allclose(B[:3, :3].T @ B[:3, :3], np.eye(3), atol=1e-5)):
            raise ValueError("基座标定文件不一致")
        G = B @ inv
        record.update(T_base_board=B.tolist(), T_base_camera=G.tolist(), T_camera_base=np.linalg.inv(G).tolist(),
                      camera_center_base_mm=G[:3, 3].tolist(),
                      base_source={"file": path.relative_to(ROOT).as_posix(), "sha256": sha256_file(path),
                                   "session": base["relocalization"]["time"],
                                   "basis": "按使用者确认沿用板相对底座的位置，非本次重新实测"})
    folder = store.root / "estimates" / (ref["version"] + "_" + datetime.now().strftime("%H%M%S%f"))
    folder.mkdir(parents=True, exist_ok=False)
    for name, data in (("estimate", record), ("sources", sources)):
        (folder / (name + ".json")).write_text(json.dumps(data, ensure_ascii=False, allow_nan=False,
                                                         indent=2)+"\n", encoding="utf-8")
    return folder


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prior-fit", type=Path, required=True, help="移动前同一俯视相机的历史照片文件夹")
    parser.add_argument("--base-board-unchanged", action="store_true", help="已确认底座相对于纸面未移动")
    args = parser.parse_args()
    print(estimate(args.prior_fit, args.base_board_unchanged))
