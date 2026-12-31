"""从历史方块侧面的上下棱约束顶部相机，仅生成离线估计。

针对 pick_blue_cube、pick_cube_v2_dual 和 v0 历史机位。坐标原点和方向与板清单一致。
从顶边反投影到 Z=-25 mm，再沿板法向移到 Z=0。比较预测像素到实测接触棱
的法向距离，不把竖直扫描线上两个不同位置的点误认为同一个角点。
"""

from __future__ import annotations

import argparse
import json
from datetime import datetime
from pathlib import Path

import cv2 as cv
import numpy as np
from scipy.optimize import least_squares

from tools.calibration.estimate_top_from_history import (
    ASPECT, CENTER, ROOT, CalibrationStore, _board_points, _fit, _median, _points,
    _pose, _verify, detect, sha256_file,
)


def _read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def _checked(folder, record, field="file"):
    path = (folder / record[field]).resolve()
    if not path.is_relative_to(folder.resolve()) or sha256_file(path) != record["sha256"]:
        raise ValueError(f"原图或基座数据已改变：{path.name}")
    return path


def _transform(points, H):
    return cv.perspectiveTransform(np.asarray(points, float).reshape(1, -1, 2), H)[0]


def _red_top(img, H):
    # 用红色顶面的亮度、色差找候选。外接框只用于初始化，不参与最终误差。
    b, g, r = cv.split(img.astype(float))
    mask = (r > 146) & (r - g > 52) & (r - b > 30)
    mask[:, :196] = mask[:, 512:] = False
    contours, _ = cv.findContours(mask.astype(np.uint8), cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    contour = max(contours, key=cv.contourArea)
    rect = cv.minAreaRect(_transform(contour, np.linalg.inv(H)).astype(np.float32))
    if min(rect[1]) < 22 or max(rect[1]) > 29:
        return None
    return _transform(cv.boxPoints(rect), H)


def _scan(img, start, end):
    # 25 条竖向剖面避开端点。顶棱取亮度下降，接触棱取红绿差下降。
    anchors = start + np.linspace(.16, .84, 25)[:, None] * (end - start)
    offsets = np.arange(-9., 43., .25)
    step = np.array([0., -1.])
    sample = anchors[:, None, :] + offsets[None, :, None] * step
    field = cv.remap(img, sample.astype(np.float32), None, cv.INTER_LINEAR,
                     borderMode=cv.BORDER_REPLICATE)
    b, g, r = cv.split(cv.GaussianBlur(field, (11, 1), 3))
    chroma = r - g
    gt = -np.gradient((r + 2*g + b) / 4, axis=1) * 4
    gb = -np.gradient(chroma, axis=1) * 4
    z = np.arange(len(anchors))

    def peak(d, lo, hi):
        indices = np.flatnonzero((offsets > lo) & (offsets < hi))
        return indices[np.argmax(d[:, indices], axis=1)]

    def subpixel(d, indices):
        u = indices[:, None] + np.arange(-6, 7)
        weights = np.maximum(d[z[:, None], u], 0)
        return np.sum(offsets[u]*weights, axis=1) / (1e-7 + np.sum(weights, axis=1))

    it, ib = peak(gt, -6, 6), peak(gb, 4, 39)
    good = ((gt[z, it] > 3) & (gb[z, ib] > 5) & (offsets[ib] - offsets[it] > 4)
            & (chroma[z, ib-10] > 22) & (chroma[z, ib+13] < 25))
    if good.sum() < 12:
        return None
    good &= ((abs(offsets[it] - np.median(offsets[it][good])) < 2.25)
             & (abs(offsets[ib] - np.median(offsets[ib][good])) < 2.75))
    if good.sum() < 12:
        return None
    dt, db = subpixel(gt, it), subpixel(gb, ib)
    span = (db - dt)[good]
    if np.median(abs(span - np.median(span))) > 1.1:
        return None
    top = anchors[good] + dt[good, None] * step
    bottom = anchors[good] + db[good, None] * step
    slope = np.polyfit(bottom[:, 0], bottom[:, 1], 1)[0]
    n = np.array([slope, -1.]) / np.hypot(slope, 1.)
    return dict(top=top.mean(0), bottom=bottom.mean(0), normal=n, scans=int(good.sum()))


def red_edge(img, H):
    box = _red_top(img, H)
    if box is None:
        return None
    candidates = []
    for a, b in zip(box, np.roll(box, -1, axis=0)):
        edge = b - a
        normal = np.array([edge[1], -edge[0]]) / np.linalg.norm(edge)
        if normal @ (a - box.mean(0)) < 0:
            normal *= -1
        if normal[1] > -.54:
            continue
        found = _scan(img, a, b)
        if found and found["normal"] @ normal >= .98:
            candidates.append(found)
    return max(candidates, key=lambda o: o["scans"], default=None)


def blue_edge(img):
    """v0 机位同一蓝块位置的五条窄带，取侧面两条亮度跃迁的半高点。"""
    anchors = []
    for x in range(348, 388, 8):
        b, g, _ = img[:, x:x+8].mean(axis=1).T
        light = b + g

        def rise(lo, hi, before, after):
            low, high = np.median(light[slice(*before)]), np.median(light[slice(*after)])
            level = .5 * (low + high)
            for k in range(lo, hi):
                if high-low >= 20 and light[k] <= level < light[k+1]:
                    return k + (level - light[k]) / (light[k+1] - light[k])
            return np.nan

        anchors.append([x+3.5, rise(225, 239, (225, 229), (239, 251)),
                        rise(257, 273, (247, 257), (273, 285))])
    a = np.array(anchors)
    if np.isfinite(a).all(axis=1).sum() < 3:
        return None
    return dict(top=np.array([367.5, np.nanmedian(a[:, 2])]),
                bottom=np.array([367.5, np.nanmedian(a[:, 1])]), normal=np.array([0., -1.]))


def edge_residual(edges, K, d, T, height=25.):
    """带符号的接触棱法向像素误差，每个方块仅产生一个残差。"""
    R, t = T[:3, :3], T[:3, 3]
    center = -R.T @ t
    top = np.array([o["top"] for o in edges], float)
    uv = cv.undistortPoints(top[:, None, :], K, d)[:, 0]
    rays = np.column_stack((uv, np.ones(len(uv)))) @ R
    pts = center + rays * ((-height - center[2]) / rays[:, 2:3])
    pts[:, 2] = 0.
    foot = cv.projectPoints(pts, cv.Rodrigues(R)[0], t, K, d)[0][:, 0]
    return np.sum((foot - [o["bottom"] for o in edges]) * [o["normal"] for o in edges], axis=1)


def camera(p):
    fx, ratio, cx, cy, k1 = p
    return np.array([[fx, 0., cx], [0., fx/ratio, cy], [0., 0., 1.]]), np.array([k1, 0., 0., 0., 0.])


def refine(rows, edges, *, height=25., center=CENTER, free_center=False, fixed_ratio=False):
    """逐次求各自板位姿，联合最小化标签角点和方块棱线误差。主点默认保留原假设。"""
    K, d, _ = _fit([(np.asarray(x, np.float32), np.asarray(y, np.float32)) for x, y in rows])
    seed = np.array([K[0, 0], ASPECT, *center, d.ravel()[0]])
    use = np.array([True, not fixed_ratio, free_center, free_center, True])
    rows64 = [(x.astype(float), y.astype(float)) for x, y in rows]

    def residual(x):
        p = seed.copy()
        p[use] = x
        k, dc = camera(p)
        errors = []
        for i, (obj, uv) in enumerate(rows64):
            pose = _pose((obj, uv), k, dc)
            pred = cv.projectPoints(obj, cv.Rodrigues(pose[:3, :3])[0], pose[:3, 3], k, dc)[0][:, 0]
            errors.append((pred - uv).ravel())
            if not i and edges:
                errors.append(edge_residual(edges, k, dc, pose, height))
        return np.concatenate(errors)

    limits = np.array([[300., .67, 230., 50., -.35], [1500., .83, 400., 410., .5]])
    # 每次残差计算都包含迭代 PnP，过小的差分步长会把其终止误差放大成梯度。
    fit = least_squares(residual, seed[use], bounds=limits[:, use], x_scale="jac",
                        jac="3-point", diff_step=5e-5, loss="soft_l1", f_scale=.85, max_nfev=100)
    if not fit.success or not np.isfinite(fit.x).all():
        raise ValueError("方块联合估计未收敛")
    seed[use] = fit.x
    return camera(seed)


def stats(e):
    e = np.asarray(e, float)
    return dict(n=len(e), rms_px=float(np.sqrt(np.mean(e**2))), mae_px=float(abs(e).mean()),
                median_abs_px=float(np.median(abs(e))), p95_abs_px=float(np.percentile(abs(e), 95)))


def _inputs(folder):
    store = CalibrationStore()
    ref = _read(folder / "estimate.json")
    plane = store.load(ref["source_plane"])
    sources = _read(folder / "sources.json")
    if len(sources) != 3 or plane["manifest_sha256"] != ref["manifest_sha256"]:
        raise ValueError("需要三组历史机位及对应的同规格平面标定")
    groups = [[_checked(ROOT, e) for e in group["images"]] for group in sources]
    if (not all(p.parents[2].name in ("pick_blue_cube", "pick_cube_v2_dual") for p in groups[0])
            or not all(p.parents[2].name == "pick_blue_cube_v0_archive" for p in groups[1])):
        raise ValueError("历史机位顺序与方块检测区域不匹配")
    active_folder = store.root / plane["version"]
    groups.append([_checked(active_folder, entry, "path") for entry in plane["batches"]["fit"]])
    board = _board_points(store.board)
    samples = [[(p, detect(p.read_bytes(), store.board)) for p in group] for group in groups]
    rows = [_points(_median([obs for _, obs in group]), board) for group in samples]
    holdout = [_points(detect(_checked(active_folder, e, "path").read_bytes(), store.board), board)
               for e in plane["batches"]["verify"]]
    H = cv.findHomography(rows[0][0][:, :2], rows[0][1])[0]
    red, blue, crops = [], [], []
    for group, kind in zip(groups[:2], ("red", "blue")):
        for path in group:
            if path.name != "000000.jpg":
                continue
            paths = sorted(path.parent.glob("*.jpg"))[:4 if kind == "red" else 1]
            img = np.median([cv.imread(str(p)) for p in paths], axis=0).astype(np.float32)
            obs = red_edge(img, H) if kind == "red" else blue_edge(img)
            if obs is None:
                continue
            obs["path"] = path.relative_to(ROOT).as_posix()
            obs["frame_hashes"] = {p.name: sha256_file(p) for p in paths}
            episode = int(path.parents[1].name.split("_")[-1])
            obs["fold"] = episode % 3 if kind == "red" else None
            (red if kind == "red" else blue).append(obs)
            if kind == "red" or len(blue) == 1:
                crop = img.astype(np.uint8)
                n = obs["normal"]
                tangent = np.array([n[1], -n[0]])
                for key, color in (("top", (0, 240, 255)), ("bottom", (40, 250, 70))):
                    p = obs[key]
                    cv.line(crop, tuple(np.rint(p-11*tangent).astype(int)),
                            tuple(np.rint(p+11*tangent).astype(int)), color, 1, cv.LINE_AA)
                x, y = (obs["top"] - [54, 50]).astype(int)
                tile = cv.copyMakeBorder(crop, 60, 100, 0, 0, cv.BORDER_CONSTANT)[y+60:y+198, x:x+108].copy()
                tag = {"pick_blue_cube": "A", "pick_cube_v2_dual": "B", "pick_blue_cube_v0_archive": "V0"}[path.parents[2].name]
                cv.putText(tile, f"{tag}-{episode:02}", (3, 15), cv.FONT_HERSHEY_SIMPLEX, .42,
                           (255, 255, 255), 1, cv.LINE_AA)
                crops.append(tile)
    if len(red) < 20 or len(blue) < 5:
        raise ValueError("可核实方块过少，不能进行跨机位比较")
    return store, ref, samples, rows, holdout, red, blue, crops


def _validate(red, samples, rows, board):
    # 按录像留出，训练板角点也排除本折的录像。各模型共用同一训练集。
    modes = ("previous_method", "tags_only", "with_cube")
    all_errors = {name: [] for name in modes}
    results = []
    for fold in range(3):
        test = [e for e in red if e["fold"] == fold]
        train = [e for e in red if e["fold"] != fold]
        if not test:
            raise ValueError("某一折没有方块样本")
        omit = {(ROOT / e["path"]).parent for e in test}
        first = _points(_median([o for p, o in samples[0] if p.parent not in omit]), board)
        data = [first] + rows[1:]
        models = [_fit(data)[:2], refine(data, []), refine(data, train)]
        summary = {"fold": fold, "train": len(train), "test": len(test)}
        for name, (k, dc) in zip(modes, models):
            errors = edge_residual(test, k, dc, _pose(first, k, dc))
            summary[name] = stats(errors)
            all_errors[name].extend(errors)
            for edge, error in zip(test, errors):
                edge[name + "_heldout_signed_px"] = float(error)
        results.append(summary)
    return {"folds": results, **{k: stats(v) for k, v in all_errors.items()}}


def _summary(rows, holdout, red, blue, K, d):
    mt = [_pose(row, K, d) for row in rows]
    inv = np.linalg.inv(mt[-1])
    return {
        "camera_matrix": K, "dist_coeffs": d.ravel(), "height_above_board_mm": -inv[2, 3],
        "camera_center_board_mm": inv[:3, 3], "T_camera_board": mt[-1], "T_board_camera": inv,
        "red_edge_fit": stats(edge_residual(red, K, d, mt[0])),
        "blue_edge_check": stats(edge_residual(blue, K, d, mt[1])),
        "holdout": _verify(holdout, K, d, mt[-1]),
    }


def run(reference):
    folder = reference.resolve()
    store, ref, groups, rows, holdout, red, blue, crops = _inputs(folder)
    cv_scores = _validate(red, groups, rows, _board_points(store.board))
    K, d = refine(rows, red)
    result = _summary(rows, holdout, red, blue, K, d)
    for edge, err in zip(blue, edge_residual(blue, K, d, _pose(rows[1], K, d))):
        edge["signed_error_px"] = float(err)
    variants = {
        "previous": (np.asarray(ref["camera_matrix"]), np.asarray(ref["dist_coeffs"])),
        "tags_only_centered_free_ratio": refine(rows, []),
        "fixed_ratio": refine(rows, red, fixed_ratio=True),
        "free_principal": refine(rows, red, free_center=True),
        "principal_y_minus20": refine(rows, red, center=(319.5, 219.5)),
        "principal_y_plus20": refine(rows, red, center=(319.5, 259.5)),
        "nominal_height_minus0.5": refine(rows, red, height=24.5),
        "nominal_height_plus0.5": refine(rows, red, height=25.5),
        "unconstrained_tags_only": _fit(rows, aspect=None, center=None, k2=True)[:2],
    }
    result.update(
        status="offline_cube_estimate_only", camera="cam_top", image=ref["image"], board=ref["board"],
        source_plane=ref["source_plane"], manifest_sha256=ref["manifest_sha256"],
        reference_estimate=(folder / "estimate.json").relative_to(ROOT).as_posix(),
        reference_sha256=sha256_file(folder / "estimate.json"), nominal_cube_height_mm=25.,
        quality={"accepted": False, "reason": "目前机位只提供平面观测，主点仍有假设，未获当前机位的独立三维验证。"},
        assumptions=["旧录像与现机共用镜头、焦距与图像缩放，不含腕部图像。",
                     "方块在原板上平放，顶面与板面平行，相距 25 mm。边缘受倒角、阴影和颜色影响。",
                     "主点固定于 (319.5, 239.5)，求 fx、fy 和 k1，其他畸变系数固定零。",
                     "蓝块不参与方块拟合。它的机位仍用同一图像中的板标签估计。",
                     "保留已确认未移动的基座与标定板关系，未重新测量基座。"],
        transform_convention="p_destination = T_destination_source @ p_source", length_unit="mm",
        red_episode_cv=cv_scores, blue_observed_vertical_px=np.median([e["top"][1]-e["bottom"][1] for e in blue]),
        sensitivity={name: _summary(rows, holdout, red, blue, *v) for name, v in variants.items()},
        created_at=datetime.now().astimezone().isoformat(), opencv=cv.__version__)
    if "base_source" in ref:
        base_path = _checked(ROOT, ref["base_source"])
        B = np.asarray(_read(base_path)["T_base_board"])
        if not np.allclose(B, ref["T_base_board"]):
            raise ValueError("原基座关系不一致")
        G = B @ result["T_board_camera"]
        result.update(base_source=ref["base_source"], T_base_board=B, T_base_camera=G,
                      T_camera_base=np.linalg.inv(G), camera_center_base_mm=G[:3, 3])
    out = store.root / "estimates" / ("cube_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    out.mkdir(parents=True)
    for name, data in (("estimate", result), ("observations", {"red": red, "blue": blue})):
        (out / f"{name}.json").write_text(json.dumps(
            data, default=lambda x: x.tolist(), allow_nan=False, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    sheet = np.zeros((((len(crops)+7)//8) * 138, 8*108, 3), np.uint8)
    for j, tile in enumerate(crops):
        y, x = (j//8)*138, (j % 8)*108
        sheet[y:y+138, x:x+108] = tile
    (out / "edge_review.png").write_bytes(cv.imencode(".png", sheet)[1].tobytes())
    return out


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path, help="上一轮 estimate.json 和 sources.json 所在目录")
    print(run(parser.parse_args().reference))
