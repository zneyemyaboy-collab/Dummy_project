"""用手机俯拍照量放置落点：纸上的 AprilTag 给出纸面坐标，不用尺子、不经过机械臂运动学和 K230 相机。

做法：标签角点 → 手机相机在纸面坐标下的位姿 → 把照片投到“方块顶面高度”的平面上（顶面在这里是真实尺寸、真实位置）→
按颜色找方块。相机不在方块正上方时会看到侧面，侧面都落在靠相机那一侧，所以用背对相机的两条边定位顶面。

判定标准和预测值是测试之前写好的（docs/KINEMATIC_IDENTIFICATION.md 文末），不要看完结果再改。

    .venv-workbench/Scripts/python.exe tools/calibration/measure_place_photo.py <照片文件夹>
    .venv-workbench/Scripts/python.exe tools/calibration/measure_place_photo.py --manual 落点.csv

照片要 JPG。--manual 的 CSV 每行：格号,纸面 x 误差,纸面 y 误差（mm，真实落点 − 目标）。
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.calibration.board_model import load_board_manifest, make_board, make_dictionary  # noqa: E402

BOARD_MANIFEST = ROOT / "calibration_data" / "board" / "apriltag_36h11_5x6_a4.json"
OUT = ROOT / "build" / "place_photos"
PHOTO_SUFFIXES = (".jpg", ".jpeg", ".png")

CUBE_MM = 25.0
PX_PER_MM = 8.0
# 投影范围：标签区外留到纸边（A4 比标签区左右各宽 14 mm、上边 15 mm），裁掉桌面上的其他颜色
ROI_MM = (-12.0, -13.0, 194.0, 233.0)
MIN_TAGS = 6
MAX_REPROJECTION_PX_RATIO = 0.002      # 重投影误差上限，按照片长边算（4000 px 的照片是 8 px）
DEFAULT_FOCAL_35MM = 26.0              # 手机主摄常见等效焦距，照片没有 EXIF 时用
WARN_OFFSET_MM = 80.0                  # 相机离方块正上方超过这个距离时提示
WARN_SIZE_MM = 2.0                     # 方块量出来的边长和 25 mm 差这么多时提示

# 现场判定（2026-11-05，写在测试之前）：纸面 x 预测；纸面 y 依次是辨识链、三个零点 + 连杆两个模型的预测
PREDICTIONS = {12: {"x": -5.1, "y": (1.5, 2.7)},
               22: {"x": -4.3, "y": (2.8, 3.5)},
               4: {"x": -6.2, "y": (-1.5, 0.5)}}
Y_MODELS = ("辨识链", "零点 + 连杆")
X_TOLERANCE_MM = 1.5
X_MISS_MM = 2.0
RUNS_NEEDED = 6
HITS_NEEDED = 5


class PhotoError(ValueError):
    """这张照片量不了，消息直接给用户看。"""


def cell_center(cell):
    return np.array([15.0 + 38.0 * (cell % 5), 15.0 + 38.0 * (cell // 5)])


def nearest_cell(xy):
    return min(range(30), key=lambda cell: float(np.linalg.norm(cell_center(cell) - xy)))


@dataclass
class Measurement:
    source: str
    cell: int
    error_mm: list
    center_mm: list
    yaw_deg: float
    size_mm: list
    tags: int
    reprojection_px: float
    camera_height_mm: float
    camera_offset_mm: float
    tilt_deg: float
    warnings: list = field(default_factory=list)


def read_image(path):
    """cv2.imread 读不了中文路径；imdecode 会按 EXIF 转正。"""
    data = np.fromfile(str(path), dtype=np.uint8)
    image = cv2.imdecode(data, cv2.IMREAD_COLOR) if data.size else None
    if image is None:
        raise PhotoError("打不开（%s）：要 JPG 或 PNG，苹果手机把 HEIC 转成 JPG 再传" % Path(path).name)
    return image


def exif_focal_35mm(path):
    try:
        from PIL import Image

        with Image.open(path) as image:
            value = image.getexif().get_ifd(0x8769).get(0xA405)
        return float(value) if value else None
    except (OSError, ValueError, TypeError, ImportError):
        return None


def focal_px(shape, focal_35mm):
    """等效焦距按对角线换算（全画幅对角线 43.27 mm）。"""
    return float(focal_35mm) * math.hypot(shape[0], shape[1]) / 43.27


def detect_tags(image):
    """返回 (纸面点 N×3, 图像点 N×2, 标签数)。"""
    board = make_board(load_board_manifest(BOARD_MANIFEST)["board"])
    objects = {int(i): np.asarray(points, float) for i, points in zip(board.getIds().ravel(), board.getObjPoints())}
    parameters = cv2.aruco.DetectorParameters()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = cv2.aruco.ArucoDetector(make_dictionary(), parameters).detectMarkers(gray)
    world, pixels, count = [], [], 0
    for corner, tag in zip(corners, [] if ids is None else ids.ravel()):
        if int(tag) in objects:
            world.append(objects[int(tag)])
            pixels.append(np.asarray(corner, float).reshape(4, 2))
            count += 1
    if count < MIN_TAGS:
        raise PhotoError("只认出 %d 个标签（至少 %d 个）：拍高一点、别反光" % (count, MIN_TAGS))
    return np.concatenate(world), np.concatenate(pixels), count


def solve_camera(world, pixels, shape, focal):
    """手机相机位姿。返回 (K, R, t, 重投影 px)；纸面 z 朝纸里，相机在 z < 0 一侧。"""
    K = np.array([[focal, 0, shape[1] / 2.0], [0, focal, shape[0] / 2.0], [0, 0, 1.0]])
    return solve_pose(world, pixels, shape, K)


def solve_pose(world, pixels, shape, K, max_rms_px=None):
    """已知内参（无畸变）的相机位姿，返回同 solve_camera。"""
    ok, rvec, tvec, inliers = cv2.solvePnPRansac(
        world, pixels, K, None, reprojectionError=max(4.0, 0.002 * max(shape)), flags=cv2.SOLVEPNP_IPPE)
    if not ok or inliers is None or len(inliers) < 4 * MIN_TAGS:
        ok, rvec, tvec = cv2.solvePnP(world, pixels, K, None, flags=cv2.SOLVEPNP_IPPE)
        inliers = np.arange(len(world)).reshape(-1, 1)
        if not ok:
            raise PhotoError("解不出手机位姿")
    index = inliers.ravel()
    rvec, tvec = cv2.solvePnPRefineLM(world[index], pixels[index], K, None, rvec, tvec)
    projected = cv2.projectPoints(world[index], rvec, tvec, K, None)[0].reshape(-1, 2)
    rms = float(np.sqrt(np.mean(np.sum((projected - pixels[index]) ** 2, axis=1))))
    if rms > (MAX_REPROJECTION_PX_RATIO * max(shape) if max_rms_px is None else max_rms_px):
        raise PhotoError("标签重投影 %.1f px 太大：纸不平，或者照片有畸变" % rms)
    R = cv2.Rodrigues(rvec)[0]
    if (-R.T @ tvec.ravel())[2] > 0:
        raise PhotoError("手机位姿解到了纸的背面，换个角度再拍一张")
    return K, R, tvec.ravel(), rms


def plane_homography(K, R, t, height_mm):
    """纸面上方 height_mm 处平面的 (x, y) mm → 图像 px。"""
    return K @ np.column_stack([R[:, 0], R[:, 1], t - height_mm * R[:, 2]])


def rectify(image, K, R, t, height_mm):
    """把照片投到 height_mm 平面上，每毫米 PX_PER_MM 像素，范围 ROI_MM。"""
    x0, y0, x1, y1 = ROI_MM
    to_mm = np.array([[1 / PX_PER_MM, 0, x0], [0, 1 / PX_PER_MM, y0], [0, 0, 1.0]])
    size = (int(round((x1 - x0) * PX_PER_MM)), int(round((y1 - y0) * PX_PER_MM)))
    matrix = plane_homography(K, R, t, height_mm) @ to_mm
    return cv2.warpPerspective(image, matrix, size, flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                               borderMode=cv2.BORDER_CONSTANT, borderValue=(255, 255, 255))


def color_mask(rectified):
    hsv = cv2.cvtColor(rectified, cv2.COLOR_BGR2HSV)
    mask = ((hsv[..., 1] > 90) & (hsv[..., 2] > 55)).astype(np.uint8) * 255
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    return cv2.morphologyEx(cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel), cv2.MORPH_CLOSE, kernel)


def find_cube_blob(mask):
    """颜色块里挑最像方块的：大小合适、不贴投影边界。返回轮廓点（投影图 px）。"""
    height, width = mask.shape
    best, score = None, None
    for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]:
        hull = cv2.convexHull(contour)
        area = cv2.contourArea(hull) / PX_PER_MM ** 2
        x, y, w, h = cv2.boundingRect(hull)
        if not (.6 * CUBE_MM ** 2 <= area <= 3.0 * CUBE_MM ** 2):
            continue
        if x <= 1 or y <= 1 or x + w >= width - 1 or y + h >= height - 1:
            continue
        (_, _), (a, b), _ = cv2.minAreaRect(hull)
        fill = cv2.contourArea(contour) / max(a * b, 1.0)
        value = abs(math.log(area / CUBE_MM ** 2)) + (1.0 - fill)
        if score is None or value < score:
            best, score = contour, value
    if best is None:
        raise PhotoError("没找到方块：确认方块完整在画面里、纸上只有这一个彩色物体")
    return best.reshape(-1, 2).astype(float)


def refine_edge(rectified, points_px, strength=None):
    """边缘取在颜色强度的一半处：固定门限会把模糊的边往外推 0.3～0.4 mm，白纸和黑标签都要算成“不是方块”。"""
    if strength is None:
        hsv = cv2.cvtColor(rectified, cv2.COLOR_BGR2HSV).astype(np.float32)
        strength = hsv[..., 1] * hsv[..., 2] / 255.0
    blob = np.zeros(strength.shape, np.uint8)
    cv2.fillPoly(blob, [points_px.astype(np.int32)], 255)
    level = .5 * float(np.median(strength[cv2.erode(blob, np.ones((9, 9), np.uint8)) > 0]))
    near = cv2.dilate(blob, np.ones((25, 25), np.uint8)) > 0
    mask = ((strength > level) & near).astype(np.uint8) * 255
    contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]
    return max(contours, key=cv2.contourArea).reshape(-1, 2).astype(float)


def locate_top(points_px, nadir_mm, cube_mm=CUBE_MM):
    """颜色块 → 顶面中心。返回 (中心 mm, 偏航°, 两向长度 mm)。

    投影到顶面高度的平面后，顶面是真实的，侧面都伸向相机正下方那一侧，所以外扩的那一侧不算，从对侧量 25 mm。"""
    x0, y0 = ROI_MM[:2]
    points = points_px / PX_PER_MM + (x0, y0)
    angle = math.radians(cv2.minAreaRect(points.astype(np.float32))[2])
    middle = points.mean(axis=0)

    def frame(value):
        return np.array([[math.cos(value), math.sin(value)], [-math.sin(value), math.cos(value)]])

    def far_side(axes, axis):
        """这个方向上背对相机那条边：+1 在高侧，−1 在低侧。"""
        return -1.0 if float((nadir_mm - middle) @ axes[axis]) > 0 else 1.0

    # 外接矩形的角度会被侧面带偏，用背对相机的两条边（顶面的真边）重新定方向
    for _ in range(3):
        axes, directions = frame(angle), []
        for axis in range(2):
            values = (points @ axes[axis]) * far_side(axes, axis)
            edge = points[(values > values.max() - 1.5)]
            along = edge @ axes[1 - axis]
            edge = edge[(along > along.min() + 3.0) & (along < along.max() - 3.0)]    # 去掉圆角和相邻边
            if len(edge) >= 10:
                dx, dy = cv2.fitLine(edge.astype(np.float32), cv2.DIST_HUBER, 0, .01, .01).ravel()[:2]
                direction = math.atan2(dy, dx) - (math.pi / 2 if axis == 0 else 0.0)
                directions.append((direction - angle + math.pi / 2) % math.pi - math.pi / 2)
        if directions:
            angle += float(np.mean(directions))

    axes, center, size = frame(angle), np.zeros(2), []
    for axis in range(2):
        values = points @ axes[axis]
        low, high = np.percentile(values, (0.5, 99.5))
        size.append(float(high - low))
        camera = float(nadir_mm @ axes[axis])
        if high - low <= cube_mm + .7 or low <= camera <= high:
            center[axis] = (low + high) / 2       # 这个方向相机在方块正上方，看不到侧面，两条边都是真边
        elif far_side(axes, axis) < 0:
            center[axis] = low + cube_mm / 2      # 相机在高侧，侧面伸向高侧，顶面从低侧量起
        else:
            center[axis] = high - cube_mm / 2
    yaw = math.degrees(angle) % 90.0
    return center @ axes, yaw - 90.0 if yaw > 45.0 else yaw, size


def measure(path, *, focal_px_override=None, annotate_to=None):
    path = Path(path)
    image = read_image(path)
    world, pixels, tags = detect_tags(image)
    focal = focal_px_override or focal_px(image.shape, exif_focal_35mm(path) or DEFAULT_FOCAL_35MM)
    K, R, t, rms = solve_camera(world, pixels, image.shape, focal)
    camera = -R.T @ t
    rectified = rectify(image, K, R, t, CUBE_MM)
    points = refine_edge(rectified, find_cube_blob(color_mask(rectified)))
    center, yaw, size = locate_top(points, camera[:2])
    cell = nearest_cell(center)
    error = center - cell_center(cell)
    offset = float(np.linalg.norm(camera[:2] - center))
    tilt = math.degrees(math.acos(min(1.0, abs(float(R[2, 2])))))
    warnings = []
    if offset > WARN_OFFSET_MM:
        warnings.append("手机离方块正上方 %.0f mm，偏得多，最好重拍" % offset)
    if min(size) < CUBE_MM - WARN_SIZE_MM or min(size) > CUBE_MM + WARN_SIZE_MM:
        warnings.append("方块量出 %.1f mm，不是 25 mm，看标注图确认框对不对" % min(size))
    result = Measurement(path.name, cell, np.round(error, 2).tolist(), np.round(center, 2).tolist(), round(yaw, 1),
                         np.round(size, 1).tolist(), tags, round(rms, 2), round(float(-camera[2]), 0),
                         round(offset, 0), round(tilt, 1), warnings)
    if annotate_to is not None:
        write_annotation(rectified, result, annotate_to)
    return result


def write_annotation(rectified, result, target):
    """投影图上画目标十字（绿）和量出的顶面（红），人工一眼能看出量得对不对。"""
    x0, y0 = ROI_MM[:2]

    def px(xy):
        return tuple(int(round(v)) for v in (np.asarray(xy) - (x0, y0)) * PX_PER_MM)

    canvas = rectified.copy()
    goal = cell_center(result.cell)
    cv2.drawMarker(canvas, px(goal), (0, 200, 0), cv2.MARKER_CROSS, 80, 2)
    angle = math.radians(result.yaw_deg)
    u, v = np.array([math.cos(angle), math.sin(angle)]), np.array([-math.sin(angle), math.cos(angle)])
    center = np.asarray(result.center_mm)
    corners = [center + (a * u + b * v) * CUBE_MM / 2 for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    cv2.polylines(canvas, [np.array([px(c) for c in corners], np.int32)], True, (0, 0, 255), 2)
    Path(target).parent.mkdir(parents=True, exist_ok=True)
    ok, data = cv2.imencode(".jpg", canvas, [cv2.IMWRITE_JPEG_QUALITY, 90])
    if ok:
        data.tofile(str(target))


def judge(rows):
    """rows：[(格号, 纸面 x 误差, 纸面 y 误差)]。按写在测试之前的标准判定，只看 PREDICTIONS 里的格。"""
    scored = [(cell, float(x), float(y)) for cell, x, y in rows if cell in PREDICTIONS]
    hits = sum(abs(x - PREDICTIONS[cell]["x"]) <= X_TOLERANCE_MM for cell, x, _ in scored)
    misses = sum(abs(x - PREDICTIONS[cell]["x"]) >= X_MISS_MM for cell, x, _ in scored)
    if len(scored) < RUNS_NEEDED:
        verdict = "次数不够（%d/%d），还不能判定" % (len(scored), RUNS_NEEDED)
    elif hits >= HITS_NEEDED:
        verdict = "通过：结论成立，可以做方案 1"
    elif misses > len(scored) / 2:
        verdict = "不通过：结论在新摆放下不成立，先不修"
    else:
        verdict = "不明确：既没到通过线，也没大多差 2 mm 以上，先不修，离线再看"
    # 4 号格是外推，差得多也不否定结论，所以纸面 y 只用数据范围内的格比模型
    inside = [(cell, y) for cell, _, y in scored if cell != 4]
    y_rms = {}
    if inside:
        for index, name in enumerate(Y_MODELS):
            y_rms[name] = round(math.sqrt(sum((y - PREDICTIONS[cell]["y"][index]) ** 2 for cell, y in inside) /
                                          len(inside)), 2)
    return {"runs": len(scored), "x_hits": hits, "x_misses": misses, "verdict": verdict, "y_rms_mm": y_rms,
            "ignored_cells": sorted({cell for cell, _, _ in rows if cell not in PREDICTIONS})}


def print_report(rows, summary):
    print("%-6s %8s %8s %8s  %s" % ("格", "x 实测", "x 预测", "y 实测", "x 判定"))
    for cell, x, y in rows:
        if cell in PREDICTIONS:
            gap = x - PREDICTIONS[cell]["x"]
            print("%-6d %+8.2f %+8.1f %+8.2f  差 %+.2f mm %s" % (
                cell, x, PREDICTIONS[cell]["x"], y, gap, "命中" if abs(gap) <= X_TOLERANCE_MM else "未命中"))
        else:
            print("%-6d %+8.2f %8s %+8.2f  不是判定格" % (cell, x, "—", y))
    print()
    print("纸面 x 命中 %d/%d，差 2 mm 以上 %d 次" % (summary["x_hits"], summary["runs"], summary["x_misses"]))
    if summary["y_rms_mm"]:
        print("纸面 y 与模型的均方差（12、22 号格）：" +
              "，".join("%s %.2f mm" % item for item in summary["y_rms_mm"].items()))
    if summary["ignored_cells"]:
        print("不是判定格，没算进去：%s" % summary["ignored_cells"])
    print("结论：" + summary["verdict"])


def photo_paths(inputs):
    paths = []
    for item in map(Path, inputs):
        if item.is_dir():
            paths += sorted(p for p in item.iterdir() if p.suffix.lower() in PHOTO_SUFFIXES + (".heic",))
        else:
            paths.append(item)
    return paths


def read_manual(path):
    rows = []
    for number, line in enumerate(Path(path).read_text(encoding="utf-8-sig").splitlines(), 1):
        fields = [item.strip() for item in line.replace("，", ",").split(",")]
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        if len(fields) != 3:
            raise SystemExit("第 %d 行要 3 项：格号,纸面 x 误差,纸面 y 误差" % number)
        rows.append((int(fields[0]), float(fields[1]), float(fields[2])))
    return rows


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf8")
    parser = argparse.ArgumentParser(description="用手机俯拍照量放置落点并按预先写好的标准判定")
    parser.add_argument("photos", nargs="*", help="照片文件或文件夹")
    parser.add_argument("--manual", help="不用照片，直接读手量的 CSV：格号,纸面 x 误差,纸面 y 误差")
    parser.add_argument("--focal-px", type=float, help="手机焦距（px）；默认读 EXIF，没有就按等效 26 mm")
    args = parser.parse_args(argv)
    OUT.mkdir(parents=True, exist_ok=True)
    measured, failed = [], []
    if args.manual:
        rows = read_manual(args.manual)
    else:
        paths = photo_paths(args.photos)
        if not paths:
            parser.error("给照片文件夹，或者用 --manual")
        for path in paths:
            try:
                item = measure(path, focal_px_override=args.focal_px,
                               annotate_to=OUT / "annotated" / (path.stem + ".jpg"))
            except PhotoError as error:
                failed.append({"source": path.name, "reason": str(error)})
                print("%s：量不了，%s" % (path.name, error))
                continue
            measured.append(item)
            print("%s：%d 号格，误差 (%+.2f, %+.2f) mm，偏航 %.1f°，边长 %s，手机高 %.0f mm、离正上方 %.0f mm、倾斜 %.0f°" % (
                item.source, item.cell, item.error_mm[0], item.error_mm[1], item.yaw_deg, item.size_mm,
                item.camera_height_mm, item.camera_offset_mm, item.tilt_deg))
            for warning in item.warnings:
                print("  注意：" + warning)
        rows = [(item.cell, item.error_mm[0], item.error_mm[1]) for item in measured]
        print()
    summary = judge(rows)
    print_report(rows, summary)
    report = {"rows": rows, "summary": summary, "photos": [asdict(item) for item in measured], "failed": failed}
    (OUT / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
    print("记录：%s，标注图：%s" % (OUT / "report.json", OUT / "annotated"))
    return 0 if rows and not failed else 1


if __name__ == "__main__":
    sys.exit(main())
