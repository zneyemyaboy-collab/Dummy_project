"""NPU 方块检测数据集的公共定义：类别、纸面标签坐标、摆放描述、采集位姿、自动预标注。

* 类别（2026-10-16 用户确定先做四种）：RED、BLUE、GREEN、YELLOW，YOLO 类别号 0～3。
* 纸面：AprilTag 36h11，5 列 × 6 行，标签 30 mm、间隔 8 mm；ID 按行优先，
  ID = 行 × 5 + 列，中心 = (15 + 38·列, 15 + 38·行) mm，板坐标 x 右、y 下、z 指向桌面。
* 摆放描述：``"R7,B12,G22,Y3@45"``——颜色首字母 + 标签 ID，可加 ``@偏航角``（度）；
  也可写纸面坐标 ``"R(120.5,80)"``。方块按标签中心、边与网格对齐（偏航 0）摆放时，
  自动预标注最准。
* 自动预标注：用抓取所用的同一套内参 + 手眼标定，把 25 mm 立方体的 8 个角点按
  拍摄时的关节角投影到 400×240 图像，取外接框。结果只是**预标注**，必须人工复核。
"""

from __future__ import annotations

import json
import re
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
DATASET_DIR = ROOT / "datasets" / "nn_cubes"
CLASSES = ("RED", "BLUE", "GREEN", "YELLOW")
CLASS_LETTERS = {"R": "RED", "B": "BLUE", "G": "GREEN", "Y": "YELLOW"}
IMAGE_SIZE = (400, 240)
TAG_COLUMNS, TAG_ROWS, TAG_PITCH_MM, TAG_FIRST_CENTER_MM = 5, 6, 38.0, 15.0
MIN_VISIBLE_FRACTION = 0.3     # 被画面边缘截掉后可见面积不足这么多的框不标
# 张开的夹爪两指在画面里的位置（10-16 试采 L003 实拍，J6≈0、2000 µs 张开；手指随 J6 转，
# 采集走位 J6 恒为 0）。框被手指盖住一半以上就不标（10-16 obs2 红块被左指完全挡住），
# 15%～50% 标记出来供复核。
GRIPPER_FINGER_REGIONS_XYXY = ((0.0, 148.0, 88.0, 240.0), (288.0, 146.0, 400.0, 240.0))
FINGER_DROP_FRACTION = 0.5
FINGER_FLAG_FRACTION = 0.15


def finger_overlap(xyxy):
    x0, y0, x1, y1 = xyxy
    area = max(1e-6, (x1 - x0) * (y1 - y0))
    covered = 0.0
    for fx0, fy0, fx1, fy1 in GRIPPER_FINGER_REGIONS_XYXY:
        covered += (max(0.0, min(x1, fx1) - max(x0, fx0)) *
                    max(0.0, min(y1, fy1) - max(y0, fy0)))
    return min(1.0, covered / area)


def safe_session(name):
    """会话名与板端 nn_dataset_capture.safe_name 规则一致：1～40 个 ASCII 字母数字/_/-。"""
    if not isinstance(name, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,40}", name):
        raise ValueError("会话名只能是 1～40 个字母、数字、下划线或连字符：%r" % (name,))
    return name


def tag_center_mm(tag_id):
    tag_id = int(tag_id)
    if not 0 <= tag_id < TAG_COLUMNS * TAG_ROWS:
        raise ValueError("标签 ID 必须是 0～%d：%r" % (TAG_COLUMNS * TAG_ROWS - 1, tag_id))
    row, column = divmod(tag_id, TAG_COLUMNS)
    return (TAG_FIRST_CENTER_MM + TAG_PITCH_MM * column,
            TAG_FIRST_CENTER_MM + TAG_PITCH_MM * row)


_ITEM = re.compile(r"^([RBGY])(?:(\d{1,2})|\((-?\d+(?:\.\d+)?),(-?\d+(?:\.\d+)?)\))"
                   r"(?:@(-?\d+(?:\.\d+)?))?$")


def parse_layout(text):
    """``"R7,B12@30,G(120,80)"`` → [{"color", "tag", "board_xy_mm", "yaw_deg"}]；空串表示空场景。"""
    items = []
    text = (text or "").replace(" ", "").upper()
    if not text or text == "EMPTY":
        return items
    for token in re.split(r",(?![^()]*\))", text):   # 坐标括号里的逗号不拆
        match = _ITEM.match(token)
        if match is None:
            raise ValueError("无法解析摆放项：%r（示例 R7、B12@30、G(120,80)）" % token)
        letter, tag, x, y, yaw = match.groups()
        item = {"color": CLASS_LETTERS[letter], "tag": None,
                "yaw_deg": float(yaw) if yaw else 0.0}
        if tag is not None:
            item["tag"] = int(tag)
            item["board_xy_mm"] = list(tag_center_mm(tag))
        else:
            item["board_xy_mm"] = [float(x), float(y)]
        items.append(item)
    tags = [item["tag"] for item in items if item["tag"] is not None]
    if len(tags) != len(set(tags)):
        raise ValueError("同一个标签上放了两个方块：%s" % text)
    return items


def collection_poses(observation_poses, resting, variant=0):
    """一次摆放的走位：resting → 每个观察位及其 2 个小扰动 → 回 resting。

    扰动在 4 种里轮换（不同摆放用不同扰动，增加视角多样性）；每段移动在电脑端
    执行前仍要通过与抓取找目标相同的 50 mm 纸面净空检查，不通过就跳过。
    """
    offsets = ((6, 0, 0, 0, 0), (-6, 0, 0, 0, 0), (0, 0, 0, 0, 10), (0, 4, -4, 0, -6))
    plan = [("resting", tuple(float(v) for v in resting))]
    for index, pose in enumerate(observation_poses):
        base = tuple(float(v) for v in pose)
        plan.append(("obs%d" % index, base))
        for k in range(2):
            delta = offsets[(variant + index + 2 * k) % len(offsets)]
            jittered = tuple(base[j] + (delta[j] if j < 5 else 0.0) for j in range(6))
            plan.append(("obs%d_j%d" % (index, k), jittered))
    plan.append(("resting_end", tuple(float(v) for v in resting)))
    return plan


def project_layout(layout, joints_deg, model_path=None):
    """摆放 + 拍摄时关节角 → 预标注框列表（像素 xyxy，已裁到图内）。"""
    from tools.grasp import outcome_verification as ov

    kwargs = {} if model_path is None else {"model_path": model_path}
    width, height = IMAGE_SIZE
    labels = []
    for item in layout:
        box = ov.projected_cube_bbox(item["board_xy_mm"], joints_deg,
                                     yaw_deg=item.get("yaw_deg", 0.0), **kwargs)
        if box is None:
            continue
        x0, y0, x1, y1 = box
        area = max(1e-6, (x1 - x0) * (y1 - y0))
        cx0, cy0 = max(0.0, x0), max(0.0, y0)
        cx1, cy1 = min(float(width), x1), min(float(height), y1)
        if cx1 <= cx0 or cy1 <= cy0:
            continue
        visible = (cx1 - cx0) * (cy1 - cy0) / area
        if visible < MIN_VISIBLE_FRACTION:
            continue
        overlap = finger_overlap([cx0, cy0, cx1, cy1])
        if overlap >= FINGER_DROP_FRACTION:
            continue
        labels.append({"finger_overlap": round(overlap, 3),
                       "review": overlap >= FINGER_FLAG_FRACTION,"color": item["color"], "class_id": CLASSES.index(item["color"]),
                       "xyxy": [cx0, cy0, cx1, cy1], "projected_xyxy": [x0, y0, x1, y1],
                       "visible_fraction": round(visible, 3),
                       "truncated": visible < 0.999, "tag": item.get("tag")})
    return labels


# 摆放核对：预测框（内缩 20%）里的亮度标准差。方块面是均匀色块（10-14 实拍 5～26），
# 空着的 AprilTag 格是黑白图案（10-16 实拍 69～77）；偏色时饱和度分不开，亮度纹理分得开。
PRESENCE_MAX_STD = 45.0


def box_texture_std(image_bgr, xyxy):
    import cv2

    x0, y0, x1, y1 = [int(round(v)) for v in xyxy]
    w, h = x1 - x0, y1 - y0
    roi = image_bgr[max(0, y0 + h // 5):max(0, y1 - h // 5), max(0, x0 + w // 5):max(0, x1 - w // 5)]
    if roi.size == 0:
        return None
    return float(cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY).astype(float).std())


# 颜色核对：框内（内缩 20%）饱和像素的色相中位数（OpenCV 0～180）。10-16 trainB 764 个完整框
# 实测：红 -3～2、黄 29～33、绿 62～72、蓝 103～108，相邻类别间隔约 30，容差取 ±12。
CLASS_HUE = {"RED": 0.0, "YELLOW": 31.0, "GREEN": 67.0, "BLUE": 105.0}
HUE_TOLERANCE = 12.0


def box_hue(image_bgr, xyxy):
    import cv2
    import numpy as np

    x0, y0, x1, y1 = [int(round(v)) for v in xyxy]
    w, h = x1 - x0, y1 - y0
    roi = image_bgr[max(0, y0 + h // 5):max(0, y1 - h // 5), max(0, x0 + w // 5):max(0, x1 - w // 5)]
    if roi.size == 0:
        return None
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV).reshape(-1, 3)
    saturated = hsv[(hsv[:, 1] > 90) & (hsv[:, 2] > 50)]
    if len(saturated) < 20:
        return None
    hue = saturated[:, 0].astype(float)
    return float(np.median(np.where(hue > 90 + 45, hue - 180, hue)))   # 红色跨 0：150～180 记为负


def hue_matches(color, hue):
    if hue is None:
        return False
    return abs(hue - CLASS_HUE[color]) <= HUE_TOLERANCE


def check_layout_present(image_bgr, labels):
    """返回 (可核对的框数, 不符的 [(颜色, 标签, 原因)])；被截断的框不核对。

    不符包括：框里像空标签格（亮度离散度大）、或框里是别的颜色（色相不在该类 ±12 内）。
    """
    checked, missing = 0, []
    for label in labels:
        if label["truncated"]:
            continue
        std = box_texture_std(image_bgr, label["xyxy"])
        if std is None:
            continue
        checked += 1
        if std > PRESENCE_MAX_STD:
            missing.append((label["color"], label.get("tag"), "空标签格 std=%.0f" % std))
            continue
        hue = box_hue(image_bgr, label["xyxy"])
        if not hue_matches(label["color"], hue):
            missing.append((label["color"], label.get("tag"),
                            "颜色不符 色相=%s" % ("无" if hue is None else "%.0f" % hue)))
    return checked, missing


def yolo_lines(labels):
    width, height = IMAGE_SIZE
    lines = []
    for label in labels:
        x0, y0, x1, y1 = label["xyxy"]
        lines.append("%d %.6f %.6f %.6f %.6f" % (
            label["class_id"], (x0 + x1) / 2 / width, (y0 + y1) / 2 / height,
            (x1 - x0) / width, (y1 - y0) / height))
    return lines


def labelme_document(image_name, labels):
    """X-AnyLabeling / labelme 可直接打开复核的 JSON。"""
    width, height = IMAGE_SIZE
    return {"version": "2.4.0", "flags": {}, "imagePath": image_name, "imageData": None,
            "imageWidth": width, "imageHeight": height,
            "shapes": [{"label": label["color"], "shape_type": "rectangle",
                        "points": [[label["xyxy"][0], label["xyxy"][1]],
                                   [label["xyxy"][2], label["xyxy"][3]]],
                        "flags": {"truncated": label["truncated"], "review_gripper": label.get("review", False)},
                        "description": "auto: projection, tag=%s" % label.get("tag"),
                        "group_id": None} for label in labels]}


def read_manifest(path):
    rows = []
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        if line.strip():
            rows.append(json.loads(line))
    return rows
