"""不依赖硬件的机器人视觉质量、时序与输出层，兼容 MicroPython。

RGB565 是采集格式，原生 find_blobs 使用 LAB。这里不做 Python 逐像素转换，
不启动相机、不发送运动请求。时间使用同一设备的毫秒时钟。
"""

import math
import time


def ticks_ms():
    if hasattr(time, "ticks_ms"):
        return time.ticks_ms()
    return int(time.monotonic() * 1000)


def ticks_diff(a, b):
    return time.ticks_diff(a, b) if hasattr(time, "ticks_diff") else a - b


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def copy_value(value):
    if isinstance(value, dict):
        return {key: copy_value(value[key]) for key in value}
    if isinstance(value, list):
        return [copy_value(item) for item in value]
    if isinstance(value, tuple):
        return tuple(copy_value(item) for item in value)
    return value


def overlap_fraction(box, region):
    x, y, w, h = box
    rx, ry, rw, rh = region
    intersection = max(0, min(x + w, rx + rw) - max(x, rx)) * max(0, min(y + h, ry + rh) - max(y, ry))
    return intersection / float(max(1, w * h))


def box_iou(first, second):
    intersection = overlap_fraction(first, second) * max(1, first[2] * first[3])
    return intersection / float(max(1, first[2] * first[3] + second[2] * second[3] - intersection))


def unmasked_regions(box, masks):
    """从候选框扣除屏蔽矩形，最多保留8个不相交的可见矩形；不读取图像。"""
    pieces = [box]
    for mx, my, mw, mh in masks:
        visible = []
        for x, y, w, h in pieces:
            left, top = max(x, mx), max(y, my)
            right, bottom = min(x + w, mx + mw), min(y + h, my + mh)
            if left >= right or top >= bottom:
                visible.append((x, y, w, h))
                continue
            visible.extend(((x, y, w, top - y), (x, bottom, w, y + h - bottom),
                            (x, top, left - x, bottom - top),
                            (right, top, x + w - right, bottom - top)))
        pieces = [part for part in visible if part[2] >= 4 and part[3] >= 4]
        pieces.sort(key=lambda part: part[2] * part[3], reverse=True)
        pieces = pieces[:8]
    return pieces


class AdaptiveLabModel:
    """有界亮度适应；不从 LOST、误检或灰背景学习颜色。"""

    def __init__(self, cfg):
        self.cfg = cfg
        self.shifts = {color: 0.0 for color in cfg.COLOR_ORDER}

    def threshold(self, color):
        original = self.cfg.COLOR_THRESHOLDS[color]
        # 同一有界曝光容差贯穿所有状态；不能确认后收窄而使边界亮度目标闪烁。
        margin = self.cfg.SEARCH_L_MARGIN
        shift = self.shifts[color]
        return (int(clamp(original[0] + shift - margin, 0, 100)),
                int(clamp(original[1] + shift + margin, 0, 100))) + tuple(original[2:])

    def distance(self, color, lab):
        center = self.cfg.COLOR_CENTERS[color]
        sa, sb = self.cfg.COLOR_AB_SCALES[color]
        dl = (lab[0] - center[0] - self.shifts[color]) / self.cfg.LAB_L_SCALE
        da, db = (lab[1] - center[1]) / sa, (lab[2] - center[2]) / sb
        return math.sqrt((dl * self.cfg.LAB_L_WEIGHT) ** 2 + da * da + db * db)

    def classify(self, lab):
        ranked = [(self.distance(color, lab), color) for color in self.cfg.COLOR_ORDER]
        ranked.sort()
        return ranked[0][1], ranked[0][0], ranked[1][0] - ranked[0][0]

    def observe(self, tracks, frame_seq):
        cfg = self.cfg
        if not cfg.ADAPTIVE_L_ENABLED or frame_seq % cfg.ADAPTIVE_UPDATE_EVERY:
            return
        # 同色多目标取中位数，只更新一次，避免目标数量放大适应速度。
        for color in cfg.COLOR_ORDER:
            values = [item["lab"][0] - cfg.COLOR_CENTERS[color][0]
                      for item in tracks if item["color"] == color
                      and item["stable_state"] == "TRACK" and item["missed_frames"] == 0
                      and item["confirmation_hits"] >= cfg.ADAPTIVE_MIN_HITS
                      and item["confidence"] >= cfg.ADAPTIVE_MIN_CONFIDENCE
                      and item["quality_verified"] and not item.get("illumination_jump", False)]
            if not values:
                continue
            values.sort()
            desired = clamp(values[len(values) // 2], -cfg.ADAPTIVE_L_MAX_SHIFT, cfg.ADAPTIVE_L_MAX_SHIFT)
            delta = (desired - self.shifts[color]) * cfg.ADAPTIVE_L_ALPHA
            self.shifts[color] = clamp(self.shifts[color] + clamp(delta, -cfg.ADAPTIVE_L_MAX_STEP,
                                                                cfg.ADAPTIVE_L_MAX_STEP),
                                       -cfg.ADAPTIVE_L_MAX_SHIFT, cfg.ADAPTIVE_L_MAX_SHIFT)


class ImagePreprocessor:
    def __init__(self, cfg):
        self.cfg = cfg

    def process(self, img):
        if self.cfg.ENABLE_MEDIAN_FILTER:
            img.median(self.cfg.MEDIAN_KERNEL, percentile=0.5)
        return img


def _optional_number(obj, name):
    method = getattr(obj, name, None)
    if method is None:
        return None
    try:
        result = float(method())
        return result if not math.isnan(result) and not math.isinf(result) else None
    except Exception:
        return None


class BlobFeatureExtractor:
    """原生连通域 + 有限的三个内部颜色统计区域，不做逐像素 Python 循环。"""

    def __init__(self, cfg):
        self.cfg = cfg
        self.statistics_calls = 0

    def geometry(self, blob):
        x, y, w, h = blob.x(), blob.y(), blob.w(), blob.h()
        pixels = blob.pixels()
        return {"x": x, "y": y, "w": w, "h": h, "cx": blob.cx(), "cy": blob.cy(),
                "pixels": pixels, "area": pixels, "bbox_area": w * h,
                "aspect_ratio": w / float(max(1, h)),
                "fill_ratio": pixels / float(max(1, w * h)),
                "solidity": _optional_number(blob, "solidity"),
                "components": _optional_number(blob, "count"),
                "orientation_rad": _optional_number(blob, "rotation")}

    def colors(self, img, feature, partial=False):
        x, y, w, h = feature["x"], feature["y"], feature["w"], feature["h"]
        rw, rh = max(3, int(w * self.cfg.QUALITY_PROBE_SCALE)), max(3, int(h * self.cfg.QUALITY_PROBE_SCALE))
        centers = [(x + w * 0.5, y + h * 0.5)]
        if partial:
            # 可见连通域质心比残缺外接框中心更可能位于目标颜色内部。
            centers = [(feature["cx"], feature["cy"])]
        if w >= h:
            centers += [(x + w * 0.33, y + h * 0.5), (x + w * 0.67, y + h * 0.5)]
        else:
            centers += [(x + w * 0.5, y + h * 0.33), (x + w * 0.5, y + h * 0.67)]
        probe_rois = []
        if partial and feature.get("_visible_regions"):
            # 不再在残缺框中心/夹爪内部采色，沿最大的未遮挡区域分散取三点。
            vx, vy, vw, vh = feature["_visible_regions"][0]
            rw = max(3, min(rw, vw - 2))
            rh = max(3, min(rh, vh - 2))
            if vw >= vh:
                centers = [(vx + vw * f, vy + vh * .5) for f in (.25, .5, .75)]
            else:
                centers = [(vx + vw * .5, vy + vh * f) for f in (.25, .5, .75)]
            for cx, cy in centers:
                probe_rois.append((int(clamp(cx - rw * .5, vx, vx + vw - rw)),
                                   int(clamp(cy - rh * .5, vy, vy + vh - rh)), rw, rh))
        else:
            for cx, cy in centers:
                probe_rois.append((int(clamp(cx - rw * .5, 0, self.cfg.PROC_W - rw)),
                                   int(clamp(cy - rh * .5, 0, self.cfg.PROC_H - rh)), rw, rh))
        probes = []
        complete = True
        for roi in probe_rois:
            self.statistics_calls += 1
            stats = img.get_statistics(roi=roi)
            lab = tuple(_optional_number(stats, name) for name in ("l_mean", "a_mean", "b_mean"))
            stdev = tuple(_optional_number(stats, name) for name in ("l_stdev", "a_stdev", "b_stdev"))
            if any(value is None for value in lab):
                raise ValueError("原生 LAB 统计接口不可用")
            if any(value is None for value in stdev):
                complete = False
            probes.append({"lab": lab, "stdev": stdev, "roi": roi})
        feature["probes"] = probes
        feature["lab"] = probes[0]["lab"]
        feature["statistics_complete"] = complete
        return feature


class CandidateJudge:
    """几何硬门、颜色一致性、形状评分；置信度不是概率。"""

    def __init__(self, cfg, model):
        self.cfg, self.model = cfg, model
        self.rejections = {}
        self.last_rejection = None

    def reject(self, reason):
        self.last_rejection = reason
        self.rejections[reason] = self.rejections.get(reason, 0) + 1
        return False

    def geometry_allowed(self, color, feature, roi):
        self.last_rejection = None
        cfg = self.cfg
        x, y, w, h = feature["x"], feature["y"], feature["w"], feature["h"]
        if w <= 0 or h <= 0 or feature["pixels"] < max(cfg.MIN_AREA, cfg.SKIN_MIN_AREA if color == "SKIN" else 0):
            return self.reject("area_small")
        if (feature["pixels"] > w * h or
                (feature["solidity"] is not None and not 0. <= feature["solidity"] <= 1.) or
                (feature["components"] is not None and feature["components"] < 1)):
            return self.reject("invalid_geometry")
        if feature["bbox_area"] > min(cfg.MAX_AREA, cfg.SKIN_MAX_BBOX_AREA if color == "SKIN" else cfg.MAX_AREA):
            return self.reject("area_large")
        rx, ry, rw, rh = roi
        margin = cfg.SKIN_ROI_BORDER_MARGIN if color == "SKIN" else cfg.ROI_BORDER_MARGIN
        if x <= rx + margin or y <= ry + margin or x + w >= rx + rw - margin or y + h >= ry + rh - margin:
            return self.reject("roi_truncated")
        regions = tuple(cfg.ROBOT_EXCLUDE_REGIONS)
        if color == "SKIN":
            regions += tuple(cfg.SKIN_EXCLUDE_REGIONS)
        if any(overlap_fraction((x, y, w, h), region) >= cfg.EXCLUDE_OVERLAP_RATIO for region in regions):
            return self.reject("robot_mask")
        if not cfg.MIN_ASPECT_RATIO <= feature["aspect_ratio"] <= cfg.MAX_ASPECT_RATIO:
            return self.reject("aspect_ratio")
        if feature["fill_ratio"] < max(cfg.MIN_FILL_RATIO, cfg.SKIN_MIN_FILL_RATIO if color == "SKIN" else 0.):
            return self.reject("sparse_component")
        if feature["components"] is not None and feature["components"] > cfg.MAX_MERGED_COMPONENTS:
            return self.reject("merged_components")
        if feature["solidity"] is not None and feature["solidity"] < cfg.MIN_SOLIDITY:
            return self.reject("incomplete_contour")
        return True

    def _bottom_edge_partial_allowed(self, color, feature):
        """仅夹爪走廊内的高色度残片可贴底；不能全局绕过ROI边界。"""
        cfg = self.cfg
        if not cfg.BOTTOM_EDGE_PARTIAL_ENABLED or color not in cfg.PARTIAL_SEED_COLORS:
            return False
        x, y, w, h = (feature[key] for key in ("x", "y", "w", "h"))
        rx, ry, rw, rh = cfg.BOTTOM_EDGE_PARTIAL_REGION
        return (rx <= x and x + w <= rx + rw and ry <= y and y + h <= ry + rh
                and min(w, h) >= cfg.BOTTOM_EDGE_PARTIAL_MIN_SIDE
                and feature["pixels"] >= cfg.BOTTOM_EDGE_PARTIAL_MIN_AREA
                and feature["bbox_area"] <= cfg.BOTTOM_EDGE_PARTIAL_MAX_BBOX_AREA)

    def partial_geometry_allowed(self, color, feature, roi, reference, seed=False):
        """形状可降级；底边走廊允许仅观察残片，其余边界/本体硬门保留。"""
        cfg = self.cfg
        if (not cfg.PARTIAL_TRACKING_ENABLED or
                (reference is None and not seed) or
                (seed and (not cfg.PARTIAL_SEED_ENABLED or color not in cfg.PARTIAL_SEED_COLORS))):
            return False
        x, y, w, h = feature["x"], feature["y"], feature["w"], feature["h"]
        pixels = feature["pixels"]
        minimum = cfg.MIN_AREA if seed else cfg.PARTIAL_MIN_AREA
        if w <= 0 or h <= 0 or not minimum <= pixels <= w * h:
            return False
        if feature["bbox_area"] > min(cfg.MAX_AREA, cfg.SKIN_MAX_BBOX_AREA if color == "SKIN" else cfg.MAX_AREA):
            return False
        rx, ry, rw, rh = roi
        margin = cfg.SKIN_ROI_BORDER_MARGIN if color == "SKIN" else cfg.ROI_BORDER_MARGIN
        # find_blobs返回的框必须仍处于本次扫描ROI内，不能接受越界/损坏几何。
        if x < rx or y < ry or x + w > rx + rw or y + h > ry + rh:
            return False
        sides = tuple(name for name, touched in (
            ("left", x <= rx + margin), ("top", y <= ry + margin),
            ("right", x + w >= rx + rw - margin),
            ("bottom", y + h >= ry + rh - margin)) if touched)
        bottom_partial = sides == ("bottom",) and self._bottom_edge_partial_allowed(color, feature)
        if sides and not bottom_partial:
            return False
        if feature["components"] is not None and feature["components"] != 1:
            return False
        if feature["solidity"] is not None and not cfg.PARTIAL_MIN_SOLIDITY <= feature["solidity"] <= 1.:
            return False
        if not cfg.PARTIAL_MIN_ASPECT_RATIO <= feature["aspect_ratio"] <= cfg.PARTIAL_MAX_ASPECT_RATIO:
            return False
        if feature["fill_ratio"] < cfg.PARTIAL_MIN_FILL_RATIO:
            return False
        regions = tuple(cfg.ROBOT_EXCLUDE_REGIONS)
        if color == "SKIN":
            regions += tuple(cfg.SKIN_EXCLUDE_REGIONS)
        box = (x, y, w, h)
        overlaps = [overlap_fraction(box, region) for region in regions]
        if seed and not bottom_partial and (not overlaps or max(overlaps) <= 0):
            return False  # 冷启动仅限屏蔽边界或限定底边走廊。
        for region in regions:
            mx, my, mw, mh = region
            if color == "SKIN" and mx <= feature["cx"] < mx + mw and my <= feature["cy"] < my + mh:
                return False  # 不把本体颜色中心作为目标残片。
            if overlap_fraction((x, y, w, h), region) > cfg.PARTIAL_MAX_MASK_OVERLAP:
                return False
        visible = unmasked_regions(box, regions)
        minimum_visible = cfg.PARTIAL_SEED_MIN_VISIBLE_AREA if seed else 64
        if not visible or visible[0][2] * visible[0][3] < minimum_visible:
            return False
        if seed and not .4 <= feature["aspect_ratio"] <= 2.5:
            return False
        feature["_visible_regions"] = visible
        feature["roi_truncated_sides"] = sides
        return True

    def evaluate_partial(self, color, feature, reference, reason, seed=False):
        """最多复用三个原始统计区；忽略夹爪污染的区，至少两个可靠颜色证据。"""
        cfg = self.cfg
        good = []
        for probe in feature["probes"]:
            if any(v is None for v in probe["stdev"]):
                continue
            sd = probe["stdev"]
            if min(sd) < 0 or sd[0] > cfg.MAX_L_STDEV or max(sd[1:]) > cfg.MAX_AB_STDEV:
                continue
            winner, distance, margin = self.model.classify(probe["lab"])
            min_margin = cfg.PARTIAL_SEED_MIN_CLASS_MARGIN if seed else cfg.MIN_COLOR_CLASS_MARGIN
            if winner != color or distance > cfg.MAX_NORMALIZED_COLOR_DISTANCE or margin < min_margin:
                continue
            if not seed and max(abs(probe["lab"][k] - reference["lab"][k]) for k in (1, 2)) > cfg.PARTIAL_MAX_AB_JUMP:
                continue
            good.append((probe, distance, margin))
        if len(good) < cfg.PARTIAL_MIN_GOOD_PROBES:
            self.reject("partial_color_evidence")
            return None
        if seed:
            # 两票不能来自同一小块像素重复采样。
            rois = [item[0].get("roi") for item in good]
            if (any(roi is None for roi in rois) or not any(
                    overlap_fraction(rois[i], rois[j]) < .15
                    for i in range(len(rois)) for j in range(i + 1, len(rois)))):
                self.reject("partial_seed_spatial_evidence")
                return None
        distance = sum(item[1] for item in good) / len(good)
        margin = min(item[2] for item in good)
        absolute = clamp(1. - distance / cfg.MAX_NORMALIZED_COLOR_DISTANCE, 0., 1.)
        separation = clamp(margin / cfg.COLOR_CLASS_MARGIN_FULL_SCORE, 0., 1.)
        # 纯色亮面可远离静态中心，但与其他类别明显分离；空间独立低方差
        # 和硬距离门仍检查，不能因亮黄色B值偏高而在质量分边界反复掉框。
        color_score = .35 * absolute + .65 * separation
        uniform = 1. - max(max(item[0]["stdev"][1:]) for item in good) / (cfg.MAX_AB_STDEV * 1.5)
        confidence = .55 * color_score + .25 + .20 * clamp(uniform, 0., 1.)
        minimum = cfg.PARTIAL_SEED_MIN_CONFIDENCE if seed else cfg.PARTIAL_MIN_CONFIDENCE
        if confidence < minimum:
            self.reject("partial_confidence")
            return None
        feature.update({
            "source": "lab_blob_partial", "color": color,
            "width": feature["w"], "height": feature["h"],
            "lab": tuple(sum(item[0]["lab"][k] for item in good) / len(good) for k in range(3)),
            "confidence": confidence, "color_distance": distance,
            "color_purity": len(good) / float(len(feature["probes"])),
            "quality_verified": True, "is_partial": True,
            "continuation_of_track_id": reference["track_id"] if reference is not None else None,
            "partial_seed": seed or (reference is not None and reference.get("reference_is_partial", False)),
            "occlusion_reason": reason,
            "visible_fraction_estimate": (None if reference is None else
                                           min(1., feature["pixels"] / float(reference["pixels"]))),
            "good_color_probes": len(good), "class_margin": margin,
            "quality_scores": {"color": color_score, "uniformity": uniform,
                               "absolute_color": absolute, "class_separation": separation}})
        regions = feature.pop("_visible_regions", None)
        if regions:
            feature["unmasked_sample_region"] = regions[0]
        if seed:
            feature["source"] = "lab_visible_partial"
        feature.pop("probes", None)
        return feature

    def evaluate(self, color, feature):
        cfg = self.cfg
        votes, distances, max_std, margins = 0, [], 0., []
        for probe in feature["probes"]:
            winner, distance, margin = self.model.classify(probe["lab"])
            requested_distance = self.model.distance(color, probe["lab"])
            distances.append(requested_distance)
            margins.append(margin)
            if winner == color and distance <= cfg.MAX_NORMALIZED_COLOR_DISTANCE and margin >= cfg.MIN_COLOR_CLASS_MARGIN:
                votes += 1
            sd = probe["stdev"]
            if all(value is not None for value in sd):
                if sd[0] > cfg.MAX_L_STDEV or max(sd[1:]) > cfg.MAX_AB_STDEV or min(sd) < 0:
                    self.reject("color_variance")
                    return None
                max_std = max(max_std, sd[1], sd[2])
        purity = votes / float(len(feature["probes"]))
        required = 1.0 if color == "SKIN" else cfg.MIN_PROBE_AGREEMENT
        if purity < required:
            self.reject("color_ambiguity")
            return None
        distance = sum(distances) / len(distances)
        absolute_color_score = clamp(1. - distance / cfg.MAX_NORMALIZED_COLOR_DISTANCE, 0., 1.)
        # 距固定颜色中心较远不等于分类不可靠：高光下的纯黄色仍可能与其它类
        # 间隔很大。综合绝对距离与竞争间隔；原有绝对距离/纯度硬门不放宽。
        separation_score = clamp(min(margins) / cfg.COLOR_CLASS_MARGIN_FULL_SCORE, 0., 1.)
        color_score = .65 * absolute_color_score + .35 * separation_score
        aspect = feature["aspect_ratio"]
        shape = min(aspect, 1. / max(aspect, 1e-6))
        # 旋转正方形的轴对齐填充率会下降；优先使用凸包完整性而非要求1:1。
        solidity = feature["solidity"]
        contour = solidity if solidity is not None else clamp(feature["fill_ratio"] / cfg.IDEAL_FILL_RATIO, 0., 1.)
        uniformity = clamp(1. - max_std / (cfg.MAX_AB_STDEV * 1.5), 0., 1.)
        confidence = 0.40 * color_score + 0.20 * contour + 0.15 * shape + 0.15 * purity + 0.10 * uniformity
        minimum = cfg.SKIN_MIN_CANDIDATE_CONFIDENCE if color == "SKIN" else cfg.MIN_CANDIDATE_CONFIDENCE
        if confidence < minimum:
            self.reject("confidence")
            return None
        feature.update({"source": "lab_blob", "color": color, "width": feature["w"], "height": feature["h"],
                        "color_distance": distance, "confidence": confidence, "color_purity": purity,
                        "quality_verified": feature["statistics_complete"],
                        "quality_scores": {"color": color_score, "contour": contour, "shape": shape,
                                           "purity": purity, "uniformity": uniformity,
                                           "absolute_color": absolute_color_score,
                                           "class_separation": separation_score},
                        "class_margin": min(margins)})
        feature.pop("_visible_regions", None)
        feature.pop("probes", None)
        return feature


def _median(values):
    ordered = sorted(values)
    n = len(ordered)
    return ordered[n // 2] if n % 2 else (ordered[n // 2 - 1] + ordered[n // 2]) * 0.5


class TargetTracker:
    """有界多目标跟踪：确认、丢失保持、重新确认；LOST 永不参与规划。"""

    def __init__(self, cfg, clock=None):
        self.cfg, self.clock = cfg, clock or ticks_ms
        self.tracks, self.next_id = [], 1
        self.state = "SEARCH"
        self.frame_seq = 0

    def _required_hits(self, color):
        return self.cfg.SKIN_STABLE_FRAME_COUNT if color == "SKIN" else self.cfg.STABLE_FRAME_COUNT

    def _new(self, detection, now):
        return {"id": self.next_id, "data": copy_value(detection), "history": [],
                "cx": float(detection["cx"]), "cy": float(detection["cy"]),
                "vx": 0., "vy": 0., "hits": 0, "misses": 0, "state": "CONFIRM",
                "ever_confirmed": False, "last_seen": now, "last_frame": now,
                "recovery_hits": 0, "jitter": 0., "illumination_jump": False,
                "selection_latched": False, "confidence_smoothed": detection["confidence"],
                "full_reference": None, "last_full_seen": None, "partial_hits": 0,
                "seed_color_reference": None}

    def has_partial_reference(self, color, now=None):
        now = self.clock() if now is None else now
        return self.cfg.PARTIAL_TRACKING_ENABLED and any(
            track["data"]["color"] == color and (track["full_reference"] is not None or
                                                  track["seed_color_reference"] is not None)
            and 0 <= ticks_diff(now, track["last_seen"]) <= self.cfg.TRACK_LOST_MAX_MS
            for track in self.tracks)

    def partial_reference(self, color, feature, now=None):
        """只能续接已有完整目标；同色多目标归属不明确时拒绝补检。"""
        cfg = self.cfg
        now = self.clock() if now is None else now
        if not cfg.PARTIAL_TRACKING_ENABLED:
            return None
        matches = []
        box = tuple(feature[key] for key in ("x", "y", "w", "h"))
        for track in self.tracks:
            if (track["data"]["color"] != color or
                    not 0 <= ticks_diff(now, track["last_seen"]) <= cfg.TRACK_LOST_MAX_MS):
                continue
            anchor = track["full_reference"]
            if anchor is None and track["seed_color_reference"] is not None:
                # 五帧严格确认后的部分轨迹可用较低保持门续跟，但绝不变成完整参考。
                anchor = track["data"]  # 先只读几何；选中后才复制，避免每个颜色反复分配。
            if anchor is None:
                continue
            ratio = feature["pixels"] / float(max(1, anchor["pixels"]))
            anchor_box = tuple(anchor[key] for key in ("x", "y", "w", "h"))
            distance = (feature["cx"] - anchor["cx"]) ** 2 + (feature["cy"] - anchor["cy"]) ** 2
            if (not cfg.PARTIAL_MIN_VISIBLE_RATIO <= ratio <= cfg.PARTIAL_MAX_VISIBLE_RATIO or
                    box_iou(box, anchor_box) < cfg.PARTIAL_MIN_BBOX_IOU or
                    distance > cfg.PARTIAL_CENTER_GATE_PX ** 2):
                continue
            matches.append((distance, track["id"], anchor,
                            track["seed_color_reference"] if track["full_reference"] is None else None))
        matches.sort(key=lambda item: item[:2])
        if not matches or (len(matches) > 1 and
                matches[1][0] - matches[0][0] < cfg.PARTIAL_ASSOCIATION_COST_MARGIN):
            return None
        reference = copy_value(matches[0][2])
        reference["track_id"] = matches[0][1]
        if matches[0][3] is not None:
            reference["lab"] = matches[0][3]
            reference["reference_is_partial"] = True
        return reference

    def _update_partial(self, track, detection, now):
        # 残片质心是可见区域中心，不能将它平滑成原目标的真实中心。
        # 显示保持最后一次完整中心/框，同时单独输出本帧可见框。
        old = track["data"]
        box = old.get("_smooth_box")
        if track["full_reference"] is None:
            # 未见完整物体：仅显示当前可见颜色框，不虚构一个完整中心。
            current_box = tuple(detection[key] for key in ("x", "y", "w", "h"))
            box = current_box if box is None else tuple(
                box[k] + self.cfg.TRACK_EMA_ALPHA * (current_box[k] - box[k]) for k in range(4))
            track["cx"] += self.cfg.TRACK_EMA_ALPHA * (detection["cx"] - track["cx"])
            track["cy"] += self.cfg.TRACK_EMA_ALPHA * (detection["cy"] - track["cy"])
            if track["misses"]:
                track["partial_hits"] = 0
        elif box is None:
            anchor = track["full_reference"]
            box = tuple(anchor[key] for key in ("x", "y", "w", "h"))
        track["data"] = copy_value(detection)
        track["data"]["_smooth_box"] = box
        track["partial_hits"] += 1
        if track["full_reference"] is None:
            confirmed = track["partial_hits"] >= self.cfg.PARTIAL_SEED_CONFIRM_HITS
            track["state"] = "OCCLUDED" if confirmed else "RECOVER" if track["ever_confirmed"] else "CONFIRM"
            if confirmed:
                track["ever_confirmed"] = True
                if track["seed_color_reference"] is None:
                    track["seed_color_reference"] = tuple(detection["lab"])
        else:
            track["state"] = "OCCLUDED"
        track["misses"] = 0
        track["last_seen"], track["last_frame"] = now, now
        track["recovery_hits"] = 0
        track["history"] = []
        track["vx"], track["vy"] = 0., 0.
        track["selection_latched"] = False
        track["illumination_jump"] = False
        track["confidence_smoothed"] += self.cfg.TRACK_EMA_ALPHA * (
            detection["confidence"] - track["confidence_smoothed"])

    def _match_cost(self, track, detection, now):
        cfg = self.cfg
        old = track["data"]
        if old["color"] != detection["color"]:
            return None
        continuation = detection.get("continuation_of_track_id")
        if continuation is not None and continuation != track["id"]:
            return None
        if detection.get("is_partial", False) and not detection.get("partial_seed", False):
            if (detection.get("continuation_of_track_id") != track["id"] or
                    track["full_reference"] is None or not track["ever_confirmed"]):
                return None
            reference = self.partial_reference(detection["color"], detection, now)
            if reference is None or reference["track_id"] != track["id"]:
                return None
            if max(abs(reference["lab"][k] - detection["lab"][k]) for k in (1, 2)) > cfg.PARTIAL_MAX_AB_JUMP:
                return None
            return (reference["cx"] - detection["cx"]) ** 2 + (reference["cy"] - detection["cy"]) ** 2
        if old.get("is_partial", False) and track["full_reference"] is not None:
            old = track["full_reference"]
        a, b = max(1, old["bbox_area"]), max(1, detection["bbox_area"])
        if min(a, b) / float(max(a, b)) < cfg.TRACK_MAX_SIZE_RATIO_CHANGE:
            return None
        if max(abs(old["lab"][k] - detection["lab"][k]) for k in (1, 2)) > cfg.TRACK_MAX_AB_JUMP:
            return None
        dt = clamp(ticks_diff(now, track["last_seen"]) / 1000., 0., 0.2)
        px, py = old["cx"] + track["vx"] * dt, old["cy"] + track["vy"] * dt
        gate = clamp(max(self.cfg.POSITION_TOLERANCE, max(detection["w"], detection["h"]) * 0.4),
                     cfg.TRACK_MIN_GATE_PX, cfg.TRACK_MAX_GATE_PX)
        distance = (px - detection["cx"]) ** 2 + (py - detection["cy"]) ** 2
        return distance if distance <= gate * gate else None

    def _update(self, track, detection, now):
        cfg = self.cfg
        if detection.get("is_partial", False):
            self._update_partial(track, detection, now)
            return
        old = track["data"]
        raw_x, raw_y = float(detection["cx"]), float(detection["cy"])
        dt = ticks_diff(now, track["last_seen"]) / 1000.
        if dt > 0 and track["hits"]:
            vx, vy = (raw_x - old["cx"]) / dt, (raw_y - old["cy"]) / dt
            track["vx"] = 0.5 * track["vx"] + 0.5 * vx
            track["vy"] = 0.5 * track["vy"] + 0.5 * vy
        jump = abs(old["lab"][0] - detection["lab"][0]) > cfg.TRACK_MAX_L_JUMP
        if track["misses"] or jump or old.get("is_partial", False):
            track["state"] = "RECOVER" if track["ever_confirmed"] else "CONFIRM"
            track["recovery_hits"] = 0
            track["history"] = []
            track["vx"], track["vy"] = 0., 0.
            if not track["ever_confirmed"]:
                track["hits"] = 0
        track["illumination_jump"] = jump
        track["confidence_smoothed"] += cfg.TRACK_EMA_ALPHA * (
            detection["confidence"] - track["confidence_smoothed"])
        track["hits"] += 1
        track["misses"] = 0
        track["recovery_hits"] += 1
        track["last_seen"] = now
        track["last_frame"] = now
        history = track["history"]
        history.append((raw_x, raw_y, now))
        if len(history) > cfg.TRACK_WINDOW_SIZE:
            del history[0]
        speed = math.sqrt(track["vx"] ** 2 + track["vy"] ** 2)
        moving = speed > cfg.PLANNING_MAX_PIXEL_SPEED
        alpha = cfg.TRACK_EMA_MOVING_ALPHA if moving else cfg.TRACK_EMA_ALPHA
        # 移动目标直接EMA降低窗口延迟；静止目标先小窗口中位数抑制抖动。
        sx = raw_x if moving else _median([p[0] for p in history])
        sy = raw_y if moving else _median([p[1] for p in history])
        track["cx"] += alpha * (sx - track["cx"])
        track["cy"] += alpha * (sy - track["cy"])
        track["data"] = copy_value(detection)
        old_bbox = old.get("_smooth_box", (old["x"], old["y"], old["w"], old["h"]))
        track["data"]["_smooth_box"] = tuple(old_bbox[k] + alpha * (detection[key] - old_bbox[k])
                                               for k, key in enumerate(("x", "y", "w", "h")))
        if len(history) > 2:
            # 去线性运动后的残差；正常连续移动不等同于噪声抖动。
            elapsed = max(1, ticks_diff(history[-1][2], history[0][2]))
            error = 0.
            for px, py, stamp in history:
                fraction = ticks_diff(stamp, history[0][2]) / float(elapsed)
                ex = history[0][0] + fraction * (history[-1][0] - history[0][0])
                ey = history[0][1] + fraction * (history[-1][1] - history[0][1])
                error += (px - ex) ** 2 + (py - ey) ** 2
            track["jitter"] = math.sqrt(error / len(history))
        else:
            track["jitter"] = 0.
        if track["state"] == "RECOVER":
            confirmed = track["recovery_hits"] >= cfg.TRACK_RECOVERY_HITS
        else:
            confirmed = track["hits"] >= self._required_hits(detection["color"])
        if confirmed:
            track["state"], track["ever_confirmed"] = "TRACK", True
            if (detection.get("quality_verified", False) and
                    detection["confidence"] >= cfg.MIN_SELECTION_CONFIDENCE):
                track["full_reference"] = copy_value(detection)
                track["last_full_seen"] = now
                track["partial_hits"] = 0

    def _export(self, track, now):
        cfg = self.cfg
        data = copy_value(track["data"])
        partial = data.get("is_partial", False)
        visible_box = tuple(data[key] for key in ("x", "y", "w", "h"))
        box = data.pop("_smooth_box", (data["x"], data["y"], data["w"], data["h"]))
        data.update({"x": int(round(box[0])), "y": int(round(box[1])), "w": int(round(box[2])), "h": int(round(box[3]))})
        data["width"], data["height"] = data["w"], data["h"]
        data["raw_center_x"], data["raw_center_y"] = float(track["data"]["cx"]), float(track["data"]["cy"])
        data["cx"], data["cy"] = int(round(track["cx"])), int(round(track["cy"]))
        data["center_x"], data["center_y"] = track["cx"], track["cy"]
        age = max(0, ticks_diff(now, track["last_seen"]))
        # 规划速度用窗口线性拟合，而非把单帧1px噪声误判为快速运动。
        history = track["history"]
        speed = math.sqrt(track["vx"] ** 2 + track["vy"] ** 2)
        if len(history) >= 3:
            times = [ticks_diff(p[2], history[0][2]) / 1000. for p in history]
            mt = sum(times) / len(times)
            mx = sum(p[0] for p in history) / len(history)
            my = sum(p[1] for p in history) / len(history)
            denominator = sum((t - mt) ** 2 for t in times)
            if denominator > 1e-9:
                vx = sum((t - mt) * (p[0] - mx) for t, p in zip(times, history)) / denominator
                vy = sum((t - mt) * (p[1] - my) for t, p in zip(times, history)) / denominator
                speed = math.sqrt(vx * vx + vy * vy)
        fresh = track["misses"] == 0 and age <= cfg.TRACK_STALE_MAX_MS
        qualified = fresh and track["state"] == "TRACK" and data.get("quality_verified", False)
        if not qualified:
            track["selection_latched"] = False
        elif track["selection_latched"]:
            if data["confidence"] < cfg.MIN_SELECTION_KEEP_CONFIDENCE:
                track["selection_latched"] = False
        elif data["confidence"] >= cfg.MIN_SELECTION_CONFIDENCE:
            track["selection_latched"] = True
        selected = qualified and track["selection_latched"]
        ready = (selected and len(track["history"]) >= cfg.PLANNING_MIN_SAMPLES
                 and speed <= cfg.PLANNING_MAX_PIXEL_SPEED and track["jitter"] <= cfg.TRACK_JITTER_MAX_PX)
        data.update({"schema_version": 2, "object_type": "color_block", "object_type_verified": False,
                     "track_id": track["id"], "bounding_box": (data["x"], data["y"], data["w"], data["h"]),
                     "stable_state": track["state"], "missed_frames": track["misses"],
                     "confirmation_hits": track["hits"], "observation_age_ms": age, "fresh": fresh,
                     "frame_seq": self.frame_seq, "frame_timestamp_ms": now,
                     "last_observed_timestamp_ms": track["last_seen"],
                     "timestamp_kind": "snapshot_return", "jitter_rms_px": track["jitter"],
                     "pixel_speed_px_s": speed, "stability_score": 1. / (1. + track["jitter"]),
                     "confidence_smoothed": track["confidence_smoothed"],
                     "selection_hysteresis_active": track["selection_latched"],
                     "eligible_for_selection": bool(selected), "planning_ready": bool(ready),
                     "actuation_enabled": False, "confidence_is_probability": False,
                     "center_definition": "visible_color_region_centroid", "top_face_center_verified": False,
                     "is_partial": partial, "center_is_estimated": partial,
                     "visible_bounding_box": visible_box,
                     "visible_center_x": data["raw_center_x"], "visible_center_y": data["raw_center_y"],
                     "last_full_observed_timestamp_ms": track["last_full_seen"],
                     "full_observation_age_ms": (None if track["last_full_seen"] is None else
                                                  max(0, ticks_diff(now, track["last_full_seen"]))),
                     "partial_observation_hits": track["partial_hits"],
                     "image_coordinate_frame": "400x240_rgb565_rotated180",
                     "illumination_jump": track["illumination_jump"]})
        if partial:
            data["center_definition"] = ("last_full_center_held_due_to_occlusion"
                                         if track["full_reference"] is not None else
                                         "visible_fragment_centroid_full_center_unknown")
            data["full_center_known"] = track["full_reference"] is not None
            data["eligible_for_selection"], data["planning_ready"] = False, False
            data["pixel_speed_px_s"] = None  # 部分遮挡时不能声称目标静止。
            data["stability_score"] = 0.
        return data

    def update(self, detections, frame_timestamp_ms=None):
        now = self.clock() if frame_timestamp_ms is None else frame_timestamp_ms
        self.frame_seq += 1
        # 相机阻塞/暂停超过时限，即使像素相同也必须重新确认，不能复活旧TRACK。
        self.tracks = [track for track in self.tracks
                       if 0 <= ticks_diff(now, track["last_seen"]) <= self.cfg.TRACK_LOST_MAX_MS]
        for track in self.tracks:
            if ticks_diff(now, track["last_seen"]) > self.cfg.TRACK_STALE_MAX_MS:
                track["misses"] = max(1, track["misses"])
        detections = sorted(detections, key=lambda item: item["confidence"], reverse=True)[:self.cfg.MAX_TOTAL_CANDIDATES]
        # 全局贪心按匹配代价排序：检测输入顺序不会先抢走别人的近邻轨迹。
        pairs = []
        for ti, track in enumerate(self.tracks):
            for di, detection in enumerate(detections):
                cost = self._match_cost(track, detection, now)
                if cost is not None:
                    pairs.append((cost, ti, di))
        pairs.sort()
        matched_t, matched_d = set(), set()
        for _, ti, di in pairs:
            if ti not in matched_t and di not in matched_d:
                self._update(self.tracks[ti], detections[di], now)
                matched_t.add(ti)
                matched_d.add(di)
        survivors = []
        for ti, track in enumerate(self.tracks):
            if ti not in matched_t:
                track["misses"] += 1
                track["recovery_hits"] = 0
                if not track["ever_confirmed"]:
                    continue  # 未确认目标禁止断续累计。
                track["state"] = "LOST"
                track["data"]["confidence"] *= 0.85
            maximum = self.cfg.SKIN_LOST_FRAME_TOLERANCE if track["data"]["color"] == "SKIN" else self.cfg.LOST_FRAME_TOLERANCE
            if track["misses"] <= maximum and ticks_diff(now, track["last_seen"]) <= self.cfg.TRACK_LOST_MAX_MS:
                survivors.append(track)
        self.tracks = survivors
        for di, detection in enumerate(detections):
            if (di not in matched_d and (not detection.get("is_partial", False) or
                                         detection.get("partial_seed", False))
                    and len(self.tracks) < self.cfg.MAX_TRACKS):
                track = self._new(detection, now)
                self.next_id += 1
                self._update(track, detection, now)
                self.tracks.append(track)
        states = [track["state"] for track in self.tracks]
        self.state = "TRACK" if "TRACK" in states else "OCCLUDED" if "OCCLUDED" in states else "RECOVER" if "RECOVER" in states else "CONFIRM" if "CONFIRM" in states else "LOST" if "LOST" in states else "SEARCH"
        exported = [self._export(track, now) for track in self.tracks if track["ever_confirmed"]]
        exported.sort(key=lambda item: (self.cfg.COLOR_ORDER.index(item["color"]), item["track_id"]))
        return exported

    def status(self):
        return {"stable_state": self.state, "tracks": len(self.tracks), "frame_seq": self.frame_seq,
                "track_states": {str(track["id"]): track["state"] for track in self.tracks}}
