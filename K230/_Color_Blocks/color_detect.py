# ============================================================
# K230 五色实体方块识别模块
#
# 保留原工程的 LAB find_blobs 方案，并增加：
#   1) 面积 / 宽高比 / 填充率过滤；
#   2) 平均 LAB 到颜色中心的距离评分；
#   3) 重叠候选冲突消解，避免同一实体出现两个颜色框；
#   4) 多目标、多帧稳定跟踪；
#   5) 与显示解耦的 get_detections() 输出接口。
# ============================================================

import gc
import math

import image
from media.sensor import *
from media.display import *
from media.media import *

import config
from vision_pipeline import (AdaptiveLabModel, ImagePreprocessor,
                             BlobFeatureExtractor, CandidateJudge, TargetTracker,
                             copy_value, ticks_ms, ticks_diff)


_active_detector = None

# 5x7 ASCII rows (MSB is the left pixel).  Keep the fallback independent of
# native draw_string/copy: this firmware can silently produce empty glyphs.
_ASCII_ROWS = {
    'A': (14,17,17,31,17,17,17), 'B': (30,17,17,30,17,17,30),
    'C': (14,17,16,16,16,17,14), 'D': (30,17,17,17,17,17,30),
    'E': (31,16,16,30,16,16,31), 'F': (31,16,16,30,16,16,16),
    'G': (14,17,16,23,17,17,15), 'H': (17,17,17,31,17,17,17),
    'I': (14,4,4,4,4,4,14), 'J': (7,2,2,2,2,18,12),
    'K': (17,18,20,24,20,18,17), 'L': (16,16,16,16,16,16,31),
    'M': (17,27,21,21,17,17,17), 'N': (17,25,21,19,17,17,17),
    'O': (14,17,17,17,17,17,14), 'P': (30,17,17,30,16,16,16),
    'Q': (14,17,17,17,21,18,13), 'R': (30,17,17,30,20,18,17),
    'S': (15,16,16,14,1,1,30), 'T': (31,4,4,4,4,4,4),
    'U': (17,17,17,17,17,17,14), 'V': (17,17,17,17,17,10,4),
    'W': (17,17,17,21,21,21,10), 'X': (17,17,10,4,10,17,17),
    'Y': (17,17,10,4,4,4,4), 'Z': (31,1,2,4,8,16,31),
    '0': (14,17,19,21,25,17,14), '1': (4,12,4,4,4,4,14),
    '2': (14,17,1,2,4,8,31), '3': (30,1,1,14,1,1,30),
    '4': (2,6,10,18,31,2,2), '5': (31,16,16,30,1,1,30),
    '6': (14,16,16,30,17,17,14), '7': (31,1,2,4,8,8,8),
    '8': (14,17,17,14,17,17,14), '9': (14,17,17,15,1,1,14),
    ' ': (0,0,0,0,0,0,0), '.': (0,0,0,0,0,6,6),
    ',': (0,0,0,0,6,6,4), ':': (0,6,6,0,6,6,0),
    '#': (10,31,10,10,31,10,0), '(': (2,4,8,8,8,4,2),
    ')': (8,4,2,2,2,4,8), '/': (1,2,2,4,8,8,16),
    '+': (0,4,4,31,4,4,0), '-': (0,0,0,31,0,0,0),
    '_': (0,0,0,0,0,0,31), '=': (0,0,31,0,31,0,0),
    '?': (14,17,1,2,4,0,4),
}


def _clamp(value, low, high):
    if value < low:
        return low
    if value > high:
        return high
    return value


def _copy_detection(item):
    """MicroPython 兼容的浅拷贝，防止外部改坏内部跟踪状态。"""
    result = {}
    for key in item:
        result[key] = item[key]
    return result


class ColorDetector:
    def __init__(self):
        global _active_detector

        self.sensor = None
        self.osd = None
        self.lcd_enabled = config.LCD_ENABLED
        self._display_initialized = False
        self._media_initialized = False

        self.preprocessor = ImagePreprocessor(config)
        self.color_model = AdaptiveLabModel(config)
        self.feature_extractor = BlobFeatureExtractor(config)
        self.candidate_judge = CandidateJudge(config, self.color_model)
        self.tracker = TargetTracker(config)
        self._timings = {}
        self.budget_dropped_count = 0
        self._latest_detections = []
        self._frame_index = 0
        self.raw_candidate_count = 0
        self.filtered_candidate_count = 0
        self.rect_candidate_count = 0
        self.partial_candidate_count = 0
        self.partial_rescues = {}
        self._frame_timestamp_ms = None
        # Some CanMV images have no FreeType font backend.  Text is an OSD
        # convenience and must not stop camera detection when unavailable.
        self._text_overlay_enabled = True
        self._text_overlay_error_reported = False
        self._text_backend = "advanced"
        self._bitmap_glyphs = None
        # NPU 后端（config.DETECTOR_BACKEND = "NPU"）：先找框分颜色，框内再做 LAB。
        self.backend = config.DETECTOR_BACKEND
        self.npu = None
        self.npu_classes = ()
        self.npu_error = None
        self._npu_frame = None
        self.npu_boxes = None
        self.npu_relaxed_count = 0
        self.npu_relax_skipped_count = 0
        self.npu_lab_fallback_count = 0

        try:
            self._init_camera()
        except BaseException:
            # If sensor/display/media setup fails before main() receives the
            # detector object, its finally block cannot release partially
            # initialized resources.  Clean up here before propagating the
            # original exception.
            self.deinit()
            raise
        _active_detector = self

    # ---------------- 摄像头 ----------------
    def _init_camera(self):
        self.sensor = Sensor()
        self.sensor.reset()

        if config.ROTATE_180:
            self.sensor.set_hmirror(True)
            self.sensor.set_vflip(True)

        if self.lcd_enabled:
            # chn0：YUV 原始画面由硬件直接送 LCD 视频层。
            self.sensor.set_framesize(width=config.LCD_W,
                                      height=config.LCD_H)
            self.sensor.set_pixformat(Sensor.YUV420SP)
            bind_info = self.sensor.bind_info()
            Display.bind_layer(**bind_info, layer=Display.LAYER_VIDEO1)

            self._display_initialized = True
            # Set the flag before init: Display.init may partially allocate
            # resources before raising, and deinit() must still be attempted.
            Display.init(Display.ST7701,
                         width=config.LCD_W,
                         height=config.LCD_H,
                         to_ide=True,
                         # Reserve all OSD slots used by this display path.
                         osd_num=4)

        # chn2：RGB565 仅用于识别。find_blobs/get_statistics 内部按 LAB 工作。
        self.sensor.set_framesize(width=config.PROC_W,
                                  height=config.PROC_H,
                                  chn=CAM_CHN_ID_2)
        self.sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_2)
        if self.backend == "NPU":
            # chn1：与 chn2 同尺寸同视场的平面 RGB，只送 NPU（训练图也取自 chn1）。
            # 通道必须在 MediaManager.init 之前配置。
            self.sensor.set_framesize(width=config.PROC_W,
                                      height=config.PROC_H,
                                      chn=CAM_CHN_ID_1)
            self.sensor.set_pixformat(Sensor.RGBP888, chn=CAM_CHN_ID_1)

        self._media_initialized = True
        # As above, retain the cleanup flag across a partial init failure.
        MediaManager.init()
        self.sensor.run()

        # K230 v1.8 明确支持该接口。白平衡/自动增益的旧接口在当前
        # 固件中不受支持，因此这里不调用。
        self.sensor.auto_exposure(config.AUTO_EXPOSURE)
        if self.backend == "NPU":
            self._init_npu()

        if self.lcd_enabled:
            self.osd = image.Image(config.LCD_W,
                                   config.LCD_H,
                                   image.ARGB8888)
            self.osd.clear()
            # 在调用线程验证字体/建立小字模缓存，避免首个跟踪帧卡在字体初始化。
            self._draw_text(0, 0, 18, "VISION", (255, 255, 255))
            self.osd.clear()

    def _init_npu(self):
        """加载 NPU 模型；失败只记录原因并退回 LAB，不影响相机与识别启动。"""
        try:
            from npu_detector import CLASSES, NpuCubeDetector
            self.npu = NpuCubeDetector(config)
            self.npu_classes = CLASSES
            print("[VISION] NPU 方块检测已加载：%s" % config.NPU_KMODEL_PATH)
        except Exception as error:
            self._npu_failed("加载", error)

    def _npu_failed(self, stage, error):
        self.npu_error = "%s %s: %s" % (stage, type(error).__name__, str(error))
        print("[VISION][WARN] NPU 检测%s失败，退回 LAB：%s" % (stage, self.npu_error))
        if self.npu is not None:
            try:
                self.npu.deinit()
            except Exception:
                pass
        self.npu = None
        self.npu_classes = ()
        self.backend = "LAB"

    def snapshot(self, timeout=1500):
        """读取一帧并设置有限超时，避免相机异常时永久占住解释器。"""
        if self.npu is not None:
            # 同一次触发的 chn1 帧；取不到时本帧按 LAB 全画面处理。
            self._npu_frame = self.sensor.snapshot(
                chn=CAM_CHN_ID_1, timeout=timeout)
        image_frame = self.sensor.snapshot(
            chn=CAM_CHN_ID_2, timeout=timeout)
        if image_frame is None:
            raise RuntimeError("摄像头取帧超时或返回空图像")
        return image_frame

    def warmup(self, frames=None):
        """让自动曝光先稳定，再开始颜色判断。"""
        if frames is None:
            frames = config.WARMUP_FRAMES

        for index in range(frames):
            img = self.snapshot()
            img = None
            completed = index + 1
            if completed % 5 == 0 or completed == frames:
                print("[VISION] 自动曝光预热进度=%d/%d" %
                      (completed, frames))

        if (config.AUTO_EXPOSURE and
                config.LOCK_EXPOSURE_AFTER_WARMUP):
            # 关闭自动曝光会保留当时的曝光值。默认不开启此选项，
            # 以适应现场缓慢光照变化。
            self.sensor.auto_exposure(False)
            if config.DEBUG:
                try:
                    print("[VISION] 曝光已锁定，当前=%sus" %
                          str(self.sensor.exposure()))
                except Exception:
                    print("[VISION] 曝光已锁定")

        gc.collect()

    # ---------------- 单帧检测 ----------------
    def preprocess_image(self, img):
        return self.preprocessor.process(img)

    def _center_roi(self, x, y, w, h):
        scale = config.CENTER_SAMPLE_SCALE
        rw = max(4, int(w * scale))
        rh = max(4, int(h * scale))
        rx = x + (w - rw) // 2
        ry = y + (h - rh) // 2

        rx = _clamp(rx, 0, config.PROC_W - 1)
        ry = _clamp(ry, 0, config.PROC_H - 1)
        rw = min(rw, config.PROC_W - rx)
        rh = min(rh, config.PROC_H - ry)
        return (rx, ry, rw, rh)

    def _mean_lab(self, img, roi):
        stats = img.get_statistics(roi=roi)
        return (stats.l_mean(), stats.a_mean(), stats.b_mean())

    def _lab_distance(self, lab, center):
        dl = ((lab[0] - center[0]) / config.LAB_L_SCALE)
        da = ((lab[1] - center[1]) / config.LAB_A_SCALE)
        db = ((lab[2] - center[2]) / config.LAB_B_SCALE)
        dl *= config.LAB_L_WEIGHT
        return math.sqrt(dl * dl + da * da + db * db)

    def _skin_touches_roi_border(self, x, y, w, h):
        """拒绝被检测 ROI 截断的低色度候选，防止桌面边缘伪装成 SKIN。"""
        roi_x, roi_y, roi_w, roi_h = config.SKIN_DETECTION_ROI
        margin = config.SKIN_ROI_BORDER_MARGIN
        return (x <= roi_x + margin or
                y <= roi_y + margin or
                x + w >= roi_x + roi_w - margin or
                y + h >= roi_y + roi_h - margin)

    def _skin_inside_excluded_region(self, x, y, w, h):
        """用候选中心排除左右夹爪本体，不影响夹爪之间的目标。"""
        cx = x + w // 2
        cy = y + h // 2
        for rx, ry, rw, rh in config.SKIN_EXCLUDE_REGIONS:
            if (cx >= rx and cx < rx + rw and
                    cy >= ry and cy < ry + rh):
                return True
        return False

    def _candidate_from_blob(self, img, name, blob):
        feature = self.feature_extractor.geometry(blob)
        roi = config.SKIN_DETECTION_ROI if name == "SKIN" else config.DETECTION_ROI
        return self._candidate_from_feature(img, name, feature, roi)

    def _candidate_from_feature(self, img, name, feature, roi, allow_statistics=True):
        reference = self.tracker.partial_reference(name, feature, self._frame_timestamp_ms)
        strict = self.candidate_judge.geometry_allowed(name, feature, roi)
        reason = self.candidate_judge.last_rejection
        partial = self.candidate_judge.partial_geometry_allowed(name, feature, roi, reference)
        seed = False
        if not strict and not partial and reference is None:
            seed = self.candidate_judge.partial_geometry_allowed(name, feature, roi, None, seed=True)
        visibility_loss = (reference is not None and partial and (
            (feature["pixels"] < reference["pixels"] * config.PARTIAL_VISIBILITY_AREA_RATIO and
             feature["bbox_area"] < reference["bbox_area"] * config.PARTIAL_VISIBILITY_BBOX_RATIO) or
            (feature["solidity"] is not None and reference.get("solidity") is not None and
             feature["solidity"] < reference["solidity"] - config.PARTIAL_SOLIDITY_DROP) or
            feature["fill_ratio"] < reference["fill_ratio"] - config.PARTIAL_FILL_RATIO_DROP))
        if not strict and not partial and not seed:
            return None
        if not allow_statistics or self.feature_extractor.statistics_calls + 3 > config.MAX_STATISTICS_CALLS_PER_FRAME:
            self.budget_dropped_count += 1
            return None
        self.feature_extractor.colors(img, feature, partial=(not strict or visibility_loss))
        if strict and not visibility_loss:
            candidate = self.candidate_judge.evaluate(name, feature)
            if candidate is not None:
                return candidate
            reason = self.candidate_judge.last_rejection
        if partial or seed:
            reason = "visibility_loss" if visibility_loss and strict else reason
            candidate = self.candidate_judge.evaluate_partial(name, feature, reference, reason, seed=seed)
            if candidate is not None:
                self.partial_rescues[reason] = self.partial_rescues.get(reason, 0) + 1
                return candidate
        return None

    def _skin_rect_candidates(self, img):
        """为低色度 SKIN 提供几何兜底，再用 LAB 中心严格复核。"""
        candidates = []
        rects = img.find_rects(roi=config.SKIN_RECT_ROI,
                               threshold=config.SKIN_RECT_THRESHOLD)
        self.rect_candidate_count = len(rects)

        for rect in rects:
            x, y, w, h = rect.rect()
            if w <= 0 or h <= 0:
                continue
            if self._skin_touches_roi_border(x, y, w, h):
                continue
            if self._skin_inside_excluded_region(x, y, w, h):
                continue

            bbox_area = w * h
            if (bbox_area < config.SKIN_RECT_MIN_AREA or
                    bbox_area > config.SKIN_RECT_MAX_AREA):
                continue

            aspect = w / float(h)
            if (aspect < config.MIN_ASPECT_RATIO or
                    aspect > config.MAX_ASPECT_RATIO):
                continue

            sample_roi = self._center_roi(x, y, w, h)
            lab = self._mean_lab(img, sample_roi)
            distance = self._lab_distance(
                lab, config.COLOR_CENTERS["SKIN"])
            if distance > config.SKIN_RECT_MAX_COLOR_DISTANCE:
                continue

            if aspect >= 1.0:
                shape_score = 1.0 / aspect
            else:
                shape_score = aspect
            color_score = (1.0 - distance /
                           config.SKIN_RECT_MAX_COLOR_DISTANCE)
            confidence = 0.75 * color_score + 0.25 * shape_score
            if confidence < config.MIN_CONFIDENCE:
                continue

            candidates.append({
                "source": "skin_rect",
                "color": "SKIN",
                "x": x,
                "y": y,
                "cx": x + w // 2,
                "cy": y + h // 2,
                "w": w,
                "h": h,
                "width": w,
                "height": h,
                # 矩形兜底没有颜色像素计数，area 明确使用外接框面积。
                "pixels": bbox_area,
                "area": bbox_area,
                "bbox_area": bbox_area,
                "aspect_ratio": aspect,
                "fill_ratio": 1.0,
                "lab": lab,
                "color_distance": distance,
                "confidence": confidence,
            })

        return candidates

    def _scan_color(self, img, name, threshold, scan_roi, detection_roi, minimum, counts):
        """在 scan_roi 内按一个 LAB 阈值找连通域并逐个评估。

        counts=[原始连通域数, 已做颜色统计的候选数]，同一颜色多次扫描（NPU 多个框）共用，
        保证每色颜色统计预算不因框多而放大。几何门始终按 detection_roi 判断截断。"""
        blobs = img.find_blobs(
            [threshold], roi=scan_roi,
            pixels_threshold=max(config.PIXELS_THRESHOLD, minimum),
            area_threshold=config.AREA_THRESHOLD,
            merge=False, margin=config.MARGIN)
        counts[0] += len(blobs)
        # 仅保留最大的有限候选；几何硬门优先，颜色统计最多每色3次。
        # 原生扫描仍在C层进行，不增加整帧副本或Python逐像素循环。
        blobs.sort(key=lambda blob: blob.pixels(), reverse=True)
        self.budget_dropped_count += max(0, len(blobs) - config.MAX_RAW_BLOBS_PER_COLOR)
        found = []
        for blob in blobs[:config.MAX_RAW_BLOBS_PER_COLOR]:
            feature = self.feature_extractor.geometry(blob)
            before = self.feature_extractor.statistics_calls
            candidate = self._candidate_from_feature(
                img, name, feature, detection_roi,
                allow_statistics=counts[1] < config.MAX_FEATURE_CANDIDATES_PER_COLOR)
            if self.feature_extractor.statistics_calls != before:
                counts[1] += 1
            if candidate is not None:
                found.append(candidate)
        return found

    def _relaxed_threshold(self, threshold):
        l_lo, l_hi, a_lo, a_hi, b_lo, b_hi = threshold
        rl, rab = config.NPU_RELAX_L, config.NPU_RELAX_AB
        return (max(0, l_lo - rl), min(100, l_hi + rl),
                max(-128, a_lo - rab), min(127, a_hi + rab),
                max(-128, b_lo - rab), min(127, b_hi + rab))

    def _npu_scan_roi(self, box, detection_roi):
        """NPU 框外扩 NPU_ROI_MARGIN，再裁进检测 ROI；完全在 ROI 外返回 None。"""
        margin = config.NPU_ROI_MARGIN
        rx, ry, rw, rh = detection_roi
        x0 = max(rx, box["x"] - margin)
        y0 = max(ry, box["y"] - margin)
        x1 = min(rx + rw, box["x"] + box["w"] + margin)
        y1 = min(ry + rh, box["y"] + box["h"] + margin)
        if x1 - x0 < 4 or y1 - y0 < 4:
            return None
        return (x0, y0, x1 - x0, y1 - y0)

    def _has_recent_track(self, name):
        now = self._frame_timestamp_ms
        if now is None:
            return False
        return any(track["data"]["color"] == name and
                   0 <= ticks_diff(now, track["last_seen"]) <= config.TRACK_LOST_MAX_MS
                   for track in self.tracker.tracks)

    def _scan_npu_boxes(self, img, name, boxes, threshold, detection_roi, minimum, counts):
        """只在 NPU 框内找连通域；连通域中心须落在原 NPU 框内（排除框边缘带进来的邻块）。
        原阈值没有合格候选时放宽阈值再试一次，放宽后的候选仍须通过全部原有门。
        只有 NPU 分数够高、框形状像方块时才放宽（10-17 现场：试训模型把干扰物报成
        蓝框，放宽阈值后在假框里连出了短暂的假候选）。"""
        found = []
        for box in boxes:
            roi = self._npu_scan_roi(box, detection_roi)
            if roi is None:
                continue
            relaxed = False
            hits = self._scan_color(img, name, threshold, roi, detection_roi, minimum, counts)
            hits = [item for item in hits if self._center_inside(item, box)]
            if (not any(not item.get("is_partial", False) for item in hits) and
                    not self._relax_allowed(box)):
                self.npu_relax_skipped_count += 1
            elif not any(not item.get("is_partial", False) for item in hits):
                # 没有候选，或只有残缺候选（如绿块暗侧面按原阈值连不上）：放宽再试，
                # 放宽后有完整候选才替换；否则保留原结果（残缺续跟照旧）。
                retry = self._scan_color(img, name, self._relaxed_threshold(threshold),
                                         roi, detection_roi, minimum, counts)
                retry = [item for item in retry if self._center_inside(item, box)]
                if (not hits and retry) or any(not item.get("is_partial", False) for item in retry):
                    hits = [item for item in retry if not item.get("is_partial", False)] or retry
                    relaxed = True
                    self.npu_relaxed_count += 1
            for item in hits:
                item["detector"] = "npu"
                item["npu_score"] = box["score"]
                item["npu_relaxed_threshold"] = relaxed
            found += hits
        return found

    def _relax_allowed(self, box):
        aspect = box["w"] / float(max(1, box["h"]))
        low, high = config.NPU_RELAX_ASPECT_RANGE
        return box["score"] >= config.NPU_RELAX_MIN_SCORE and low <= aspect <= high

    def _center_inside(self, item, box):
        return (box["x"] <= item["cx"] <= box["x"] + box["w"] and
                box["y"] <= item["cy"] <= box["y"] + box["h"])

    def _run_npu(self):
        """返回本帧 NPU 框；None 表示本帧不用 NPU（未启用、没取到 chn1 帧或推理失败）。"""
        frame, self._npu_frame = self._npu_frame, None
        if self.npu is None or frame is None:
            return None
        try:
            return self.npu.detect(frame)
        except Exception as error:
            self._npu_failed("推理", error)
            return None

    def detect_color_blobs(self, img):
        candidates = []
        raw_count = 0
        self.rect_candidate_count = 0
        self.budget_dropped_count = 0
        self.partial_rescues = {}
        self.npu_relaxed_count = 0
        self.npu_relax_skipped_count = 0
        self.npu_lab_fallback_count = 0
        self.feature_extractor.statistics_calls = 0
        self.candidate_judge.rejections = {}
        npu_boxes = self.npu_boxes
        names = config.COLOR_ORDER
        fast = getattr(config, "VISION_FAST_MODE", False)
        if fast and config.INTEGRATION_TARGET_COLOR in names:
            # 单目标快速模式：只扫目标颜色（其他物块不再检测，见 config 说明）
            names = (config.INTEGRATION_TARGET_COLOR,)
        for name in names:
            threshold = self.color_model.threshold(name)
            detection_roi = config.SKIN_DETECTION_ROI if name == "SKIN" else config.DETECTION_ROI
            minimum = max(config.MIN_AREA, config.SKIN_MIN_AREA if name == "SKIN" else 0)
            if self.tracker.has_partial_reference(name, self._frame_timestamp_ms):
                minimum = config.PARTIAL_MIN_AREA
            counts = [0, 0]
            boxes = None
            if npu_boxes is not None and name in self.npu_classes:
                boxes = [box for box in npu_boxes if box["color"] == name]
                if not boxes and self._has_recent_track(name):
                    # NPU 这一帧没看到已有目标（如被夹爪挡住大半）：这一色按原方式全画面扫，
                    # 保持遮挡续跟；没有既有目标时不扫，NPU 没框的颜色不产生候选。
                    boxes = None
                    self.npu_lab_fallback_count += 1
            if boxes is None:
                candidates += self._scan_color(img, name, threshold, detection_roi,
                                               detection_roi, minimum, counts)
            else:
                candidates += self._scan_npu_boxes(img, name, boxes, threshold,
                                                   detection_roi, minimum, counts)
            raw_count += counts[0]

        # 保留旧矩形兜底供诊断，但无真实颜色像素/完整统计的结果禁止规划。
        if (config.ENABLE_SKIN_RECT_FALLBACK and not fast and
                self._frame_index % config.SKIN_RECT_EVERY_N_FRAMES == 0):
            for candidate in self._skin_rect_candidates(img)[:config.MAX_FEATURE_CANDIDATES_PER_COLOR]:
                if self.candidate_judge.geometry_allowed(
                        "SKIN", dict(candidate, components=None, solidity=None), config.SKIN_DETECTION_ROI):
                    candidate["quality_verified"] = False
                    candidates.append(candidate)
            raw_count += self.rect_candidate_count
        candidates.sort(key=lambda item: (item.get("is_partial", False), -item["confidence"]))
        self.budget_dropped_count += max(0, len(candidates) - config.MAX_TOTAL_CANDIDATES)
        candidates = candidates[:config.MAX_TOTAL_CANDIDATES]
        self.raw_candidate_count = raw_count
        self.filtered_candidate_count = len(candidates)
        self.partial_candidate_count = sum(1 for item in candidates if item.get("is_partial", False))
        return candidates

    # ---------------- 颜色冲突 ----------------
    def _overlap_metrics(self, first, second):
        left = max(first["x"], second["x"])
        top = max(first["y"], second["y"])
        right = min(first["x"] + first["w"],
                    second["x"] + second["w"])
        bottom = min(first["y"] + first["h"],
                     second["y"] + second["h"])

        if right <= left or bottom <= top:
            return (0.0, 0.0)

        intersection = (right - left) * (bottom - top)
        area_first = first["w"] * first["h"]
        area_second = second["w"] * second["h"]
        union = area_first + area_second - intersection
        iou = intersection / float(union) if union > 0 else 0.0
        smaller = min(area_first, area_second)
        contained = intersection / float(smaller) if smaller > 0 else 0.0
        return (iou, contained)

    def _same_physical_target(self, first, second):
        iou, contained = self._overlap_metrics(first, second)
        return (iou >= config.CONFLICT_IOU_THRESHOLD or
                contained >= config.CONFLICT_INTERSECTION_RATIO)

    def resolve_color_conflicts(self, candidates):
        # 每个候选的 confidence 已包含 LAB 中心距离。按分数从高到低保留，
        # 与已保留框明显重叠的较低分候选被舍弃。
        ordered = list(candidates)
        ordered.sort(key=lambda item: (item.get("is_partial", False), -item["confidence"]))

        accepted = []
        for candidate in ordered:
            conflict = False
            for kept in accepted:
                if self._same_physical_target(candidate, kept):
                    conflict = True
                    break
            if not conflict:
                accepted.append(candidate)

        return accepted

    # ---------------- 多帧稳定跟踪/结构化输出 ----------------
    def update_tracking(self, detections, frame_timestamp_ms=None):
        self._latest_detections = self.tracker.update(detections, frame_timestamp_ms)
        self.color_model.observe(self._latest_detections, self._frame_index)
        return copy_value(self._latest_detections)

    def detect(self, img, frame_timestamp_ms=None):
        """保留原入口；记录取帧返回时刻而非声称硬件曝光时间。"""
        self._frame_index += 1
        started = ticks_ms()
        if frame_timestamp_ms is None:
            frame_timestamp_ms = started
        self._frame_timestamp_ms = frame_timestamp_ms
        self.npu_boxes = self._run_npu()
        npu_done = ticks_ms()
        img = self.preprocess_image(img)
        preprocessed = ticks_ms()
        candidates = self.detect_color_blobs(img)
        featured = ticks_ms()
        detections = self.resolve_color_conflicts(candidates)
        result = self.update_tracking(detections, frame_timestamp_ms)
        ended = ticks_ms()
        self._timings = {"npu_ms": ticks_diff(npu_done, started),
                         "preprocess_ms": ticks_diff(preprocessed, npu_done),
                         "feature_ms": ticks_diff(featured, preprocessed),
                         "tracking_ms": ticks_diff(ended, featured),
                         "total_ms": ticks_diff(ended, started)}
        return result

    def get_detections(self):
        """包括短暂LOST显示保持；控制端必须检查fresh/eligible/planning_ready。"""
        result = copy_value(self._latest_detections)
        now = self.tracker.clock()
        for item in result:
            age = max(0, ticks_diff(now, item["last_observed_timestamp_ms"]))
            item["observation_age_ms"] = age
            if age > config.TRACK_STALE_MAX_MS:
                item["fresh"] = False
                item["eligible_for_selection"] = False
                item["planning_ready"] = False
        return result

    def diagnostics(self):
        status = self.tracker.status()
        status.update({"raw_candidates": self.raw_candidate_count,
                       "filtered_candidates": self.filtered_candidate_count,
                       "partial_candidates": self.partial_candidate_count,
                       "partial_rescues": copy_value(self.partial_rescues),
                       "occluded_tracks": sum(1 for item in self._latest_detections
                                              if item["stable_state"] == "OCCLUDED"),
                       "bottom_edge_tracks": sum(1 for item in self._latest_detections
                                                 if item.get("roi_truncated_sides") == ("bottom",)
                                                 and item["fresh"]),
                       "budget_dropped": self.budget_dropped_count,
                       "text_overlay": self._text_backend if self._text_overlay_enabled else "disabled",
                       "statistics_calls": self.feature_extractor.statistics_calls,
                       "rejections": copy_value(self.candidate_judge.rejections),
                       "lab_l_shifts": copy_value(self.color_model.shifts),
                       "timings": copy_value(self._timings),
                       "detector_backend": self.backend,
                       "fast_mode": bool(getattr(config, "VISION_FAST_MODE", False)),
                       "npu_boxes": None if self.npu_boxes is None else len(self.npu_boxes),
                       "npu_relaxed": self.npu_relaxed_count,
                       "npu_relax_skipped": self.npu_relax_skipped_count,
                       "npu_lab_fallback": self.npu_lab_fallback_count,
                       "npu_error": self.npu_error})
        return status

    # ---------------- OSD，仅负责显示 ----------------
    def _draw_bitmap_text(self, x, y, size, text, color):
        if self._bitmap_glyphs is None:
            self._bitmap_glyphs = {}
            for char, rows in _ASCII_ROWS.items():
                runs = []
                for row, bits in enumerate(rows):
                    column = 0
                    while column < 5:
                        if not bits & (1 << (4 - column)):
                            column += 1
                            continue
                        start = column
                        while column < 5 and bits & (1 << (4 - column)):
                            column += 1
                        runs.append((start, row, column - start))
                self._bitmap_glyphs[char] = runs
            print("[VISION] 已启用固定ASCII点阵，不依赖系统字体")
        scale = 3 if size >= 24 else 2 if size >= 18 else 1
        for char in str(text).upper()[:64]:
            if x + 5 * scale > config.LCD_W:
                break
            glyph = self._bitmap_glyphs.get(char, self._bitmap_glyphs["?"])
            for gx, gy, width in glyph:
                self.osd.draw_rectangle(x + gx * scale, y + gy * scale,
                                        width * scale, scale,
                                        color=color, fill=True)
            x += 6 * scale

    def _draw_text(self, x, y, size, text, color):
        if not self._text_overlay_enabled:
            return
        if self._text_backend == "advanced":
            try:
                self.osd.draw_string_advanced(x, y, size, text, color=color)
                return
            except Exception as error:
                self._text_backend = "bitmap"
                self._text_overlay_error_reported = True
                print("[VISION] 高级字体不可用，尝试缓存ASCII：%s" % repr(error))
        try:
            self._draw_bitmap_text(x, y, size, text, color)
        except Exception as error:
            self._text_overlay_enabled = False
            self._text_overlay_error_reported = True
            print("[VISION] 文字叠加层已关闭：%s" % repr(error))

    def _display_detections(self, detections):
        """只处理叠画：同一实体的新鲜框优先，避免LOST旧框与新框重叠。"""
        ordered = sorted(detections, key=lambda item: (
            not item.get("fresh", False), item.get("missed_frames", 0), item.get("track_id", 0)))
        shown = []
        for item in ordered:
            if any(item.get("track_id") == old.get("track_id") or
                   self._same_physical_target(item, old) for old in shown):
                continue
            shown.append(item)
        return shown

    def draw(self, detections, fps_value=0.0):
        if not self.lcd_enabled:
            return None

        self.osd.clear()
        sx = config.LCD_W / float(config.PROC_W)
        sy = config.LCD_H / float(config.PROC_H)
        label_boxes = []
        detections = self._display_detections(detections)

        for detection in detections:
            color = config.COLOR_DRAW[detection["color"]]
            x = int(detection["x"] * sx)
            y = int(detection["y"] * sy)
            w = int(detection["w"] * sx)
            h = int(detection["h"] * sy)
            cx = int(detection["cx"] * sx)
            cy = int(detection["cy"] * sy)

            self.osd.draw_rectangle(x, y, w, h,
                                    color=color, thickness=3)
            self.osd.draw_cross(cx, cy, color=color,
                                size=8, thickness=2)
            ty = y - 22 if y >= 22 else y + h + 3
            tx = min(x, max(0, config.LCD_W - 190))
            label = detection["color"]
            if detection.get("center_is_estimated", False):
                label += " OCC/EST"

            # 相邻方块靠得很近时，把后一个标签上移一行，避免文字叠加。
            label_w = min(190, max(90, len(label) * 11))
            label_h = 20
            for old_box in label_boxes:
                separated = (tx + label_w <= old_box[0] or
                             old_box[0] + old_box[2] <= tx or
                             ty + label_h <= old_box[1] or
                             old_box[1] + old_box[3] <= ty)
                if not separated:
                    ty = max(0, ty - label_h - 2)
            label_boxes.append((tx, ty, label_w, label_h))

            self._draw_text(tx, ty, 18, label, color)

        status = "FPS %.1f" % fps_value
        if self.npu is not None:
            status += " NPU"
        self._draw_text(8, 8, 20, status, (255, 255, 255))
        return self.osd

    def show(self, osd_image):
        if self.lcd_enabled and osd_image is not None:
            # VIDEO1 + OSD3 has been verified with a live camera overlay.
            Display.show_image(osd_image,
                               x=0,
                               y=0,
                               layer=Display.LAYER_OSD3)

    def deinit(self):
        global _active_detector

        if self.npu is not None:
            try:
                self.npu.deinit()
            except Exception:
                pass
            self.npu = None
        self._npu_frame = None

        if self.sensor is not None:
            try:
                self.sensor.stop()
            except Exception:
                pass
            self.sensor = None

        if self._display_initialized:
            try:
                Display.deinit()
            except Exception:
                pass
            self._display_initialized = False

        if self._media_initialized:
            try:
                MediaManager.deinit()
            except Exception:
                pass
            self._media_initialized = False

        if _active_detector is self:
            _active_detector = None
        self._bitmap_glyphs = None
        gc.collect()


def get_detections():
    """模块级统一接口，供后续机械臂通信代码直接调用。"""
    if _active_detector is None:
        return []
    return _active_detector.get_detections()
