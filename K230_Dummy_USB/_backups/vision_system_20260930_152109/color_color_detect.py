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


_active_detector = None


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

        self._tracks = []
        self._next_track_id = 1
        self._latest_detections = []
        self._frame_index = 0
        self.raw_candidate_count = 0
        self.filtered_candidate_count = 0
        self.rect_candidate_count = 0
        # Some CanMV images have no FreeType font backend.  Text is an OSD
        # convenience and must not stop camera detection when unavailable.
        self._text_overlay_enabled = True
        self._text_overlay_error_reported = False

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
                         osd_num=1)

        # chn2：RGB565 仅用于识别。find_blobs/get_statistics 内部按 LAB 工作。
        self.sensor.set_framesize(width=config.PROC_W,
                                  height=config.PROC_H,
                                  chn=CAM_CHN_ID_2)
        self.sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_2)

        self._media_initialized = True
        # As above, retain the cleanup flag across a partial init failure.
        MediaManager.init()
        self.sensor.run()

        # K230 v1.8 明确支持该接口。白平衡/自动增益的旧接口在当前
        # 固件中不受支持，因此这里不调用。
        self.sensor.auto_exposure(config.AUTO_EXPOSURE)

        if self.lcd_enabled:
            self.osd = image.Image(config.LCD_W,
                                   config.LCD_H,
                                   image.ARGB8888)
            self.osd.clear()

    def snapshot(self, timeout=1500):
        """读取一帧并设置有限超时，避免相机异常时永久占住解释器。"""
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
        if config.ENABLE_MEDIAN_FILTER:
            img.median(config.MEDIAN_KERNEL, percentile=0.5)
        return img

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
        x = blob.x()
        y = blob.y()
        w = blob.w()
        h = blob.h()
        pixels = blob.pixels()
        bbox_area = w * h

        if w <= 0 or h <= 0:
            return None
        if pixels < config.MIN_AREA:
            return None
        if name == "SKIN" and pixels < config.SKIN_MIN_AREA:
            return None
        if (name == "SKIN" and
                self._skin_touches_roi_border(x, y, w, h)):
            return None
        if (name == "SKIN" and
                self._skin_inside_excluded_region(x, y, w, h)):
            return None
        if (name == "SKIN" and
                bbox_area > config.SKIN_MAX_BBOX_AREA):
            return None
        if bbox_area > config.MAX_AREA:
            return None

        aspect = w / float(h)
        if (aspect < config.MIN_ASPECT_RATIO or
                aspect > config.MAX_ASPECT_RATIO):
            return None

        fill_ratio = pixels / float(bbox_area)
        if fill_ratio < config.MIN_FILL_RATIO:
            return None
        if (name == "SKIN" and
                fill_ratio < config.SKIN_MIN_FILL_RATIO):
            return None

        sample_roi = self._center_roi(x, y, w, h)
        lab = self._mean_lab(img, sample_roi)
        distance = self._lab_distance(lab, config.COLOR_CENTERS[name])
        if distance > config.MAX_COLOR_DISTANCE:
            return None

        color_score = 1.0 - distance / config.MAX_COLOR_DISTANCE
        fill_den = config.IDEAL_FILL_RATIO - config.MIN_FILL_RATIO
        if fill_den <= 0:
            fill_score = 1.0
        else:
            fill_score = ((fill_ratio - config.MIN_FILL_RATIO) /
                          fill_den)
        fill_score = _clamp(fill_score, 0.0, 1.0)

        # 正方形得 1；透视造成的长宽差会平滑降分，而不是硬性要求 1:1。
        if aspect >= 1.0:
            shape_score = 1.0 / aspect
        else:
            shape_score = aspect

        confidence = (0.65 * color_score +
                      0.20 * fill_score +
                      0.15 * shape_score)
        if confidence < config.MIN_CONFIDENCE:
            return None

        return {
            "source": "lab_blob",
            "color": name,
            "x": x,
            "y": y,
            "cx": blob.cx(),
            "cy": blob.cy(),
            "w": w,
            "h": h,
            "width": w,
            "height": h,
            "pixels": pixels,
            "area": pixels,
            "bbox_area": bbox_area,
            "aspect_ratio": aspect,
            "fill_ratio": fill_ratio,
            "lab": lab,
            "color_distance": distance,
            "confidence": confidence,
        }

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

    def detect_color_blobs(self, img):
        candidates = []
        raw_count = 0
        self.rect_candidate_count = 0

        for name in config.COLOR_ORDER:
            threshold = config.COLOR_THRESHOLDS[name]
            merge_regions = config.MERGE
            detection_roi = config.DETECTION_ROI
            if name == "SKIN":
                merge_regions = config.SKIN_MERGE
                detection_roi = config.SKIN_DETECTION_ROI
            blobs = img.find_blobs(
                [threshold],
                roi=detection_roi,
                pixels_threshold=config.PIXELS_THRESHOLD,
                area_threshold=config.AREA_THRESHOLD,
                merge=merge_regions,
                margin=config.MARGIN,
            )
            raw_count += len(blobs)

            for blob in blobs:
                candidate = self._candidate_from_blob(img, name, blob)
                if candidate is not None:
                    candidates.append(candidate)

        # SKIN 的颜色 Blob 与矩形兜底同时参加空间冲突评分；若二者指向
        # 同一实体只保留置信度更高者，避免两条路径交替造成闪烁。
        if (config.ENABLE_SKIN_RECT_FALLBACK and
                self._frame_index % config.SKIN_RECT_EVERY_N_FRAMES == 0):
            rect_candidates = self._skin_rect_candidates(img)
            raw_count += self.rect_candidate_count
            for candidate in rect_candidates:
                candidates.append(candidate)

        self.raw_candidate_count = raw_count
        self.filtered_candidate_count = len(candidates)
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
        ordered.sort(key=lambda item: item["confidence"], reverse=True)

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

    # ---------------- 多帧稳定跟踪 ----------------
    def _track_distance_sq(self, track, detection):
        dx = track["cx"] - detection["cx"]
        dy = track["cy"] - detection["cy"]
        return dx * dx + dy * dy

    def _smooth_track(self, track, detection):
        alpha = config.TRACK_SMOOTHING
        old_alpha = 1.0 - alpha

        integer_keys = ("x", "y", "cx", "cy", "w", "h", "width",
                        "height", "pixels", "area", "bbox_area")
        float_keys = ("aspect_ratio", "fill_ratio", "color_distance",
                      "confidence")

        for key in integer_keys:
            track[key] = int(track[key] * old_alpha +
                             detection[key] * alpha + 0.5)
        for key in float_keys:
            track[key] = (track[key] * old_alpha +
                          detection[key] * alpha)

        track["source"] = detection["source"]

        old_lab = track["lab"]
        new_lab = detection["lab"]
        track["lab"] = (
            int(old_lab[0] * old_alpha + new_lab[0] * alpha + 0.5),
            int(old_lab[1] * old_alpha + new_lab[1] * alpha + 0.5),
            int(old_lab[2] * old_alpha + new_lab[2] * alpha + 0.5),
        )

    def _export_track(self, track):
        return {
            "track_id": track["track_id"],
            "source": track["source"],
            "color": track["color"],
            "x": track["x"],
            "y": track["y"],
            "cx": track["cx"],
            "cy": track["cy"],
            "w": track["w"],
            "h": track["h"],
            "width": track["width"],
            "height": track["height"],
            "pixels": track["pixels"],
            "area": track["area"],
            "bbox_area": track["bbox_area"],
            "fill_ratio": track["fill_ratio"],
            "lab": track["lab"],
            "confidence": track["confidence"],
            "missed_frames": track["misses"],
        }

    def update_tracking(self, detections):
        matched_track_indexes = []

        # 一帧内每个检测只匹配一个同色轨迹；允许同一种颜色存在多个目标。
        for detection in detections:
            best_index = -1
            best_distance_sq = None

            for index in range(len(self._tracks)):
                if index in matched_track_indexes:
                    continue
                track = self._tracks[index]
                if track["color"] != detection["color"]:
                    continue

                old_box_area = max(1, track["bbox_area"])
                new_box_area = max(1, detection["bbox_area"])
                size_ratio = (min(old_box_area, new_box_area) /
                              float(max(old_box_area, new_box_area)))
                if size_ratio < 0.35:
                    continue

                tolerance = max(config.POSITION_TOLERANCE,
                                max(detection["w"], detection["h"]) // 2)
                distance_sq = self._track_distance_sq(track, detection)
                if distance_sq > tolerance * tolerance:
                    continue

                if (best_distance_sq is None or
                        distance_sq < best_distance_sq):
                    best_index = index
                    best_distance_sq = distance_sq

            if best_index >= 0:
                track = self._tracks[best_index]
                self._smooth_track(track, detection)
                track["hits"] += 1
                track["misses"] = 0
                required_hits = config.STABLE_FRAME_COUNT
                if track["color"] == "SKIN":
                    required_hits = config.SKIN_STABLE_FRAME_COUNT
                if track["hits"] >= required_hits:
                    track["stable"] = True
                matched_track_indexes.append(best_index)
            else:
                track = _copy_detection(detection)
                track["track_id"] = self._next_track_id
                track["hits"] = 1
                track["misses"] = 0
                required_hits = config.STABLE_FRAME_COUNT
                if track["color"] == "SKIN":
                    required_hits = config.SKIN_STABLE_FRAME_COUNT
                track["stable"] = (required_hits <= 1)
                self._next_track_id += 1
                self._tracks.append(track)
                matched_track_indexes.append(len(self._tracks) - 1)

        # 已稳定目标允许短暂丢失；未稳定目标一旦断帧立即丢弃，保证“三帧连续”。
        survivors = []
        for index in range(len(self._tracks)):
            track = self._tracks[index]
            if index not in matched_track_indexes:
                track["misses"] += 1
                if track["stable"]:
                    track["confidence"] *= 0.85

            if track["stable"]:
                lost_tolerance = config.LOST_FRAME_TOLERANCE
                if track["color"] == "SKIN":
                    lost_tolerance = config.SKIN_LOST_FRAME_TOLERANCE
                if track["misses"] <= lost_tolerance:
                    survivors.append(track)
            elif track["misses"] <= config.UNCONFIRMED_LOST_TOLERANCE:
                survivors.append(track)

        self._tracks = survivors

        stable = []
        for track in self._tracks:
            if track["stable"]:
                stable.append(self._export_track(track))

        # 输出顺序固定，便于后续串口/机械臂端解析和调试对比。
        stable.sort(key=lambda item: (
            config.COLOR_ORDER.index(item["color"]), item["cx"], item["cy"]))
        self._latest_detections = stable
        return self.get_detections()

    def detect(self, img):
        """处理一帧并返回已通过多帧稳定确认的所有目标。"""
        self._frame_index += 1
        img = self.preprocess_image(img)
        candidates = self.detect_color_blobs(img)
        detections = self.resolve_color_conflicts(candidates)
        return self.update_tracking(detections)

    def get_detections(self):
        """返回稳定目标列表；调用方可安全修改返回值。"""
        return [_copy_detection(item) for item in self._latest_detections]

    # ---------------- OSD，仅负责显示 ----------------
    def _draw_text(self, x, y, size, text, color):
        if not self._text_overlay_enabled:
            return
        try:
            self.osd.draw_string_advanced(x, y, size, text, color=color)
        except Exception as error:
            self._text_overlay_enabled = False
            if not self._text_overlay_error_reported:
                self._text_overlay_error_reported = True
                print("[VISION] 文字叠加层已关闭：%s" % repr(error))

    def draw(self, detections, fps_value=0.0):
        if not self.lcd_enabled:
            return None

        self.osd.clear()
        sx = config.LCD_W / float(config.PROC_W)
        sy = config.LCD_H / float(config.PROC_H)
        label_boxes = []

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
            label = "%s (%d,%d)" % (
                detection["color"], detection["cx"], detection["cy"])

            # 相邻方块靠得很近时，把后一个标签上移一行，避免文字叠加。
            label_w = min(190, max(90, len(label) * 11))
            label_h = 38 if config.DEBUG else 20
            for old_box in label_boxes:
                separated = (tx + label_w <= old_box[0] or
                             old_box[0] + old_box[2] <= tx or
                             ty + label_h <= old_box[1] or
                             old_box[1] + old_box[3] <= ty)
                if not separated:
                    ty = max(0, ty - label_h - 2)
            label_boxes.append((tx, ty, label_w, label_h))

            self._draw_text(tx, ty, 18, label, color)

            if config.DEBUG:
                detail_y = ty + 19
                detail = "A:%d C:%.2f" % (
                    detection["area"], detection["confidence"])
                self._draw_text(tx, detail_y, 15, detail,
                                (255, 255, 255))

        status = "FPS:%.1f  targets:%d" % (fps_value, len(detections))
        self._draw_text(8, 8, 20, status, (255, 255, 255))
        return self.osd

    def show(self, osd_image):
        if self.lcd_enabled and osd_image is not None:
            Display.show_image(osd_image,
                               x=0,
                               y=0,
                               layer=Display.LAYER_OSD0)

    def deinit(self):
        global _active_detector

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
        gc.collect()


def get_detections():
    """模块级统一接口，供后续机械臂通信代码直接调用。"""
    if _active_detector is None:
        return []
    return _active_detector.get_detections()
