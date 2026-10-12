"""独立的 K230 Camera -> AprilTag -> Cube 6D 位姿与 LCD 调试程序。

T_a_b 表示 b 相对于 a 的位姿，p_a = T_a_b * p_b。所有长度 mm、
内部角度 rad；相机使用 OpenCV +X右/+Y下/+Z前，Marker +Y上/+Z朝
方块外，Cube 坐标在中心。识别通道固定 400x240、旋转180度。

本文件只导入相机/图像和纯数学模块；没有机器人、夹爪命令。
须先停止现有视觉服务，再显式调用 main()，它不接入开机入口。
"""

import gc
import math
import os
import time

import image
import config as camera_config
import cube_pose_config as pose_config
from color_detect import ColorDetector
from marker_pose import (PoseFilter, build_T_marker_cube,
                         estimate_marker_pose, marker_pose_to_cube_pose,
                         project_points, refine_corners_by_edges,
                         rotation_matrix_to_rpy)


_latest_pose = None


def _ticks_ms():
    return time.ticks_ms() if hasattr(time, "ticks_ms") else int(time.time() * 1000)


def _ticks_diff(new, old):
    return time.ticks_diff(new, old) if hasattr(time, "ticks_diff") else new - old


def _attr(obj, name):
    value = getattr(obj, name)
    return value() if callable(value) else value


def _validated_order():
    order = pose_config.CORNER_ORDER
    if order is None:
        return None
    if len(order) != 4 or sorted(order) != [0, 1, 2, 3]:
        raise ValueError("CORNER_ORDER must be a permutation of 0,1,2,3")
    return order


def init_camera():
    """复用现有相机配置；不改 400x240 像素坐标、翻转或内参。"""
    if (camera_config.PROC_W, camera_config.PROC_H,
            camera_config.ROTATE_180) != (400, 240, True):
        raise RuntimeError("当前内参只适用于 400x240 且旋转180度")
    if not camera_config.LCD_ENABLED:
        raise RuntimeError("6D 调试程序要求 LCD_ENABLED=True")
    detector = ColorDetector()
    detector.warmup(pose_config.WARMUP_FRAMES)
    return detector


def init_display(detector):
    """ColorDetector 已建立 chn0 视频直通和 800x480 ARGB OSD。"""
    if detector.osd is None:
        raise RuntimeError("LCD OSD 没有初始化")
    return detector.osd


def detect_marker(frame, roi=None):
    """只接受指定 family/id；不把标定板 36h11 当成方块。

    返回 (唯一匹配的 tag 或 None, 匹配数)。多个同 ID 说明标记复制/误检，
    无法确定唯一方块，按未检测处理。
    """
    family = getattr(image, pose_config.TAG_FAMILY)
    tags = (frame.find_apriltags(families=family) if roi is None else
            frame.find_apriltags(roi=roi, families=family))
    matches = []
    for tag in tags:
        if _attr(tag, "id") == pose_config.TAG_ID and _attr(tag, "family") == family:
            matches.append(tag)
    return (matches[0] if len(matches) == 1 else None), len(matches)


def _corners_match(first, second, tolerance_px):
    """同一 tag 两次检测的四角（顺序相同）是否一致。"""
    for a, b in zip(first, second):
        if abs(a[0] - b[0]) > tolerance_px or abs(a[1] - b[1]) > tolerance_px:
            return False
    return len(first) == len(second) == 4


class MarkerDetector:
    """上一帧附近 ROI 检测 + 全图兜底；检测约占运动帧耗时的一半。

    三层保护：
    1. 首次 ROI 命中时同帧再做全图检测，四角坐标差超过容差（例如固件把
       ROI 内角点按 ROI 原点返回）即永久关闭 ROI，退回全图；
    2. 每 ROI_FULL_EVERY_N 帧做一次全图，保留“同 ID 多个即拒绝”的检查；
    3. ROI 内未找到唯一匹配时，同帧立即全图重找，不因 ROI 漏检而丢码。
    """

    def __init__(self, image_size, enabled=True, margin_min_px=24,
                 margin_scale=1.0, full_every_n=15, verify_tol_px=1.0):
        self.width, self.height = image_size
        self.enabled = enabled
        self.margin_min_px = margin_min_px
        self.margin_scale = margin_scale
        self.full_every_n = max(1, int(full_every_n))
        self.verify_tol_px = verify_tol_px
        self.roi = None
        self.verified = False
        self.since_full = 0
        self.mode = "FULL"

    def _roi_from(self, corners):
        xs = [p[0] for p in corners]
        ys = [p[1] for p in corners]
        side = max(max(xs) - min(xs), max(ys) - min(ys))
        margin = max(self.margin_min_px, self.margin_scale * side)
        x0 = max(0, int(min(xs) - margin))
        y0 = max(0, int(min(ys) - margin))
        x1 = min(self.width, int(max(xs) + margin) + 1)
        y1 = min(self.height, int(max(ys) + margin) + 1)
        if x1 - x0 < 16 or y1 - y0 < 16:
            return None
        return (x0, y0, x1 - x0, y1 - y0)

    def _full(self, frame):
        self.since_full = 0
        tag, _count = detect_marker(frame)
        return tag

    def detect(self, frame):
        tag = None
        if (not self.enabled or self.roi is None or
                self.since_full + 1 >= self.full_every_n):
            self.mode = "FULL"
            tag = self._full(frame)
        else:
            self.since_full += 1
            tag, _count = detect_marker(frame, self.roi)
            if tag is None:
                self.mode = "MISS"
                tag = self._full(frame)
            elif not self.verified:
                full = self._full(frame)
                if full is not None and _corners_match(
                        tuple(_attr(tag, "corners")),
                        tuple(_attr(full, "corners")), self.verify_tol_px):
                    self.verified = True
                    self.mode = "ROI"
                    print("POSE_ROI,verified,roi=%s" % (self.roi,))
                else:
                    self.enabled = False
                    self.mode = "FULL"
                    print("POSE_ROI,disabled,roi=%s,roi_corners=%s,full_corners=%s" %
                          (self.roi, tuple(_attr(tag, "corners")),
                           None if full is None else tuple(_attr(full, "corners"))))
                    tag = full
            else:
                self.mode = "ROI"
        self.roi = (self._roi_from(tuple(_attr(tag, "corners")))
                    if tag is not None and self.enabled else None)
        return tag


def _refine_corners(frame, corners):
    """黑框边线拟合亚像素角点；失败返回 None，调用方必须拒绝本帧。

    不用 cv2.cornerSubPix：同帧实测它使双解比由 1.58 降到 1.16。
    不退回整数角点：离线合成真值中整数角点约 24% 帧会以 ratio>=1.5
    误选平面 PnP 的另一分支。
    """

    def read_gray(x, y):
        pixel = frame.get_pixel(x, y)
        if isinstance(pixel, int):
            return pixel
        return (pixel[0] * 77 + pixel[1] * 150 + pixel[2] * 29) >> 8

    return refine_corners_by_edges(
        corners, read_gray, (camera_config.PROC_W, camera_config.PROC_H))


class _RefineFailed(Exception):
    pass


def _solve_cached(frame, ordered, pose_cache):
    """返回 ((PnP 所用角点, PnP 结果) 或 None, refine_ms, pnp_ms)。

    以整数角点为键：静止时整数角点不变，精化与 PnP 都可复用（实测静止帧
    PnP 由约 50 ms 降到 0～1 ms）。精化失败不缓存，下一帧噪声不同可能成功。
    """
    entry = pose_cache.get(ordered)
    if entry is not None:
        return entry, 0, 0
    refine_ms = 0
    corners = ordered
    if pose_config.CORNER_REFINE:
        start = _ticks_ms()
        corners = _refine_corners(frame, ordered)
        refine_ms = _ticks_diff(_ticks_ms(), start)
        if corners is None:
            return None, refine_ms, 0
    start = _ticks_ms()
    entry = (corners, estimate_marker_pose(
        corners, pose_config.MARKER_SIZE_MM,
        max_iterations=pose_config.MAX_PNP_ITERATIONS))
    pnp_ms = _ticks_diff(_ticks_ms(), start)
    if len(pose_cache) >= 8:
        pose_cache.clear()
    pose_cache[ordered] = entry
    return entry, refine_ms, pnp_ms


def _osd_point(pixel):
    """识别通道 400x240 -> OSD 800x480；缩放只在此处定义。"""
    return (int(round(pixel[0] * camera_config.LCD_W /
                      float(camera_config.PROC_W))),
            int(round(pixel[1] * camera_config.LCD_H /
                      float(camera_config.PROC_H))))


def _draw_segment(osd, first, second, color, thickness=2):
    if first is not None and second is not None:
        a, b = _osd_point(first), _osd_point(second)
        osd.draw_line(a[0], a[1], b[0], b[1], color=color,
                      thickness=thickness)


def _cube_vertices(cube_size_mm):
    half = cube_size_mm / 2.0
    return tuple((x * half, y * half, z * half)
                 for z in (-1, 1) for y in (-1, 1) for x in (-1, 1))


class CubePoseResult:
    """供下游只读；只有 state=FOUND 且 valid=True 才能使用 T。"""

    def __init__(self):
        self.valid = False
        self.state = "LOST"
        self.frame_id = 0
        self.ticks_ms = 0
        self.tag_id = -1
        self.raw_pose = None
        self.filtered_pose = None
        self.T_camera_marker = None
        self.T_camera_cube_raw = None
        self.T_camera_cube = None
        self.reproj_err_px = None
        self.reproj_err_max_px = None
        self.ambiguity_ratio = None
        self.reason = None


def get_latest_pose():
    """返回最新结构；调用方必须先检查 valid，不得使用 HOLD 旧姿态。"""
    return _latest_pose


def filter_pose(tracker, raw_pose, trustworthy=True):
    # 平面双解接近时不更新旋转。整个测量按无效处理更保守，避免把错误
    # 朝向交给未来抓取模块；若已有历史则进入 HOLD，但接口 valid=False。
    return tracker.update(raw_pose if trustworthy else None)


def _save_corner_frame(frame, frame_id, raw_corners, prefix="cube_tag_corner",
                       tag="CORNER_FRAME"):
    """保存与打印的 CanMV 角点同一帧，供 PC OpenCV 核对角点/排查丢码。"""
    folder = "/sdcard/calibration_frames"
    try:
        os.stat(folder)
    except OSError:
        os.mkdir(folder)
    path = "%s/%s_%04d.jpg" % (folder, prefix, frame_id)
    try:
        frame.save(path, quality=95)
    except TypeError:
        frame.save(path)
    print("%s,path=%s,raw=%s" % (tag, path, repr(raw_corners)))


def _set_result(result, tracker, frame_id, ticks_ms, tag_id=-1,
                raw_marker=None, raw_cube=None, err=None, err_max=None,
                ambiguity=None, reason=None):
    result.frame_id = frame_id
    result.ticks_ms = ticks_ms
    result.tag_id = tag_id
    result.state = tracker.state
    result.valid = tracker.valid
    result.raw_pose = raw_cube
    result.filtered_pose = tracker.T_camera_cube
    result.T_camera_marker = raw_marker
    result.T_camera_cube_raw = raw_cube
    result.T_camera_cube = tracker.T_camera_cube
    result.reproj_err_px = err
    result.reproj_err_max_px = err_max
    result.ambiguity_ratio = ambiguity
    result.reason = reason


def _corner_text(corners):
    if corners is None:
        return "None"
    return "(" + ",".join("(%.2f,%.2f)" % (u, v) for u, v in corners) + ")"


def _text(detector, x, y, size, text, color=(255, 255, 255)):
    detector._draw_text(x, y, size, text, color)


def _number(value, digits=1):
    if value is None:
        return "---"
    return ("%+.2f" % value) if digits == 2 else ("%+.1f" % value)


def _draw_geometry(osd, corners, T_camera_cube):
    if corners is not None:
        colors = ((255, 130, 0), (255, 220, 0),
                  (0, 255, 255), (220, 0, 255))
        for i in range(4):
            _draw_segment(osd, corners[i], corners[(i + 1) % 4],
                          (255, 255, 0), 2)
            x, y = _osd_point(corners[i])
            osd.draw_cross(x, y, color=colors[i], size=5, thickness=2)
        center = (sum(p[0] for p in corners) / 4.0,
                  sum(p[1] for p in corners) / 4.0)
        x, y = _osd_point(center)
        osd.draw_cross(x, y, color=(255, 255, 255), size=8, thickness=2)
    if T_camera_cube is None:
        return
    size = pose_config.CUBE_SIZE_MM
    vertices = project_points(T_camera_cube, _cube_vertices(size))
    for a, b in ((0, 1), (1, 3), (3, 2), (2, 0),
                 (4, 5), (5, 7), (7, 6), (6, 4),
                 (0, 4), (1, 5), (2, 6), (3, 7)):
        _draw_segment(osd, vertices[a], vertices[b], (255, 255, 255), 1)
    axes = project_points(T_camera_cube,
                          ((0, 0, 0), (size, 0, 0),
                           (0, size, 0), (0, 0, size)))
    for index, color in ((1, (255, 0, 0)), (2, (0, 255, 0)),
                         (3, (0, 100, 255))):
        _draw_segment(osd, axes[0], axes[index], color, 3)


def draw_pose_overlay(detector, result, raw_corners, ordered_corners,
                      fps, detect_ms, refine_ms, pnp_ms, draw_ms):
    osd = detector.osd
    osd.clear()
    # 固定左栏，原始视频始终由 chn0 硬件直通，不拷贝到 OSD。
    osd.draw_rectangle(0, 0, 236, 480, color=(15, 15, 15), fill=True)
    status_color = ((0, 180, 0) if result.valid else
                    (230, 170, 0) if result.state == "HOLD" else
                    (200, 0, 0))
    osd.draw_rectangle(8, 37, 215, 36, color=status_color, fill=True)
    _text(detector, 10, 8, 20, "6D POSE 16H5 #%d%s" % (
        pose_config.TAG_ID, " SUB" if pose_config.CORNER_REFINE else ""))
    _text(detector, 14, 43, 23,
          result.state + (" AMBIG" if result.reason == "AMBIG" else ""))
    _text(detector, 10, 81, 16, "FPS %.1f D%d S%d P%d R%d" %
          (fps, detect_ms, refine_ms, pnp_ms, draw_ms))
    _text(detector, 10, 111, 16, "CUBE IN CAM MM")
    shown = (result.raw_pose if pose_config.SHOW_RAW_POSE
             else result.T_camera_cube)
    if result.state == "LOST":
        shown = None
    xyz = [shown[i][3] for i in range(3)] if shown is not None else [None] * 3
    for i, label in enumerate(("X", "Y", "Z")):
        _text(detector, 12, 139 + i * 31, 21,
              "%s %s" % (label, _number(xyz[i])))
    _text(detector, 10, 242, 16, "RPY CUBE IN CAM ZYX DEG")
    if shown is not None:
        angles, gimbal = rotation_matrix_to_rpy([row[:3] for row in shown[:3]])
        rpy = [math.degrees(value) for value in angles]
    else:
        rpy, gimbal = [None] * 3, False
    for i, label in enumerate(("R", "P", "Y")):
        _text(detector, 12, 268 + i * 31, 21,
              "%s %s" % (label, _number(rpy[i])))
    if gimbal:
        _text(detector, 10, 365, 16, "GIMBAL", (255, 0, 0))
    _text(detector, 10, 381, 16,
          "ERR %s MAX %s" % (_number(result.reproj_err_px, 2),
                              _number(result.reproj_err_max_px, 2)))
    _text(detector, 10, 405, 16,
          "AMB %s" % (_number(result.ambiguity_ratio, 2)))
    if result.reason:
        _text(detector, 10, 430, 16, result.reason[:22])
    # 角点未校准时只标原始 C0..C3，绝不谎称 P0..P3 已确定。
    corners = ordered_corners if ordered_corners is not None else raw_corners
    _draw_geometry(osd, corners, shown if result.valid else None)
    if corners is not None:
        for index, point in enumerate(corners):
            x, y = _osd_point(point)
            _text(detector, min(755, x + 5), max(0, y - 12), 14,
                  ("P" if ordered_corners is not None else "C") + str(index))
    detector.show(osd)


def _log_pose(result):
    T = ((result.raw_pose if pose_config.SHOW_RAW_POSE
          else result.T_camera_cube) if result.state != "LOST" else None)
    if T is None:
        values = ("",) * 6
    else:
        rpy, _ = rotation_matrix_to_rpy([row[:3] for row in T[:3]])
        values = tuple("%.4f" % T[i][3] for i in range(3)) + tuple(
            "%.4f" % math.degrees(angle) for angle in rpy)
    fields = (result.frame_id, result.ticks_ms, result.state,
              result.tag_id) + values + (
              "%.4f" % result.reproj_err_px if result.reproj_err_px is not None else "",
              "%.4f" % result.ambiguity_ratio if result.ambiguity_ratio is not None else "",
              "raw" if pose_config.SHOW_RAW_POSE else "filt")
    print("POSE," + ",".join(str(value) for value in fields))


def main(stop_requested=None):
    """显式启动且只读；异常或 Ctrl+C 时释放 Sensor/Display/Media。"""
    global _latest_pose
    detector = None
    result = CubePoseResult()
    _latest_pose = result
    tracker = PoseFilter(pose_config.POSE_ALPHA, pose_config.MAX_LOST_FRAMES,
                         pose_config.JUMP_RESET_MM, pose_config.JUMP_RESET_DEG)
    frame_id = 0
    last_frame_ms = None
    last_draw_ms = 0
    corner_frame_saved = False
    first_frame_saved = False
    pose_cache = {}
    marker_detector = MarkerDetector(
        (camera_config.PROC_W, camera_config.PROC_H),
        pose_config.DETECT_ROI, pose_config.ROI_MARGIN_MIN_PX,
        pose_config.ROI_MARGIN_SCALE, pose_config.ROI_FULL_EVERY_N,
        pose_config.ROI_VERIFY_TOL_PX)
    try:
        os.exitpoint(os.EXITPOINT_ENABLE)
        detector = init_camera()
        init_display(detector)
        order = _validated_order()
        if pose_config.MARKER_SIZE_MM is None:
            print("POSE_SETUP,MEASURE_BLACK_BORDER_MM")
        if order is None:
            print("POSE_SETUP,CORNER_ORDER_NOT_VERIFIED")
        while True:
            if stop_requested is not None and stop_requested():
                break
            os.exitpoint()
            frame_start = _ticks_ms()
            frame = detector.snapshot()
            frame_id += 1
            fps = (1000.0 / max(1, _ticks_diff(frame_start, last_frame_ms))
                   if last_frame_ms is not None else 0.0)
            last_frame_ms = frame_start
            start = _ticks_ms()
            tag = marker_detector.detect(frame)
            detect_ms = _ticks_diff(_ticks_ms(), start)
            raw_corners = tuple(_attr(tag, "corners")) if tag is not None else None
            if (raw_corners is not None and order is None and
                    pose_config.CAPTURE_ORDER_FRAME_ONCE and
                    not corner_frame_saved):
                try:
                    _save_corner_frame(frame, frame_id, raw_corners)
                    corner_frame_saved = True
                except Exception as error:
                    print("CORNER_FRAME,error=%s" % repr(error))
            if pose_config.SAVE_FIRST_FRAME and not first_frame_saved:
                # 不论是否检测到码都存一帧，用于解释 TAG LOST 等现象。
                first_frame_saved = True
                try:
                    _save_corner_frame(frame, frame_id, raw_corners,
                                       "cube_pose_frame", "POSE_FRAME")
                except Exception as error:
                    print("POSE_FRAME,error=%s" % repr(error))
            ordered = (tuple(raw_corners[index] for index in order)
                       if raw_corners is not None and order is not None else None)
            # used_corners 是实际进入 PnP 的 P0..P3（精化后为浮点）。
            used_corners = ordered
            pnp_ms = refine_ms = 0
            reason = None
            raw_marker = None
            raw_cube = None
            err = err_max = ambiguity = None
            if tag is None:
                reason = "TAG LOST"
            elif pose_config.MARKER_SIZE_MM is None:
                reason = "SET BLACK SIZE MM"
            elif order is None:
                reason = "SET CORNER ORDER"
            else:
                try:
                    entry, refine_ms, pnp_ms = _solve_cached(
                        frame, ordered, pose_cache)
                    if refine_ms or pnp_ms or entry is None:
                        # 缓存未命中才真正精化/PnP；采样日志多为命中，需单独记录。
                        print("POSE_SOLVE,%d,ref=%d,pnp=%d,ok=%d" %
                              (frame_id, refine_ms, pnp_ms, entry is not None))
                    if entry is None:
                        raise _RefineFailed()
                    used_corners, pose = entry
                    raw_marker = pose["T_camera_marker"]
                    T_marker_cube = build_T_marker_cube(
                        pose_config.CUBE_SIZE_MM, pose_config.MARKER_FACE,
                        pose_config.MARKER_INPLANE_ROT_DEG,
                        pose_config.MARKER_OFFSET_MM)
                    raw_cube = marker_pose_to_cube_pose(raw_marker, T_marker_cube)
                    err = pose["reproj_err_px"]
                    err_max = pose["reproj_err_max_px"]
                    ambiguity = pose["ambiguity_ratio"]
                    if err >= pose_config.MAX_REPROJ_ERR_PX:
                        reason = "HIGH REPROJ"
                    elif ambiguity < pose_config.AMBIGUITY_RATIO_MIN:
                        reason = "AMBIG"
                except _RefineFailed:
                    reason = "REFINE FAIL"
                except Exception as error:
                    reason = "PNP %s" % type(error).__name__
            filter_pose(tracker, raw_cube,
                        trustworthy=(raw_cube is not None and reason is None))
            _set_result(result, tracker, frame_id, frame_start,
                        tag_id=pose_config.TAG_ID if tag is not None else -1,
                        raw_marker=raw_marker, raw_cube=raw_cube,
                        err=err, err_max=err_max, ambiguity=ambiguity,
                        reason=reason)
            draw_start = _ticks_ms()
            draw_pose_overlay(detector, result, raw_corners, used_corners,
                              fps, detect_ms, refine_ms, pnp_ms, last_draw_ms)
            draw_ms = _ticks_diff(_ticks_ms(), draw_start)
            last_draw_ms = draw_ms
            if frame_id % max(1, pose_config.LOG_EVERY_N) == 0:
                _log_pose(result)
                if reason is not None:
                    print("POSE_REJECT,%d,%s,corners=%s,used=%s,err=%s,amb=%s" %
                          (frame_id, reason, repr(ordered),
                           _corner_text(used_corners),
                           "%.3f" % err if err is not None else "---",
                           "%.3f" % ambiguity if ambiguity is not None else "---"))
                print("POSE_TIMING,%d,det=%d,ref=%d,pnp=%d,draw=%d,mode=%s" %
                      (frame_id, detect_ms, refine_ms, pnp_ms, draw_ms,
                       marker_detector.mode))
            if (pose_config.TCAM_EVERY_N > 0 and result.valid and
                    frame_id % pose_config.TCAM_EVERY_N == 0):
                print("TCAM," + ",".join("%.6f" % value
                                         for row in result.T_camera_cube
                                         for value in row))
            frame = None
            if frame_id % max(1, pose_config.GC_EVERY_N) == 0:
                gc.collect()
    except KeyboardInterrupt:
        print("POSE_STOP,keyboard")
    except BaseException as error:
        print("POSE_ERROR,%s:%s" % (type(error).__name__, str(error)))
        raise
    finally:
        result.valid = False
        result.state = "LOST"
        result.T_camera_cube = None
        if detector is not None:
            detector.deinit()
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
        gc.collect()
        print("POSE_STOP,resources_released")


if __name__ == "__main__":
    main()
