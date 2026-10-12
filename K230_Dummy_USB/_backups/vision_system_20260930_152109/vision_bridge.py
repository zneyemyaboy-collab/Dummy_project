"""Observe-only bridge between K230 detections and the Dummy monitor.

This module deliberately has no Fibre write calls.  It selects one stable
visual target and can attach an Eye-in-Hand board-plane coordinate supplied
by the read-only robot API.  Actuation remains a separate later stage.
"""

from status_logger import ticks_diff, ticks_ms


SUPPORTED_COLORS = ("RED", "BLUE", "SKIN", "YELLOW", "GREEN")
SUMMARY_INTERVAL_MS = 3000
TARGET_STALE_TIMEOUT_MS = 1000
GEOMETRY_INTERVAL_MS = 1500


def _copy_value(value):
    if isinstance(value, dict):
        result = {}
        for key in value:
            result[key] = _copy_value(value[key])
        return result
    if isinstance(value, list):
        return [_copy_value(item) for item in value]
    if isinstance(value, tuple):
        return tuple(_copy_value(item) for item in value)
    return value


def normalize_target_color(color):
    """Return an uppercase supported color, or None for any color."""
    if color is None:
        return None
    if not isinstance(color, str):
        raise ValueError("target color must be a string or None")
    normalized = color.strip().upper()
    if normalized not in SUPPORTED_COLORS:
        raise ValueError("目标颜色必须是 RED/BLUE/SKIN/YELLOW/GREEN")
    return normalized


def select_target(detections, target_color=None, center=(200, 120)):
    """Choose the stable target nearest the configured image center."""
    target_color = normalize_target_color(target_color)
    candidates = []
    for item in detections or ():
        # ColorDetector intentionally keeps a confirmed track for a few
        # missed frames to make the display stable.  That prediction is
        # useful for visualization, but it is not a fresh visual observation
        # and must never become a future grasp target.
        try:
            missed_frames = int(item.get("missed_frames", 0))
        except (TypeError, ValueError):
            missed_frames = 1
        if missed_frames > 0:
            continue
        if target_color is not None and item.get("color") != target_color:
            continue
        if "cx" not in item or "cy" not in item:
            continue
        dx = int(item["cx"]) - int(center[0])
        dy = int(item["cy"]) - int(center[1])
        distance_sq = dx * dx + dy * dy
        confidence = float(item.get("confidence", 0.0))
        area = int(item.get("area", 0))
        track_id = int(item.get("track_id", 0))
        candidates.append((distance_sq, -confidence, -area, track_id, item))

    if not candidates:
        return None
    candidates.sort(key=lambda entry: entry[:4])
    result = {}
    for key in candidates[0][4]:
        result[key] = candidates[0][4][key]
    return result


class VisionBridge:
    """Track the current visual target without commanding Dummy."""

    def __init__(self, controller, logger, target_color=None,
                 image_center=(200, 120), clock=None,
                 summary_interval_ms=SUMMARY_INTERVAL_MS,
                 target_stale_timeout_ms=TARGET_STALE_TIMEOUT_MS,
                 geometry=None, joint_provider=None,
                 geometry_interval_ms=GEOMETRY_INTERVAL_MS):
        self.controller = controller
        self.logger = logger
        self.target_color = normalize_target_color(target_color)
        self.image_center = image_center
        self.clock = clock or ticks_ms
        self.summary_interval_ms = summary_interval_ms
        self.target_stale_timeout_ms = target_stale_timeout_ms
        if geometry is not None and joint_provider is None:
            raise ValueError("启用视觉坐标时必须提供只读关节角读取器")
        if (not isinstance(geometry_interval_ms, int) or
                geometry_interval_ms < 100 or
                geometry_interval_ms > 10000):
            raise ValueError("geometry_interval_ms 必须是 100～10000 的整数")
        self.geometry = geometry
        self.joint_provider = joint_provider
        self.geometry_interval_ms = geometry_interval_ms
        self.latest_detections = []
        self.latest_target = None
        self._stopped = False
        self.frames = 0
        self._last_target_key = None
        self._last_summary_ms = None
        self._last_update_ms = None
        self._last_geometry_ms = None
        self._last_geometry_key = None
        self._latest_geometry = None

    def _dummy_state(self):
        if self.controller is None:
            return "UNAVAILABLE"
        return getattr(self.controller, "state", "UNKNOWN")

    @staticmethod
    def _target_key(target):
        if target is None:
            return None
        return (target.get("color"), target.get("track_id"))

    def _attach_geometry(self, target, now):
        if target is None or self.geometry is None:
            self._last_geometry_key = None
            self._latest_geometry = None
            return target
        target_key = self._target_key(target)
        refresh = (
            target_key != self._last_geometry_key or
            self._last_geometry_ms is None or
            ticks_diff(now, self._last_geometry_ms) >=
            self.geometry_interval_ms
        )
        if refresh:
            self._last_geometry_ms = now
            self._last_geometry_key = target_key
            try:
                joints = self.joint_provider()
                result = self.geometry.locate_pixel(
                    (target["cx"], target["cy"]), joints)
                self._latest_geometry = result
                board = result["board_surface_mm"]
                self.logger.info(
                    "TARGET",
                    "只读坐标 Board=(%.1f,%.1f,%.1f)mm 区域=%s 动作=关闭" %
                    (board[0], board[1], board[2],
                     "已验证" if result["inside_validated_region"]
                     else "未验证"),
                )
            except Exception as error:
                self._latest_geometry = None
                self.logger.warn(
                    "TARGET", "只读坐标暂不可用：%s" % str(error))
        if (self._latest_geometry is not None and
                self._last_geometry_key == target_key):
            target["geometry"] = _copy_value(self._latest_geometry)
        return target

    def update(self, detections, fps_value=0.0):
        """Accept one stable-detection frame and return the selected target."""
        self.frames += 1
        self._stopped = False
        self.latest_detections = []
        for item in detections or ():
            copied = {}
            for key in item:
                copied[key] = item[key]
            self.latest_detections.append(copied)

        target = select_target(
            self.latest_detections,
            self.target_color,
            self.image_center,
        )
        now = self.clock()
        target_key = self._target_key(target)
        if target_key != self._last_target_key:
            if target is None:
                if self._last_target_key is not None:
                    self.logger.warn("TARGET", "目标丢失")
            else:
                self.logger.info(
                    "TARGET",
                    "已锁定目标 颜色=%s 编号=%s 像素=(%d,%d) 面积=%d 置信度=%.2f" %
                    (target.get("color"), str(target.get("track_id")),
                     int(target["cx"]), int(target["cy"]),
                     int(target.get("area", 0)),
                     float(target.get("confidence", 0.0))),
                )
            self._last_target_key = target_key
        target = self._attach_geometry(target, now)
        self.latest_target = target

        self._last_update_ms = now
        if (self._last_summary_ms is None or
                ticks_diff(now, self._last_summary_ms) >=
                self.summary_interval_ms):
            self._last_summary_ms = now
            selected = "none"
            if target is not None:
                selected = "%s#%s@%d,%d" % (
                    target.get("color"), str(target.get("track_id")),
                    int(target["cx"]), int(target["cy"]))
            self.logger.info(
                "VISION",
                "帧率=%.1f 稳定目标=%d 选中=%s Dummy=%s "
                "执行动作=关闭(actuation=disabled)" %
                (float(fps_value), len(self.latest_detections), selected,
                 self._dummy_state()),
            )
        return target

    def status(self):
        """Return a compact snapshot suitable for later calibration code."""
        now = self.clock()
        fresh = (not self._stopped and self._last_update_ms is not None and
                 ticks_diff(now, self._last_update_ms) <=
                 self.target_stale_timeout_ms)
        target = None
        if self.latest_target is not None and fresh:
            target = _copy_value(self.latest_target)
        return {
            "frames": self.frames,
            "target_color": self.target_color,
            "detections": (len(self.latest_detections)
                           if fresh else 0),
            "target": target,
            "target_fresh": fresh,
            "dummy_state": self._dummy_state(),
            "actuation_enabled": False,
        }

    def stopped(self):
        self.latest_detections = []
        self.latest_target = None
        self._last_target_key = None
        self._last_update_ms = None
        self._last_geometry_ms = None
        self._last_geometry_key = None
        self._latest_geometry = None
        self._stopped = True
        self.logger.info(
            "VISION", "视觉已停止 帧数=%d 执行动作=关闭(actuation=disabled)" %
            self.frames)
