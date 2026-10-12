"""Observe-only bridge between K230 detections and the Dummy monitor.

This module deliberately has no Fibre write calls.  It selects one stable
visual target and can attach an Eye-in-Hand board-plane coordinate supplied
by the read-only robot API.  Actuation remains a separate later stage.
"""

import math
from status_logger import ticks_diff, ticks_ms


SUPPORTED_COLORS = ("RED", "BLUE", "SKIN", "YELLOW", "GREEN")
SUMMARY_INTERVAL_MS = 3000
TARGET_STALE_TIMEOUT_MS = 1000
GEOMETRY_INTERVAL_MS = 180


def _finite(value):
    return not (math.isnan(value) or math.isinf(value))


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


def select_target(detections, target_color=None, center=(200, 120), preferred_key=None,
                  _observation_only=False):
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
        if item.get("schema_version", 1) >= 2:
            states = ("TRACK", "OCCLUDED", "RECOVER") if _observation_only else ("TRACK",)
            if (item.get("stable_state") not in states or
                    not item.get("fresh") or not item.get("quality_verified") or
                    (not _observation_only and (not item.get("eligible_for_selection") or
                                               item.get("is_partial", False)))):
                continue
        if target_color is not None and item.get("color") != target_color:
            continue
        if "cx" not in item or "cy" not in item:
            continue
        try:
            cx, cy = float(item["cx"]), float(item["cy"])
            confidence = float(item.get("confidence", 0.0))
            area = int(item.get("area", 0))
            track_id = int(item.get("track_id", 0))
            if not all(_finite(value) for value in (cx, cy, confidence)):
                continue
        except (ValueError, TypeError, OverflowError):
            continue
        dx = cx - int(center[0])
        dy = cy - int(center[1])
        distance_sq = dx * dx + dy * dy
        preference = 0 if preferred_key == (item.get("color"), track_id) else 1
        candidates.append((preference, distance_sq, -confidence, -area, track_id, item))

    if not candidates:
        return None
    candidates.sort(key=lambda entry: entry[:5])
    result = _copy_value(candidates[0][5])
    if _observation_only:
        result.update(planning_ready=False, grasp_ready=False, actuation_enabled=False,
                      geometry=None, base_coordinates_mm=None)
    return result


class VisionBridge:
    """Track the current visual target without commanding Dummy."""

    def __init__(self, controller, logger, target_color=None,
                 image_center=(200, 120), clock=None,
                 summary_interval_ms=SUMMARY_INTERVAL_MS,
                 target_stale_timeout_ms=TARGET_STALE_TIMEOUT_MS,
                 geometry=None, joint_provider=None,
                 geometry_interval_ms=GEOMETRY_INTERVAL_MS,
                 max_joint_age_ms=250, arm_static_tolerance_deg=0.15,
                 min_static_samples=3):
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
        self.max_joint_age_ms = max_joint_age_ms
        self.arm_static_tolerance_deg = arm_static_tolerance_deg
        self.min_static_samples = min_static_samples
        self._joints = None
        self._static_samples = 0
        self._joint_read_duration_ms = 0
        self._last_coordinate_log_ms = None
        self.latest_diagnostics = {}
        self.latest_detections = []
        self.latest_target = None
        self.latest_observation_target = None
        self._last_observation_key = None
        self._last_observation_state = None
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

    def set_target_color(self, color):
        """仅改变视觉任务过滤器；不控制机械臂或夹爪。"""
        self.target_color = normalize_target_color(color)
        self.latest_target = None
        self.latest_observation_target = None
        self._last_observation_key = None
        self._last_observation_state = None
        self._last_target_key = None
        self._latest_geometry = None
        self._joints = None
        self._static_samples = 0

    def _attach_geometry(self, target, now):
        if target is None or self.geometry is None:
            self._latest_geometry = None
            return target
        # 仅缓存只读姿态，不缓存像素投影：每一帧当前像素都重新计算坐标。
        refresh = (self._last_geometry_ms is None or
                   ticks_diff(now, self._last_geometry_ms) >= self.geometry_interval_ms)
        if refresh:
            try:
                started = self.clock()
                joints = tuple(float(value) for value in self.joint_provider())
                if len(joints) != 6 or any(not _finite(value) for value in joints):
                    raise ValueError("关节反馈必须是六个有限数值")
                sampled = self.clock()
                same = (self._joints is not None and
                        max(abs(joints[k] - self._joints[k]) for k in range(6))
                        <= self.arm_static_tolerance_deg)
                self._static_samples = self._static_samples + 1 if same else 0
                self._joints = joints
                self._last_geometry_ms = sampled
                self._joint_read_duration_ms = ticks_diff(sampled, started)
            except Exception as error:
                self._joints = None
                self._static_samples = 0
                self._last_geometry_ms = self.clock()
                self.logger.warn("TARGET", "只读坐标暂不可用：%s" % str(error))
        if self._joints is None:
            target["planning_ready"] = False
            return target
        try:
            sampled_now = self.clock()
            frame_stamp = target.get("last_observed_timestamp_ms", now)
            age = max(0, ticks_diff(sampled_now, self._last_geometry_ms))
            skew = abs(ticks_diff(frame_stamp, self._last_geometry_ms))
            raw_pixel = (target.get("raw_center_x", target["cx"]),
                         target.get("raw_center_y", target["cy"]))
            result = self.geometry.locate_pixel(raw_pixel, self._joints)
            quality = (age <= self.max_joint_age_ms and skew <= self.max_joint_age_ms
                       and self._joint_read_duration_ms <= self.max_joint_age_ms
                       and self._static_samples >= self.min_static_samples
                       and self._dummy_state() == "READY")
            result.update({"frame_timestamp_ms": frame_stamp,
                           "joint_timestamp_ms": self._last_geometry_ms,
                           "joint_age_ms": age, "frame_joint_skew_ms": skew,
                           "joint_read_duration_ms": self._joint_read_duration_ms,
                           "arm_static_samples": self._static_samples,
                           "pose_quality_valid": bool(quality),
                           "exposure_synchronized": False,
                           "pixel_source": "raw_current_frame",
                           "actuation_enabled": False, "grasp_verified": False})
            target["geometry"] = result
            target["base_coordinates_mm"] = result.get("base_mm")
            target["pixel_planning_ready"] = bool(target.get("planning_ready", False))
            target["planning_ready"] = bool(target["pixel_planning_ready"] and quality
                                             and result.get("inside_validated_region", False))
            target["grasp_ready"] = False  # 空夹爪TCP和顶面中心尚未验收。
            self._latest_geometry = result
            if (refresh and (self._last_coordinate_log_ms is None or
                    ticks_diff(sampled_now, self._last_coordinate_log_ms) >= 1000)):
                self._last_coordinate_log_ms = sampled_now
                board = result["board_surface_mm"]
                base = result.get("base_mm", (0., 0., 0.))
                self.logger.info(
                    "TARGET", "只读坐标 Base=(%.1f,%.1f,%.1f) Board=(%.1f,%.1f,%.1f)mm "
                    "姿态质量=%s 状态=%s C=%.2f 动作=关闭" %
                    (base[0], base[1], base[2], board[0], board[1], board[2],
                     "有效" if quality else "待确认", target.get("stable_state", "LEGACY"),
                     target.get("confidence", 0.)))
        except Exception as error:
            self._latest_geometry = None
            target["planning_ready"] = False
            self.logger.warn("TARGET", "像素投影暂不可用：%s" % str(error))
        return target

    def update(self, detections, fps_value=0.0, diagnostics=None):
        """Accept one stable-detection frame and return the selected target."""
        self.frames += 1
        self._stopped = False
        self.latest_detections = _copy_value(detections or [])
        self.latest_diagnostics = _copy_value(diagnostics or {})

        observation = select_target(
            self.latest_detections, self.target_color, self.image_center,
            preferred_key=self._last_observation_key, _observation_only=True)
        observation_key = self._target_key(observation)
        observation_state = observation.get("stable_state") if observation is not None else None
        target = select_target(
            self.latest_detections,
            self.target_color,
            self.image_center,
            preferred_key=self._last_observation_key or self._last_target_key,
        )
        if (observation_key == self._last_observation_key and observation_key is not None
                and observation_state in ("OCCLUDED", "RECOVER")):
            target = None  # 当前目标仍有证据：不可因夹爪遮挡而跳选另一物块。
        if observation_state == "OCCLUDED" and self._last_observation_state != "OCCLUDED":
            self.logger.warn("TARGET", "目标部分遮挡 颜色=%s 编号=%s 视觉续跟，中心为估计值，规划暂停" %
                             (observation.get("color"), observation.get("track_id")))
        now = self.clock()
        target_key = self._target_key(target)
        if target_key != self._last_target_key:
            if target is None:
                if self._last_target_key is not None and observation is None:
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
        if target is not None:
            target["actuation_enabled"] = False
            target["grasp_ready"] = False
            if self.geometry is None:
                target["pixel_planning_ready"] = bool(target.get("planning_ready", False))
                target["planning_ready"] = False
        self.latest_target = target
        self.latest_observation_target = observation  # 始终仅视觉，不携带可规划几何。
        self._last_observation_key = observation_key
        self._last_observation_state = observation_state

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
            elif observation is not None:
                selected = "%s#%s %s(仅视觉)" % (observation.get("color"),
                            observation.get("track_id"), observation_state)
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
        observation = None
        if self.latest_observation_target is not None and fresh:
            observation = _copy_value(self.latest_observation_target)
            stamp = observation.get("last_observed_timestamp_ms", self._last_update_ms)
            observation["observation_age_ms"] = max(0, ticks_diff(now, stamp))
            if observation["observation_age_ms"] > 250:
                observation = None
            elif observation.get("is_partial", False):
                observation.update(planning_ready=False, grasp_ready=False,
                                   geometry=None, base_coordinates_mm=None)
        if self.latest_target is not None and fresh:
            target = _copy_value(self.latest_target)
            if target.get("schema_version", 1) >= 2:
                stamp = target.get("last_observed_timestamp_ms", self._last_update_ms)
                target["observation_age_ms"] = max(0, ticks_diff(now, stamp))
                if target["observation_age_ms"] > 250:
                    target = None
            if target is not None and target.get("geometry") is not None:
                geometry = target["geometry"]
                geometry["joint_age_ms"] = max(0, ticks_diff(now, geometry["joint_timestamp_ms"]))
                if geometry["joint_age_ms"] > self.max_joint_age_ms:
                    target["planning_ready"] = False
                    geometry["pose_quality_valid"] = False
        return {
            "frames": self.frames,
            "target_color": self.target_color,
            "detections": (len(self.latest_detections)
                           if fresh else 0),
            "target": target,
            "observation_target": observation,
            "observation_fresh": bool(fresh and observation is not None),
            "target_fresh": bool(fresh and target is not None),
            "stable_state": self.latest_diagnostics.get("stable_state", "SEARCH"),
            "diagnostics": _copy_value(self.latest_diagnostics),
            "dummy_state": self._dummy_state(),
            "actuation_enabled": False,
        }

    def stopped(self):
        self.latest_detections = []
        self.latest_target = None
        self.latest_observation_target = None
        self._last_observation_key = None
        self._last_observation_state = None
        self._last_target_key = None
        self._last_update_ms = None
        self._last_geometry_ms = None
        self._last_geometry_key = None
        self._latest_geometry = None
        self._joints = None
        self._static_samples = 0
        self._stopped = True
        self.logger.info(
            "VISION", "视觉已停止 帧数=%d 执行动作=关闭(actuation=disabled)" %
            self.frames)
