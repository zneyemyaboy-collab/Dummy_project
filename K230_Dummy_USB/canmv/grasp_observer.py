"""Fresh strict visual sample for the guarded host-side grasp runner.

This module is read-only: it has no robot, gripper, RGB or authorization write
path.  It intentionally ignores RECOVER/OCCLUDED predictions and recomputes
geometry from the current complete detection plus current joint feedback.
"""

from color_detect import get_detections
from status_logger import ticks_diff, ticks_ms
from vision_geometry import VisionGeometry
from vision_bridge import normalize_target_color
import math


# Match the detector's measured K230 frame-age budget. A grasp still needs
# six distinct complete TRACK frames from one object at one camera pose.
MAX_FRAME_AGE_MS = 400
_geometry = VisionGeometry(surface_height_mm=25.0)


def _median(values):
    ordered = sorted(values)
    middle = len(ordered) // 2
    if len(ordered) % 2:
        return float(ordered[middle])
    return (float(ordered[middle - 1]) + float(ordered[middle])) * 0.5


def _strict_color(detection, now, color):
    if detection.get("color") != color:
        return False
    if detection.get("schema_version", 1) < 2:
        return False
    if (detection.get("stable_state") != "TRACK" or
            not detection.get("fresh") or
            not detection.get("eligible_for_selection") or
            detection.get("is_partial", False) or
            not detection.get("quality_verified") or
            int(detection.get("missed_frames", 1)) != 0):
        return False
    stamp = detection.get("last_observed_timestamp_ms")
    return stamp is not None and 0 <= ticks_diff(now, stamp) <= MAX_FRAME_AGE_MS


def _bbox(detection):
    value = detection.get("bounding_box")
    if value is None:
        value = [detection.get(key) for key in ("x", "y", "w", "h")]
    try:
        value = [float(item) for item in value]
        if len(value) != 4 or any(math.isnan(v) or math.isinf(v) for v in value):
            return None
        if value[2] <= 0 or value[3] <= 0:
            return None
        return value
    except (TypeError, ValueError):
        return None


def sample(color="YELLOW"):
    """Return one fresh complete measurement of the requested color."""

    color = normalize_target_color(color)
    if color is None:
        raise ValueError("抓取必须指定一种颜色")

    import dummy_controller as dc

    controller = dc.get_controller()
    if controller.state != "READY":
        return None
    now = ticks_ms()
    candidates = [item for item in get_detections()
                  if _strict_color(item, now, color)]
    if not candidates:
        return None
    candidates.sort(key=lambda item: (
        -float(item.get("confidence", 0.0)),
        -int(item.get("area", 0)), int(item.get("track_id", 0))))
    target = candidates[0].copy()
    joints = controller.robot_api().joint_angles(True, 60)
    pixel = (target.get("raw_center_x", target["cx"]),
             target.get("raw_center_y", target["cy"]))
    geometry = _geometry.locate_pixel(pixel, joints)
    geometry.update({
        "pose_quality_valid": True,
        "pixel_source": "fresh_strict_detector_track",
        "frame_timestamp_ms": target["last_observed_timestamp_ms"],
        "joint_timestamp_ms": ticks_ms(),
        "actuation_enabled": False,
        "grasp_verified": False,
    })
    target["geometry"] = geometry
    target["base_coordinates_mm"] = geometry["base_mm"]
    # Host still requires a multi-sample stability window.  This flag means
    # only that the individual sample passed the strict per-frame gate.
    target["planning_ready"] = True
    target["grasp_ready"] = False
    target["actuation_enabled"] = False
    return target


def collect(required=6, timeout_ms=5000, interval_ms=35,
            max_pixel_span=3.0, color="YELLOW"):
    """Collect a strict multi-frame window locally on K230.

    Host-side one-frame polling is slower than the camera and can repeatedly
    land in a tracker's one-frame RECOVER gap.  This function samples in the
    camera process, skips those gaps, requires unique frame sequences from one
    track and returns only after the visible center is stable.
    """
    import time
    import dummy_controller as dc

    color = normalize_target_color(color)
    if color is None:
        raise ValueError("抓取必须指定一种颜色")

    required = max(5, min(int(required), 20))
    timeout_ms = max(500, min(int(timeout_ms), 30000))
    interval_ms = max(20, min(int(interval_ms), 200))
    controller = dc.get_controller()
    if controller.state != "READY":
        return None

    joints_before = controller.robot_api().joint_angles(True, 60)

    started = ticks_ms()
    track_id = None
    seen_sequences = set()
    window = []
    selected = None
    last_frame_at = started
    while ticks_diff(ticks_ms(), started) <= timeout_ms:
        now = ticks_ms()
        if ticks_diff(now, last_frame_at) > 500:
            window = []
            seen_sequences = set()
        scene = get_detections()
        candidates = [item for item in scene
                      if _strict_color(item, now, color)]
        if candidates:
            candidates.sort(key=lambda item: (
                -float(item.get("confidence", 0.0)),
                -int(item.get("area", 0)), int(item.get("track_id", 0))))
            current = candidates[0]
            current_id = current.get("track_id")
            sequence = current.get("frame_seq")
            if current_id != track_id:
                track_id = current_id
                seen_sequences = set()
                window = []
            bounds = _bbox(current)
            if sequence is not None and bounds is not None and sequence not in seen_sequences:
                seen_sequences.add(sequence)
                last_frame_at = now
                x = float(current.get("raw_center_x", current["cx"]))
                y = float(current.get("raw_center_y", current["cy"]))
                window.append((x, y, sequence, bounds))
                if len(window) > required:
                    removed = window.pop(0)
                    seen_sequences.discard(removed[2])
                if len(window) == required:
                    xs = [item[0] for item in window]
                    ys = [item[1] for item in window]
                    span_x = max(xs) - min(xs)
                    span_y = max(ys) - min(ys)
                    box_spans = [max(row[3][i] for row in window) -
                                 min(row[3][i] for row in window) for i in range(4)]
                    if max([span_x, span_y] + box_spans) <= float(max_pixel_span):
                        selected = current.copy()
                        pixel = (_median(xs), _median(ys))
                        joints = controller.robot_api().joint_angles(True, 60)
                        # The eye-in-hand camera is mounted before J6. Small
                        # J6 servo settling does not change its calibrated
                        # view, though a larger wrist turn still invalidates
                        # a grasp image because it moves the gripper fingers.
                        camera_drift = max(abs(joints[i] - joints_before[i])
                                           for i in range(5))
                        j6_drift = abs(joints[5] - joints_before[5])
                        if camera_drift > 0.1 or j6_drift > 0.5:
                            return None
                        geometry = _geometry.locate_pixel(pixel, joints)
                        geometry.update({
                            "pose_quality_valid": True,
                            "pixel_source": "k230_strict_multiframe_median",
                            "frame_timestamp_ms": current["last_observed_timestamp_ms"],
                            "joint_timestamp_ms": ticks_ms(),
                            "actuation_enabled": False,
                            "grasp_verified": False,
                        })
                        selected["cx"], selected["cy"] = pixel
                        selected["raw_center_x"], selected["raw_center_y"] = pixel
                        selected["bounding_box"] = [_median([row[3][i] for row in window])
                                                    for i in range(4)]
                        selected["geometry"] = geometry
                        selected["base_coordinates_mm"] = geometry["base_mm"]
                        selected["planning_ready"] = True
                        selected["grasp_ready"] = False
                        selected["actuation_enabled"] = False
                        selected["strict_window"] = {
                            "accepted_frames": required,
                            "unique_frames": len(seen_sequences),
                            "track_id": track_id,
                            "pixel_span": [span_x, span_y],
                            "bbox_span": box_spans,
                            "joint_span_deg": camera_drift,
                            "j6_span_deg": j6_drift,
                            "timeout_ms": timeout_ms,
                        }
                        selected["scene_objects"] = [{
                            "color": item.get("color"), "track_id": item.get("track_id"),
                            "bounding_box": _bbox(item),
                            "strict": _strict_color(item, now, item.get("color")),
                        } for item in scene]
                        return selected
        if hasattr(time, "sleep_ms"):
            time.sleep_ms(interval_ms)
        else:
            time.sleep(interval_ms / 1000.0)
    return None


def collect_scene_window(color="YELLOW", required=6, timeout_ms=8000,
                         interval_ms=35, joint_feedback=False):
    """Read distinct scene frames on K230 for post-motion visual checks.

    Returning all six compact frames in one REPL response avoids six slow
    host/board round trips. This function does not command the robot, gripper
    or vision service.
    """
    import time
    import vision_main

    color = normalize_target_color(color)
    if color is None:
        raise ValueError("复查必须指定一种颜色")
    required = max(1, min(int(required), 20))
    timeout_ms = max(500, min(int(timeout_ms), 30000))
    interval_ms = max(20, min(int(interval_ms), 200))
    if joint_feedback:
        import dummy_controller as dc
        controller = dc.get_controller()
        if controller.state != "READY":
            return {"samples": [], "joints_before": [], "joints_after": []}

        def joint_triplet():
            rows = []
            for index in range(3):
                rows.append(controller.robot_api().joint_angles(True, 60))
                if index < 2:
                    if hasattr(time, "sleep_ms"):
                        time.sleep_ms(100)
                    else:
                        time.sleep(.1)
            return rows

        joints_before = joint_triplet()
    started = ticks_ms()
    samples, seen = [], set()
    while len(samples) < required and ticks_diff(ticks_ms(), started) <= timeout_ms:
        status = vision_main.get_runtime_status()
        if status.get("state") != "RUNNING":
            break
        sequence = status.get("frames")
        if isinstance(sequence, int) and sequence not in seen:
            seen.add(sequence)
            samples.append({
                "state": "RUNNING", "frame_seq": sequence,
                "detections": [{
                    "color": item.get("color"),
                    "bounding_box": item.get("bounding_box"),
                    "fresh": item.get("fresh"),
                    "is_partial": item.get("is_partial"),
                    "stable_state": item.get("stable_state"),
                    "quality_verified": item.get("quality_verified"),
                    "frame_seq": item.get("frame_seq"),
                    "track_id": item.get("track_id"),
                    "confidence": item.get("confidence"),
                    "confidence_smoothed": item.get("confidence_smoothed"),
                    "missed_frames": item.get("missed_frames"),
                    "last_observed_timestamp_ms": item.get("last_observed_timestamp_ms"),
                    "full_observation_age_ms": item.get("full_observation_age_ms"),
                } for item in get_detections() if item.get("color") == color],
            })
        if len(samples) < required:
            if hasattr(time, "sleep_ms"):
                time.sleep_ms(interval_ms)
            else:
                time.sleep(interval_ms / 1000.0)
    if joint_feedback:
        return {"samples": samples, "joints_before": joints_before,
                "joints_after": joint_triplet()}
    return samples
