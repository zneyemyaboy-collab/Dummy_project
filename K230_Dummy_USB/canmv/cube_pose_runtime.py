"""Share Vision's camera frame with the validated, read-only cube pose stack.

The standalone cube_pose_app owns Sensor/Display in its main() loop.  This
adapter uses only its detector, solver and filter helpers; Vision keeps sole
ownership of the camera, LCD and the existing colour target pipeline.
"""

import cube_pose_app as pose
import cube_pose_config as cfg
from marker_pose import build_T_marker_cube, marker_pose_to_cube_pose


class CubePoseRuntime:
    def __init__(self):
        if (cfg.MARKER_SIZE_MM is None or cfg.CUBE_SIZE_MM is None or
                pose._validated_order() is None):
            raise ValueError("6D 标记尺寸、方块尺寸与角点顺序必须已校准")
        self.order = pose._validated_order()
        self.T_marker_cube = build_T_marker_cube(
            cfg.CUBE_SIZE_MM, cfg.MARKER_FACE, cfg.MARKER_INPLANE_ROT_DEG,
            cfg.MARKER_OFFSET_MM)
        self.detector = pose.MarkerDetector(
            (pose.camera_config.PROC_W, pose.camera_config.PROC_H),
            cfg.DETECT_ROI, cfg.ROI_MARGIN_MIN_PX, cfg.ROI_MARGIN_SCALE,
            cfg.ROI_FULL_EVERY_N, cfg.ROI_VERIFY_TOL_PX)
        self.filter = pose.PoseFilter(
            cfg.POSE_ALPHA, cfg.MAX_LOST_FRAMES, cfg.JUMP_RESET_MM,
            cfg.JUMP_RESET_DEG)
        self.cache = {}
        self.result = pose.CubePoseResult()
        self.corners = None
        self.used_corners = None
        self.detect_ms = 0
        self.refine_ms = 0
        self.pnp_ms = 0
        pose._latest_pose = self.result

    def process(self, frame, frame_id, frame_timestamp_ms):
        start = pose._ticks_ms()
        tag = self.detector.detect(frame)
        self.detect_ms = pose._ticks_diff(pose._ticks_ms(), start)
        self.corners = (tuple(pose._attr(tag, "corners"))
                        if tag is not None else None)
        ordered = (tuple(self.corners[index] for index in self.order)
                   if self.corners is not None else None)
        self.used_corners = ordered
        self.refine_ms = self.pnp_ms = 0
        raw_marker = raw_cube = None
        err = err_max = ambiguity = None
        reason = "TAG LOST" if tag is None else None
        if tag is not None:
            try:
                entry, self.refine_ms, self.pnp_ms = pose._solve_cached(
                    frame, ordered, self.cache)
                if entry is None:
                    raise pose._RefineFailed()
                self.used_corners, solved = entry
                raw_marker = solved["T_camera_marker"]
                raw_cube = marker_pose_to_cube_pose(
                    raw_marker, self.T_marker_cube)
                err = solved["reproj_err_px"]
                err_max = solved["reproj_err_max_px"]
                ambiguity = solved["ambiguity_ratio"]
                if err >= cfg.MAX_REPROJ_ERR_PX:
                    reason = "HIGH REPROJ"
                elif ambiguity < cfg.AMBIGUITY_RATIO_MIN:
                    reason = "AMBIG"
            except pose._RefineFailed:
                reason = "REFINE FAIL"
            except Exception as error:
                reason = "PNP %s" % type(error).__name__
        pose.filter_pose(self.filter, raw_cube,
                         trustworthy=(raw_cube is not None and reason is None))
        pose._set_result(
            self.result, self.filter, frame_id, frame_timestamp_ms,
            tag_id=cfg.TAG_ID if tag is not None else -1,
            raw_marker=raw_marker, raw_cube=raw_cube, err=err,
            err_max=err_max, ambiguity=ambiguity, reason=reason)
        return self.result

    def snapshot(self):
        """Publish a detached matrix only for this frame's accepted pose."""
        result = self.result
        return {
            "valid": bool(result.valid), "state": result.state,
            "frame_id": result.frame_id, "ticks_ms": result.ticks_ms,
            "tag_id": result.tag_id, "reason": result.reason,
            "reproj_err_px": result.reproj_err_px,
            "ambiguity_ratio": result.ambiguity_ratio,
            "T_camera_cube": ([row[:] for row in result.T_camera_cube]
                              if result.valid and result.T_camera_cube is not None
                              else None),
            "coordinate_frame": "CAM", "unit": "mm",
            "actuation_enabled": False,
        }

    def draw(self, color_detector, fps_value):
        """Show only 6D state and camera XYZ, directly over the video."""
        osd = color_detector.osd
        pose._draw_geometry(
            osd, self.used_corners,
            self.result.T_camera_cube if self.result.valid else None)
        status_color = ((0, 255, 0) if self.result.valid else
                        (255, 180, 0) if self.result.state == "HOLD" else
                        (255, 80, 80))
        state = ("AMBIG" if self.result.reason == "AMBIG"
                 else self.result.state)
        color_detector._draw_text(160, 8, 20, "6D " + state, status_color)
        if self.result.valid:
            T = self.result.T_camera_cube
            xyz = [T[i][3] for i in range(3)]
        else:
            xyz = [None, None, None]
        label = "CAM MM  X%s  Y%s  Z%s" % tuple(pose._number(v) for v in xyz)
        color_detector._draw_text(8, 32, 20, label, (255, 255, 255))

    def stop(self):
        self.result.valid = False
        self.result.state = "LOST"
        self.result.T_camera_cube = None
        self.cache.clear()
        pose._latest_pose = None
