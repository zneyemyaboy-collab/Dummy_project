"""生产视觉管线的无硬件回归测试；不是实景识别率/FPS验收。"""

import importlib.util
import math
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
VISION_ROOT = ROOT.parent / "K230" / "_Color_Blocks"
sys.path.insert(0, str(VISION_ROOT))
sys.path.insert(0, str(ROOT / "canmv"))

import config as cfg
from vision_pipeline import (AdaptiveLabModel, BlobFeatureExtractor,
                             CandidateJudge, TargetTracker, copy_value)
from vision_bridge import VisionBridge, select_target
from vision_geometry import VisionGeometry, T_BASE_BOARD, T_WRIST_CAMERA, CAMERA_MATRIX, DIST_COEFFS
from dummy_kinematics import forward_kinematics


def feature(color="YELLOW", lab=None, x=88, y=105, w=49, h=59):
    lab = lab or cfg.COLOR_CENTERS[color]
    return {"x": x, "y": y, "w": w, "h": h, "cx": x + w / 2, "cy": y + h / 2,
            "pixels": int(w * h * .80), "area": int(w * h * .80), "bbox_area": w * h,
            "aspect_ratio": w / h, "fill_ratio": .80, "solidity": .94, "components": 1,
            "orientation_rad": 0., "lab": lab, "statistics_complete": True,
            "probes": [{"lab": lab, "stdev": (2., 2., 2.)} for _ in range(3)]}


def detection(color="YELLOW", cx=113, cy=133, confidence=.95):
    data = feature(color, x=cx - 20, y=cy - 20, w=40, h=40)
    data.pop("probes")
    data.update({"color": color, "confidence": confidence, "quality_verified": True,
                 "source": "lab_blob", "width": 40, "height": 40, "color_distance": .1})
    return data


class Clock:
    value = 0

    def __call__(self):
        return self.value

    def advance(self, ms=60):
        self.value += ms


class Logger:
    def __init__(self):
        self.lines = []

    def info(self, *items):
        self.lines.append(items)

    warn = info


class Stats:
    def __init__(self, lab=(55, -15, 59), stdev=(2, 2, 2)):
        self.lab, self.stdev = lab, stdev

    def l_mean(self): return self.lab[0]
    def a_mean(self): return self.lab[1]
    def b_mean(self): return self.lab[2]
    def l_stdev(self): return self.stdev[0]
    def a_stdev(self): return self.stdev[1]
    def b_stdev(self): return self.stdev[2]


class Blob:
    def __init__(self, x=88, y=105, w=49, h=59, pixels=2115):
        self.box, self.n = (x, y, w, h), pixels

    def x(self): return self.box[0]
    def y(self): return self.box[1]
    def w(self): return self.box[2]
    def h(self): return self.box[3]
    def cx(self): return self.x() + self.w() // 2
    def cy(self): return self.y() + self.h() // 2
    def pixels(self): return self.n
    def solidity(self): return .94
    def count(self): return 1
    def rotation(self): return 0.


class Image:
    def __init__(self, lab=cfg.COLOR_CENTERS["YELLOW"], blobs=None):
        self.lab, self.blobs = lab, blobs or [Blob()]
        self.calls = []
        self.scan_calls = []

    def get_statistics(self, roi):
        self.calls.append(roi)
        return Stats(self.lab)

    def find_blobs(self, thresholds, **kwargs):
        self.scan_calls.append(kwargs)
        return list(self.blobs)


class QualityTests(unittest.TestCase):
    def setUp(self):
        self.model = AdaptiveLabModel(cfg)
        self.judge = CandidateJudge(cfg, self.model)

    def test_all_five_colors_preserved(self):
        for color in cfg.COLOR_ORDER:
            item = feature(color, x=100, y=65, w=40, h=40)
            self.assertTrue(self.judge.geometry_allowed(color, item, cfg.DETECTION_ROI))
            self.assertIsNotNone(self.judge.evaluate(color, item))

    def test_measured_arm_false_positive_is_masked(self):
        item = feature("SKIN", (40, -7, -5), 144, 157, 72, 47)
        self.assertFalse(self.judge.geometry_allowed("SKIN", item, cfg.SKIN_DETECTION_ROI))
        self.assertEqual(self.judge.rejections, {"robot_mask": 1})

    def test_measured_yellow_block_survives(self):
        item = feature("YELLOW", (64, -8, 66))
        self.assertTrue(self.judge.geometry_allowed("YELLOW", item, cfg.DETECTION_ROI))
        judged = self.judge.evaluate("YELLOW", item)
        self.assertIsNotNone(judged)
        self.assertGreater(judged["confidence"], cfg.MIN_SELECTION_CONFIDENCE)

    def test_highlighted_yellow_has_competitive_color_confidence(self):
        item = feature("YELLOW", (81, -20, 83), x=105, y=133, w=47, h=39)
        item.update(solidity=.82, fill_ratio=.63)
        self.assertTrue(self.judge.geometry_allowed("YELLOW", item, cfg.DETECTION_ROI))
        judged = self.judge.evaluate("YELLOW", item)
        self.assertGreater(judged["confidence"], cfg.MIN_SELECTION_CONFIDENCE)
        self.assertGreater(judged["quality_scores"]["class_separation"], .9)

    def test_overlap_mask_not_just_center(self):
        item = feature(x=114, y=155, w=50, h=45)
        self.assertLess(item["cx"], 140)
        self.assertFalse(self.judge.geometry_allowed("YELLOW", item, cfg.DETECTION_ROI))
        self.assertIn("robot_mask", self.judge.rejections)

    def test_roi_truncated_candidates_rejected_for_every_color(self):
        for color in cfg.COLOR_ORDER:
            item = feature(color, x=95, y=cfg.DETECTION_ROI[1])
            self.assertFalse(self.judge.geometry_allowed(color, item, cfg.DETECTION_ROI))

    def test_close_range_yellow_above_old_roi_is_accepted(self):
        # 2026-09-30真机近距离帧：黄色连通域约(151,43,79,97)，旧ROI
        # y=40加3px边界会把它判为roi_truncated；其面积远小于MAX_AREA。
        item = feature("YELLOW", x=151, y=43, w=79, h=97)
        item.update(pixels=6994, area=6994, bbox_area=79 * 97,
                    fill_ratio=6994 / float(79 * 97), solidity=.95)
        self.assertGreater(item["y"],
                           cfg.DETECTION_ROI[1] + cfg.ROI_BORDER_MARGIN)
        self.assertLess(item["bbox_area"], cfg.MAX_AREA)
        self.assertTrue(self.judge.geometry_allowed(
            "YELLOW", item, cfg.DETECTION_ROI))
        self.assertIsNotNone(self.judge.evaluate("YELLOW", item))

    def test_noise_sparse_merged_incomplete_and_elongated_rejected(self):
        for key, value in (("pixels", 20), ("fill_ratio", .1), ("components", 2),
                           ("solidity", .4), ("aspect_ratio", 3), ("bbox_area", 40000)):
            item = feature()
            item[key] = value
            self.assertFalse(self.judge.geometry_allowed("YELLOW", item, cfg.DETECTION_ROI), key)

    def test_rotated_square_and_distance_change_allowed(self):
        for side in (24, 35, 65):
            item = feature(x=80, y=65, w=side, h=side)
            item.update(fill_ratio=.50, pixels=int(side * side * .5), solidity=.95,
                        orientation_rad=math.pi / 4)
            if item["pixels"] < cfg.MIN_AREA:
                continue
            self.assertTrue(self.judge.geometry_allowed("YELLOW", item, cfg.DETECTION_ROI))
            self.assertIsNotNone(self.judge.evaluate("YELLOW", item))

    def test_mixed_color_probes_and_noisy_texture_rejected(self):
        mixed = feature()
        mixed["probes"][1]["lab"] = cfg.COLOR_CENTERS["RED"]
        mixed["probes"][2]["lab"] = cfg.COLOR_CENTERS["RED"]
        self.assertIsNone(self.judge.evaluate("YELLOW", mixed))
        textured = feature()
        textured["probes"][0]["stdev"] = (10, 25, 25)
        self.assertIsNone(self.judge.evaluate("YELLOW", textured))

    def test_skin_requires_all_three_color_probes(self):
        item = feature("SKIN")
        item["probes"][2]["lab"] = cfg.COLOR_CENTERS["BLUE"]
        self.assertIsNone(self.judge.evaluate("SKIN", item))

    def test_brightness_shift_preserves_color_class(self):
        for color in cfg.COLOR_ORDER:
            for dl in (-10, 10):
                lab = list(cfg.COLOR_CENTERS[color])
                lab[0] += dl
                self.assertEqual(self.model.classify(lab)[0], color)
                self.assertIsNotNone(self.judge.evaluate(color, feature(color, tuple(lab))))

    def test_missing_statistics_cannot_be_planning_eligible(self):
        item = feature()
        item["statistics_complete"] = False
        for probe in item["probes"]:
            probe["stdev"] = (None, None, None)
        judged = self.judge.evaluate("YELLOW", item)
        self.assertIsNotNone(judged)
        self.assertFalse(judged["quality_verified"])

    def test_feature_extraction_is_three_small_probes(self):
        extractor = BlobFeatureExtractor(cfg)
        img = Image()
        item = extractor.colors(img, extractor.geometry(Blob()))
        self.assertEqual(len(img.calls), 3)
        self.assertTrue(item["statistics_complete"])
        self.assertLess(sum(w * h for x, y, w, h in img.calls), 49 * 59)

    def test_adaptive_l_only_bounded_trusted_tracks(self):
        item = detection()
        item.update(stable_state="TRACK", missed_frames=0, confirmation_hits=10,
                    illumination_jump=False, lab=(99, -15, 59))
        original = cfg.COLOR_THRESHOLDS["YELLOW"][2:]
        for seq in range(12, 1500, 12):
            self.model.observe([item], seq)
        self.assertLessEqual(self.model.shifts["YELLOW"], cfg.ADAPTIVE_L_MAX_SHIFT)
        self.assertEqual(self.model.threshold("YELLOW")[2:], original)
        before = dict(self.model.shifts)
        for key, value in (("stable_state", "LOST"), ("quality_verified", False),
                           ("confidence", .5), ("illumination_jump", True)):
            bad = dict(item)
            bad[key] = value
            self.model.observe([bad], 1500)
            self.assertEqual(self.model.shifts, before)


class TrackingTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.tracker = TargetTracker(cfg, self.clock)

    def frames(self, n, data=None):
        result = None
        for _ in range(n):
            result = self.tracker.update([data or detection()])
            self.clock.advance()
        return result

    def test_search_confirm_track_and_robot_schema(self):
        self.assertEqual(self.tracker.state, "SEARCH")
        self.assertEqual(self.frames(1), [])
        self.assertEqual(self.tracker.state, "CONFIRM")
        item = self.frames(2)[0]
        self.assertEqual(item["stable_state"], "TRACK")
        for key in ("object_type", "confidence", "center_x", "center_y",
                    "bounding_box", "area", "stable_state"):
            self.assertIn(key, item)
        self.assertFalse(item["actuation_enabled"])
        self.assertFalse(item["top_face_center_verified"])
        self.assertFalse(item["confidence_is_probability"])
        self.assertTrue(self.frames(4)[0]["planning_ready"])

    def test_unconfirmed_misses_do_not_accumulate(self):
        self.frames(2)
        self.tracker.update([])
        self.assertEqual(self.tracker.state, "SEARCH")
        self.assertEqual(self.frames(2), [])

    def test_lost_display_retention_and_recovery_confirmation(self):
        original = self.frames(5)[0]["track_id"]
        lost = self.tracker.update([])[0]
        self.clock.advance()
        self.assertEqual(lost["stable_state"], "LOST")
        self.assertFalse(lost["fresh"])
        self.assertFalse(lost["planning_ready"])
        self.assertIsNone(select_target([lost]))
        recovered = self.frames(1)[0]
        self.assertEqual(recovered["stable_state"], "RECOVER")
        self.assertIsNone(select_target([recovered]))
        self.assertEqual(self.frames(2)[0]["stable_state"], "TRACK")
        self.assertEqual(self.tracker.tracks[0]["id"], original)

    def test_wall_clock_timeout_even_without_intermediate_frames(self):
        old = self.frames(5)[0]["track_id"]
        self.clock.advance(1000)
        self.assertEqual(self.frames(1), [])
        self.assertNotEqual(self.tracker.tracks[0]["id"], old)

    def test_sub_timeout_camera_stall_requires_recovery(self):
        self.frames(5)
        self.clock.advance(cfg.TRACK_STALE_MAX_MS + 50)
        self.assertEqual(self.frames(1)[0]["stable_state"], "RECOVER")

    def test_large_jump_creates_unconfirmed_new_track(self):
        old = self.frames(5)[0]["track_id"]
        current = self.frames(1, detection(cx=280))
        self.assertEqual(current[0]["stable_state"], "LOST")
        self.assertEqual(current[0]["track_id"], old)
        self.assertIsNone(select_target(current))

    def test_moving_target_continuity_and_no_grasp_readiness(self):
        centers, ids = [], set()
        for i in range(30):
            out = self.frames(1, detection(cx=70 + i * 2))
            if out:
                centers.append(out[0]["center_x"])
                ids.add(out[0]["track_id"])
                self.assertFalse(out[0]["planning_ready"])
        self.assertEqual(len(ids), 1)
        self.assertTrue(all(0 < b - a < 3 for a, b in zip(centers, centers[1:])))

    def test_window_ema_reduces_static_pixel_noise(self):
        raw, filtered = [], []
        for i in range(50):
            cx = 113 + ((i % 3) - 1)
            out = self.frames(1, detection(cx=cx))
            if i > 10:
                raw.append(cx)
                filtered.append(out[0]["center_x"])
        raw_error = sum((x - 113) ** 2 for x in raw)
        filtered_error = sum((x - 113) ** 2 for x in filtered)
        self.assertLess(filtered_error, raw_error)
        self.assertTrue(out[0]["planning_ready"])

    def test_same_color_multiple_targets_and_budget_bound(self):
        for i in range(6):
            out = self.tracker.update([detection(cx=80), detection(cx=200)])
            self.clock.advance()
        self.assertEqual(len(out), 2)
        self.assertNotEqual(out[0]["track_id"], out[1]["track_id"])
        out = self.tracker.update([detection(cx=10 + i * 30) for i in range(100)])
        self.assertLessEqual(len(self.tracker.tracks), cfg.MAX_TRACKS)
        self.assertTrue(all(len(t["history"]) <= cfg.TRACK_WINDOW_SIZE for t in self.tracker.tracks))

    def test_brightness_jump_forces_reconfirmation(self):
        self.frames(5)
        jumped = detection()
        jumped["lab"] = (80, -15, 59)
        self.assertEqual(self.frames(1, jumped)[0]["stable_state"], "RECOVER")
        self.assertEqual(self.frames(2, jumped)[0]["stable_state"], "TRACK")

    def test_unconfirmed_brightness_jump_resets_hits(self):
        self.frames(2)
        jumped = detection()
        jumped["lab"] = (80, -15, 59)
        self.assertEqual(self.frames(1, jumped), [])

    def test_measured_confidence_boundary_has_hysteresis(self):
        self.frames(3, detection(confidence=.725))
        for value in (.7171, .7234, .71696, .71784, .7147, .72456):
            item = self.frames(1, detection(confidence=value))[0]
            self.assertTrue(item["eligible_for_selection"])
            self.assertIsNotNone(select_target([item]))
        self.assertFalse(self.frames(1, detection(confidence=.66))[0]["eligible_for_selection"])

    def test_low_confidence_never_enters_via_keep_threshold(self):
        self.assertFalse(self.frames(8, detection(confidence=.70))[0]["eligible_for_selection"])

    def test_exports_are_deep_copies(self):
        item = self.frames(5)[0]
        item["lab"] = (1, 2, 3)
        item["confidence"] = 0
        self.assertEqual(self.frames(1)[0]["lab"], cfg.COLOR_CENTERS["YELLOW"])
        source = {"a": [{"b": 1}]}
        clone = copy_value(source)
        clone["a"][0]["b"] = 2
        self.assertEqual(source["a"][0]["b"], 1)


class BridgeTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.logger = Logger()
        self.controller = types.SimpleNamespace(state="READY")

    def fresh(self, **extra):
        item = detection()
        item.update(schema_version=2, stable_state="TRACK", missed_frames=0,
                    fresh=True, eligible_for_selection=True, planning_ready=True,
                    track_id=1, last_observed_timestamp_ms=self.clock())
        item.update(extra)
        return item

    def test_selection_rejects_all_ineligible_states(self):
        for key, value in (("stable_state", "RECOVER"), ("fresh", False),
                           ("quality_verified", False), ("eligible_for_selection", False),
                           ("cx", float("nan"))):
            self.assertIsNone(select_target([self.fresh(**{key: value})]))

    def test_selected_track_is_sticky(self):
        bridge = VisionBridge(self.controller, self.logger, clock=self.clock)
        first = self.fresh(cx=150)
        bridge.update([first])
        second = self.fresh(cx=200, track_id=2)
        self.assertEqual(bridge.update([first, second])["track_id"], 1)
        bridge.set_target_color("RED")
        self.assertIsNone(bridge.update([first, second]))

    def test_projection_recomputed_when_pixels_change_with_cached_joints(self):
        calls, joint_reads = [], []
        def locate(pixel, joints):
            calls.append(pixel)
            return {"base_mm": list(pixel) + [0], "board_surface_mm": [91, 110, 0],
                    "inside_validated_region": True}
        def joints():
            joint_reads.append(1)
            return [0] * 6
        bridge = VisionBridge(self.controller, self.logger, clock=self.clock,
                              geometry=types.SimpleNamespace(locate_pixel=locate),
                              joint_provider=joints)
        first = bridge.update([self.fresh(raw_center_x=113, raw_center_y=133)])
        self.clock.advance(60)
        second = bridge.update([self.fresh(raw_center_x=119, raw_center_y=133)])
        self.assertEqual(len(joint_reads), 1)
        self.assertEqual(len(calls), 2)
        self.assertNotEqual(first["base_coordinates_mm"], second["base_coordinates_mm"])
        self.assertFalse(second["planning_ready"])
        self.assertFalse(second["grasp_ready"])

    def test_pose_stability_and_status_age_fail_closed(self):
        values = [0] * 6
        geometry = types.SimpleNamespace(locate_pixel=lambda p, j:
                    {"base_mm": [1, 2, 3], "board_surface_mm": [91, 110, -25],
                     "inside_validated_region": True})
        bridge = VisionBridge(self.controller, self.logger, clock=self.clock,
                              geometry=geometry, joint_provider=lambda: values,
                              min_static_samples=2)
        self.assertFalse(bridge.update([self.fresh()])["planning_ready"])
        for _ in range(2):
            self.clock.advance(180)
            target = bridge.update([self.fresh()])
        self.assertTrue(target["planning_ready"])
        self.clock.advance(260)
        self.assertIsNone(bridge.status()["target"])
        values[2] = 10
        self.assertFalse(bridge.update([self.fresh()])["planning_ready"])

    def test_missing_or_failed_joint_feedback_is_not_planning_ready(self):
        def fail():
            raise RuntimeError("USB timeout")
        bridge = VisionBridge(self.controller, self.logger, clock=self.clock,
                              geometry=VisionGeometry(), joint_provider=fail)
        self.assertFalse(bridge.update([self.fresh()])["planning_ready"])
        self.assertIsNone(bridge.latest_target.get("geometry"))


class IntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        names = ("image", "media", "media.sensor", "media.display", "media.media")
        fake = {name: types.ModuleType(name) for name in names}
        with patch.dict(sys.modules, fake):
            spec = importlib.util.spec_from_file_location("tested_color_detect", VISION_ROOT / "color_detect.py")
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
        cls.Detector = module.ColorDetector
        fake["color_detect"] = module
        with patch.dict(sys.modules, fake):
            main_spec = importlib.util.spec_from_file_location(
                "tested_vision_main", VISION_ROOT / "main.py")
            main_module = importlib.util.module_from_spec(main_spec)
            main_spec.loader.exec_module(main_module)
        cls.Main = main_module

    def detector(self):
        with patch.object(self.Detector, "_init_camera"):
            return self.Detector()

    def test_actual_detector_pipeline_and_caps(self):
        detector = self.detector()
        img = Image()
        for i in range(6):
            out = detector.detect(img, frame_timestamp_ms=i * 60)
        self.assertEqual(out[0]["color"], "YELLOW")
        self.assertEqual(out[0]["stable_state"], "TRACK")
        self.assertTrue(all(not scan["merge"] for scan in img.scan_calls))
        self.assertLessEqual(detector.diagnostics()["statistics_calls"],
                             5 * cfg.MAX_FEATURE_CANDIDATES_PER_COLOR * 3)
        out[0]["quality_scores"]["color"] = -1
        self.assertGreaterEqual(detector.get_detections()[0]["quality_scores"]["color"], 0)

    def test_exposure_tolerance_does_not_shrink_after_confirmation(self):
        detector = self.detector()
        thresholds = []
        img = Image()
        find_blobs = img.find_blobs
        def record(values, **kwargs):
            thresholds.append(tuple(values[0]))
            return find_blobs(values, **kwargs)
        img.find_blobs = record
        for i in range(5):
            detector.detect(img, i * 60)
        self.assertEqual(thresholds[:5], thresholds[-5:])

    def test_heavy_scene_feature_budget_is_bounded(self):
        detector = self.detector()
        img = Image(blobs=[Blob() for _ in range(100)])
        detector.detect(img, 0)
        diag = detector.diagnostics()
        self.assertEqual(diag["raw_candidates"], 500)
        self.assertGreater(diag["statistics_calls"], 0)
        self.assertLessEqual(diag["statistics_calls"], 45)
        self.assertGreater(diag["budget_dropped"], 0)
        self.assertLessEqual(diag["tracks"], cfg.MAX_TRACKS)

    def test_detector_rejects_real_false_positive_without_color_statistics(self):
        detector = self.detector()
        img = Image(lab=(40, -7, -5), blobs=[Blob(144, 157, 72, 47)])
        for i in range(8):
            self.assertEqual(detector.detect(img, i * 60), [])
        self.assertEqual(len(img.calls), 0)
        self.assertEqual(detector.diagnostics()["stable_state"], "SEARCH")

    def test_public_detection_poll_expires_without_new_frames(self):
        detector = self.detector()
        clock = Clock()
        detector.tracker.clock = clock
        img = Image()
        for i in range(6):
            detector.detect(img, clock())
            clock.advance()
        self.assertTrue(detector.get_detections()[0]["fresh"])
        clock.advance(1000)
        item = detector.get_detections()[0]
        self.assertFalse(item["fresh"])
        self.assertFalse(item["planning_ready"])
        self.assertIsNone(select_target([item]))

    def test_height_plane_closure_and_no_pointer_compensation(self):
        import numpy as np
        joints = (-14.20397, 30.31912, 57.08011, 18.28041, 62.00521, -125.1773)
        from vision_geometry import _j5_camera_delta
        base_camera = (np.array(forward_kinematics(joints)["T_base_wrist_before_j6"]) @
                       np.array(T_WRIST_CAMERA) @ np.array(_j5_camera_delta(joints[4])))
        board = np.array([91., 110., -25., 1.])
        base = np.array(T_BASE_BOARD) @ board
        camera = np.linalg.inv(base_camera) @ base
        x, y = camera[0] / camera[2], camera[1] / camera[2]
        r2 = x * x + y * y
        scale = 1 + DIST_COEFFS[0] * r2 + DIST_COEFFS[1] * r2 * r2
        pixel = (CAMERA_MATRIX[0][0] * x * scale + CAMERA_MATRIX[0][2],
                 CAMERA_MATRIX[1][1] * y * scale + CAMERA_MATRIX[1][2])
        result = VisionGeometry(surface_height_mm=25).locate_pixel(pixel, joints)
        self.assertTrue(np.allclose(result["base_mm"], base[:3], atol=1e-7))
        self.assertTrue(np.allclose(result["board_surface_mm"], board[:3], atol=1e-7))
        self.assertIsNone(result["reference_command_board_mm"])
        self.assertFalse(result["height_measured"])
        self.assertFalse(result["grasp_verified"])

    def test_vision_only_upload_does_not_touch_offline_or_boot(self):
        source = (ROOT / "tools" / "upload_canmv_files.py").read_text(encoding="utf8")
        self.assertIn("prepare_hot_deploy(port, stop_vision=", source)
        self.assertIn('"/sdcard/vision_pipeline.py"', source)
        self.assertIn("VISION_THREAD= False", source)
        self.assertIn("--vision-only", source)
        self.assertIn("--gripper-only", source)
        self.assertIn('"/sdcard/local_gripper.py"', source)
        pipeline = (VISION_ROOT / "vision_pipeline.py").read_text(encoding="utf8")
        for forbidden in ("import gripper", "movej(", "move_j(", ".enable(", ".call("):
            self.assertNotIn(forbidden, pipeline)

    def test_runtime_status_is_atomic_frame_snapshot(self):
        old = {"frames": 10, "diagnostics": {"frame_seq": 10},
               "state": "RUNNING", "target": None}
        new = {"frames": 11, "diagnostics": {"frame_seq": 11},
               "state": "RUNNING", "target": None}
        self.Main._runtime_status = old
        original = self.Main._copy_value
        switched = [False]
        def interrupt_with_new_frame(value):
            if not switched[0]:
                switched[0] = True
                self.Main._runtime_status = new
            return original(value)
        with patch.object(self.Main, "_copy_value", interrupt_with_new_frame):
            result = self.Main.get_runtime_status()
        self.assertEqual(result["frames"], 10)
        self.assertEqual(result["diagnostics"]["frame_seq"], 10)


if __name__ == "__main__":
    unittest.main(verbosity=2)
