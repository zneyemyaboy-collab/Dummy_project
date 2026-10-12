"""Board observer tests with a deterministic camera clock, without hardware."""
import importlib.util
import pathlib
import sys
import types
import unittest
from unittest.mock import patch

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "canmv"))


class ObserverTests(unittest.TestCase):
    def setUp(self):
        self.now, self.seq, self.joint_reads = 1000, 0, 0
        self.mode = "normal"
        self.color = "BLUE"
        self.modules = patch.dict(sys.modules, {
            "color_detect": types.SimpleNamespace(get_detections=self.detections),
            "dummy_controller": types.SimpleNamespace(get_controller=lambda: self),
        })
        self.modules.start()
        self.addCleanup(self.modules.stop)
        self.state = "READY"
        spec = importlib.util.spec_from_file_location("_test_observer", ROOT / "canmv/grasp_observer.py")
        self.observer = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.observer)
        self.clock = patch.object(self.observer, "ticks_ms", side_effect=lambda: self.now)
        self.clock.start()
        self.addCleanup(self.clock.stop)
        self.sleep = patch("time.sleep", side_effect=lambda seconds: setattr(self, "now", self.now + int(seconds * 1000)))
        self.sleep.start()
        self.addCleanup(self.sleep.stop)

    def robot_api(self):
        return self

    def joint_angles(self, *args):
        self.joint_reads += 1
        q = [-8, -35, 150, 1, 12, 0]
        if self.mode == "moving" and self.joint_reads > 1:
            q[0] += 1
        if self.mode == "j6_settling" and self.joint_reads > 1:
            q[5] += .2
        if self.mode == "j6_large" and self.joint_reads > 1:
            q[5] += .8
        return q

    def detections(self):
        self.seq += 1
        value = {"schema_version": 2, "color": self.color,
                 "cx": 221, "cy": 124, "raw_center_x": 221, "raw_center_y": 124,
                 "frame_seq": self.seq, "last_observed_timestamp_ms": self.now,
                 "stable_state": "TRACK", "fresh": True, "eligible_for_selection": True,
                 "is_partial": False, "quality_verified": True, "missed_frames": 0,
                 "track_id": 3, "confidence": .9, "area": 2500,
                 "bounding_box": [198, 95, 47, 62]}
        if self.mode == "duplicate":
            value["frame_seq"] = 1
        if self.mode == "missing_sequence":
            value.pop("frame_seq")
        if self.mode == "stale":
            value["last_observed_timestamp_ms"] -= 600
        if self.mode == "partial":
            value["is_partial"] = True
        if self.mode == "jitter":
            value["bounding_box"][2] += self.seq % 2 * 5
        if self.mode == "switching":
            value["track_id"] = self.seq % 2
        if self.mode == "wrong_color":
            value["color"] = "YELLOW"
        return [value]

    def test_all_colors_lock_only_fresh_unique_stable_boxes(self):
        for color in ("RED", "BLUE", "SKIN", "YELLOW", "GREEN"):
            self.color = color
            result = self.observer.collect(6, 500, color=color.lower())
            self.assertEqual(result["color"], color)
            self.assertEqual(result["strict_window"]["accepted_frames"], 6)
            self.assertEqual(result["strict_window"]["bbox_span"], [0] * 4)
            self.assertEqual(result["bounding_box"], [198, 95, 47, 62])
            self.assertFalse(result["actuation_enabled"])
            self.assertEqual(result["scene_objects"][0]["color"], color)
            self.assertTrue(result["scene_objects"][0]["strict"])

    def test_unusable_frames_never_lock(self):
        for mode in ("duplicate", "missing_sequence", "stale", "partial", "jitter", "switching", "wrong_color", "moving", "j6_large"):
            self.mode, self.joint_reads = mode, 0
            with self.subTest(mode=mode):
                self.assertIsNone(self.observer.collect(6, 500, color="BLUE"))

    def test_small_j6_settling_preserves_camera_stability(self):
        self.mode = "j6_settling"
        result = self.observer.collect(6, 500, color="BLUE")
        self.assertEqual(result["strict_window"]["joint_span_deg"], 0)
        self.assertAlmostEqual(result["strict_window"]["j6_span_deg"], .2)

    def test_invalid_color_rejected_before_reading_joints(self):
        for color in (None, "ANY", "ORANGE"):
            with self.assertRaises(ValueError):
                self.observer.collect(color=color)
        self.assertEqual(self.joint_reads, 0)

    def test_scene_window_collects_distinct_compact_frames_without_motion(self):
        runtime = types.SimpleNamespace(get_runtime_status=lambda: {
            "state": "RUNNING", "frames": self.seq})
        with patch.dict(sys.modules, {"vision_main": runtime}):
            samples = self.observer.collect_scene_window("BLUE", 6, 500)
        self.assertEqual([item["frame_seq"] for item in samples], list(range(6)))
        self.assertEqual(len(samples[0]["detections"]), 1)
        self.assertEqual(samples[0]["detections"][0]["color"], "BLUE")
        self.assertEqual(self.joint_reads, 0)

    def test_scene_window_does_not_reuse_a_stalled_frame(self):
        runtime = types.SimpleNamespace(get_runtime_status=lambda: {
            "state": "RUNNING", "frames": 9})
        with patch.dict(sys.modules, {"vision_main": runtime}):
            samples = self.observer.collect_scene_window("BLUE", 6, 500)
        self.assertEqual([item["frame_seq"] for item in samples], [9])

    def test_scene_window_brackets_frames_with_joint_feedback(self):
        runtime = types.SimpleNamespace(get_runtime_status=lambda: {
            "state": "RUNNING", "frames": self.seq})
        with patch.dict(sys.modules, {"vision_main": runtime}):
            evidence = self.observer.collect_scene_window(
                "BLUE", 6, 1000, joint_feedback=True)
        self.assertEqual(len(evidence["samples"]), 6)
        self.assertEqual(len(evidence["joints_before"]), 3)
        self.assertEqual(len(evidence["joints_after"]), 3)
        self.assertEqual(self.joint_reads, 6)


if __name__ == "__main__":
    unittest.main(verbosity=2)
