"""夹爪轻微遮挡的生产路径回归；模拟证据不等于实物验收。"""

import types
import unittest
from unittest.mock import patch

import test_vision_pipeline as fixtures
from test_vision_pipeline import (cfg, Clock, Logger, Blob, Image, Stats, feature,
                                 detection, copy_value, TargetTracker, AdaptiveLabModel,
                                 CandidateJudge, VisionBridge, select_target)


class PartialBlob(Blob):
    def __init__(self, *args, solidity=.58, **kwargs):
        super().__init__(*args, **kwargs)
        self.s = solidity

    def solidity(self):
        return self.s


class OcclusionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        fixtures.IntegrationTests.setUpClass()
        cls.Detector, cls.Main = fixtures.IntegrationTests.Detector, fixtures.IntegrationTests.Main

    def setUp(self):
        self.clock = Clock()
        with patch.object(self.Detector, "_init_camera"):
            self.detector = self.Detector()
        self.detector.tracker.clock = self.clock
        self.full = Blob(93, 95, 40, 40, 1280)
        self.part = PartialBlob(97, 95, 36, 40, 1050)

    def frames(self, blob, n=1, lab=None):
        image = Image(lab=lab or cfg.COLOR_CENTERS["YELLOW"], blobs=[blob])
        result = []
        for _ in range(n):
            result = self.detector.detect(image, self.clock())
            self.clock.advance()
        return result, image

    def confirm(self, blob=None):
        return self.frames(blob or self.full, 5)[0][0]

    def test_small_concavity_survives_with_original_identity_and_held_center(self):
        before = self.confirm()
        current = self.frames(self.part)[0][0]
        self.assertEqual(current["track_id"], before["track_id"])
        self.assertEqual(current["stable_state"], "OCCLUDED")
        self.assertTrue(current["fresh"])
        self.assertTrue(current["center_is_estimated"])
        self.assertEqual(current["center_x"], before["center_x"])
        self.assertEqual(current["bounding_box"], before["bounding_box"])
        self.assertNotEqual(current["visible_bounding_box"], current["bounding_box"])
        self.assertNotEqual(current["visible_center_x"], current["center_x"])
        self.assertEqual(current["area"], 1050)
        self.assertFalse(current["planning_ready"])
        self.assertFalse(current["eligible_for_selection"])
        self.assertIsNone(select_target([current]))
        self.assertIsNone(current["pixel_speed_px_s"])
        self.assertEqual(self.detector.diagnostics()["occluded_tracks"], 1)

    def test_current_partial_evidence_can_continue_beyond_lost_timeout(self):
        before = self.confirm()
        current = self.frames(self.part, 35)[0][0]
        self.assertEqual(current["track_id"], before["track_id"])
        self.assertEqual(current["stable_state"], "OCCLUDED")
        self.assertEqual(current["partial_observation_hits"], 35)
        self.assertGreater(current["full_observation_age_ms"], cfg.TRACK_LOST_MAX_MS)
        self.assertEqual(current["last_full_observed_timestamp_ms"], before["last_full_observed_timestamp_ms"])
        self.clock.advance(cfg.TRACK_LOST_MAX_MS + 1)
        self.assertEqual(self.detector.update_tracking([], self.clock()), [])

    def test_full_reappearance_requires_three_hits_and_keeps_id(self):
        before = self.confirm()
        self.frames(self.part, 3)
        for state in ("RECOVER", "RECOVER", "TRACK"):
            current = self.frames(self.full)[0][0]
            self.assertEqual(current["stable_state"], state)
            self.assertEqual(current["track_id"], before["track_id"])
            self.assertFalse(current["is_partial"])
            self.assertFalse(current["planning_ready"])  # 还需五帧静止样本。
        self.assertTrue(self.frames(self.full, 2)[0][0]["planning_ready"])

    def test_cold_start_and_unconfirmed_target_do_not_use_partial_path(self):
        self.assertEqual(self.frames(self.part, 8)[0], [])
        self.assertEqual(self.detector.tracker.state, "SEARCH")
        self.frames(self.full, 2)
        self.assertEqual(self.frames(self.part)[0], [])
        self.assertFalse(self.detector.tracker.has_partial_reference("YELLOW", self.clock()))

    def test_stale_reference_cannot_revive_partial_as_new_object(self):
        self.confirm()
        self.clock.advance(cfg.TRACK_LOST_MAX_MS + 1)
        result, image = self.frames(self.part)
        self.assertEqual(result, [])
        self.assertEqual(len(image.calls), 0)

    def test_convex_fragment_with_reduced_visibility_is_not_full_target(self):
        self.confirm()
        current = self.frames(Blob(101, 95, 32, 40, 1000))[0][0]
        self.assertEqual(current["stable_state"], "OCCLUDED")
        self.assertEqual(current["occlusion_reason"], "visibility_loss")

    def test_contour_change_is_partial_even_above_full_solidity_minimum(self):
        self.confirm()
        current = self.frames(PartialBlob(93, 95, 40, 40, 1280, solidity=.78))[0][0]
        self.assertEqual(current["stable_state"], "OCCLUDED")
        self.assertFalse(current["planning_ready"])

    def test_low_confidence_full_track_cannot_supply_partial_anchor(self):
        tracker = TargetTracker(cfg, self.clock)
        for _ in range(5):
            tracker.update([detection(confidence=.67)])
            self.clock.advance()
        self.assertFalse(tracker.has_partial_reference("YELLOW", self.clock()))

    def test_mask_edge_rescued_only_for_confirmed_nearby_target(self):
        anchor = Blob(110, 125, 40, 40, 1280)
        before = self.confirm(anchor)
        part = PartialBlob(113, 136, 45, 30, 1000)
        current = self.frames(part)[0][0]
        self.assertEqual(current["stable_state"], "OCCLUDED")
        self.assertEqual(current["track_id"], before["track_id"])
        self.assertEqual(current["occlusion_reason"], "robot_mask")

    def test_mask_center_remains_forbidden_even_with_full_reference(self):
        before = self.confirm()
        reference = dict(detection(cx=160, cy=170), track_id=before["track_id"])
        inside = feature(x=142, y=152, w=36, h=36)
        self.assertFalse(self.detector.candidate_judge.partial_geometry_allowed(
            "YELLOW", inside, cfg.DETECTION_ROI, reference))
        self.assertFalse(self.detector.candidate_judge.geometry_allowed(
            "YELLOW", inside, cfg.DETECTION_ROI))

    def test_fragment_area_and_native_threshold_require_full_anchor(self):
        before = self.confirm(Blob(98, 95, 25, 25, 500))
        result, image = self.frames(PartialBlob(109, 95, 14, 25, 250))
        current = result[0]
        self.assertEqual(current["track_id"], before["track_id"])
        self.assertEqual(current["stable_state"], "OCCLUDED")
        self.assertEqual(image.scan_calls[3]["pixels_threshold"], cfg.PARTIAL_MIN_AREA)
        self.assertEqual(image.scan_calls[0]["pixels_threshold"], cfg.MIN_AREA)

    def test_far_tiny_wrong_color_or_ab_jump_cannot_rescue(self):
        self.confirm()
        for blob, lab in ((PartialBlob(243, 65, 36, 40, 1050), None),
                          (PartialBlob(97, 95, 8, 40, 200), None),
                          (self.part, cfg.COLOR_CENTERS["BLUE"]),
                          (self.part, (55, -30, 59))):
            result, _ = self.frames(blob, lab=lab)
            self.assertFalse(any(item["stable_state"] == "OCCLUDED" for item in result))

    def test_ambiguous_same_color_references_fail_closed(self):
        tracker = TargetTracker(cfg, self.clock)
        for _ in range(5):
            tracker.update([detection(cx=100, cy=100), detection(cx=110, cy=100)])
            self.clock.advance()
        part = feature(x=85, y=80, w=40, h=40)
        self.assertIsNone(tracker.partial_reference("YELLOW", part, self.clock()))

    def test_partial_detection_without_reference_never_creates_track(self):
        candidate = dict(detection(), is_partial=True, continuation_of_track_id=1)
        self.assertEqual(self.detector.tracker.update([candidate], self.clock()), [])
        self.assertEqual(self.detector.tracker.tracks, [])

    def test_two_clean_probes_can_survive_one_occluder_probe(self):
        before = self.confirm()
        reference = self.detector.tracker.partial_reference("YELLOW", feature(x=93, y=95, w=40, h=40), self.clock())
        data = feature(x=97, y=95, w=36, h=40)
        data["probes"][0] = {"lab": cfg.COLOR_CENTERS["SKIN"], "stdev": (3, 25, 25)}
        result = self.detector.candidate_judge.evaluate_partial("YELLOW", data, reference, "color_variance")
        self.assertIsNotNone(result)
        self.assertEqual(result["good_color_probes"], 2)
        self.assertEqual(result["continuation_of_track_id"], before["track_id"])
        self.assertEqual(result["lab"], cfg.COLOR_CENTERS["YELLOW"])

    def test_one_good_probe_or_missing_stdev_does_not_rescue(self):
        self.confirm()
        reference = self.detector.tracker.partial_reference("YELLOW", feature(x=93, y=95, w=40, h=40), self.clock())
        for bad in ({"lab": cfg.COLOR_CENTERS["BLUE"], "stdev": (2, 2, 2)},
                    {"lab": cfg.COLOR_CENTERS["YELLOW"], "stdev": (None, None, None)}):
            data = feature()
            data["probes"][1], data["probes"][2] = bad, bad
            self.assertIsNone(self.detector.candidate_judge.evaluate_partial("YELLOW", data, reference, "color_variance"))

    def test_partial_never_adapts_color_and_statistics_budget_stays_bounded(self):
        self.confirm()
        shifts = dict(self.detector.color_model.shifts)
        self.frames(self.part, 80, lab=(68, -15, 59))
        self.assertEqual(shifts, self.detector.color_model.shifts)
        self.assertLessEqual(self.detector.diagnostics()["statistics_calls"], 45)
        self.assertFalse(self.detector.get_detections()[0]["eligible_for_selection"])

    def test_partial_poll_expires_and_output_is_independent_copy(self):
        self.confirm()
        item = self.frames(self.part)[0][0]
        item["quality_scores"]["color"] = -100
        self.assertGreater(self.detector.get_detections()[0]["quality_scores"]["color"], 0)
        self.clock.advance(cfg.TRACK_STALE_MAX_MS + 50)
        self.assertFalse(self.detector.get_detections()[0]["fresh"])

    def test_partial_output_pauses_projection_and_does_not_jump_to_other_color(self):
        calls = []
        geometry = types.SimpleNamespace(locate_pixel=lambda p, j:
            calls.append(p) or {"base_mm": [1, 2, 3], "board_surface_mm": [1, 2, -25],
                                "inside_validated_region": True})
        bridge = VisionBridge(types.SimpleNamespace(state="READY"), Logger(), clock=self.clock,
                              geometry=geometry, joint_provider=lambda: [0] * 6)
        full = self.confirm()
        self.assertIsNotNone(bridge.update([full]))
        self.assertEqual(len(calls), 1)
        partial = self.frames(self.part)[0][0]
        other = dict(copy_value(full), track_id=20, color="BLUE", cx=200, cy=120)
        self.assertIsNone(bridge.update([partial, other]))
        self.assertEqual(len(calls), 1)
        obs = bridge.status()["observation_target"]
        self.assertEqual(obs["track_id"], full["track_id"])
        self.assertEqual(obs["stable_state"], "OCCLUDED")
        self.assertIsNone(obs["geometry"])
        self.assertFalse(obs["planning_ready"])
        for _ in range(2):
            recovery = self.frames(self.full)[0][0]
            self.assertIsNone(bridge.update([recovery, other]))
            self.assertEqual(bridge.latest_observation_target["track_id"], full["track_id"])
        restored = self.frames(self.full)[0][0]
        self.assertEqual(bridge.update([restored, other])["track_id"], full["track_id"])
        self.assertFalse(bridge.latest_observation_target["planning_ready"])
        self.assertIsNone(bridge.latest_observation_target["geometry"])
        self.clock.advance(cfg.TRACK_STALE_MAX_MS + 50)
        self.assertIsNone(bridge.status()["observation_target"])
        bridge.stopped()
        self.assertIsNone(bridge.latest_observation_target)

    def test_roi_truncation_and_merged_components_cannot_be_rescued(self):
        self.confirm()
        reference = dict(detection(), track_id=1)
        for key, value in (("x", 0), ("components", 2), ("solidity", 1.5), ("pixels", 1)):
            data = feature(x=97, y=95, w=36, h=40)
            data[key] = value
            self.assertFalse(self.detector.candidate_judge.partial_geometry_allowed(
                "YELLOW", data, cfg.DETECTION_ROI, reference))

    def test_runtime_observation_target_never_becomes_planning_output(self):
        self.confirm()
        partial = self.frames(self.part)[0][0]
        self.Main._runtime_status = {"state": "RUNNING", "target": None,
                                     "observation_target": partial}
        with patch.object(self.Main, "ticks_ms", self.clock):
            result = self.Main.get_runtime_status()
            self.assertIsNone(result["target"])
            self.assertEqual(result["observation_target"]["stable_state"], "OCCLUDED")
            self.assertFalse(result["observation_target"]["planning_ready"])
            self.clock.advance(cfg.TRACK_STALE_MAX_MS + 50)
            self.assertIsNone(self.Main.get_runtime_status()["observation_target"])

    def test_poll_compact_reduces_board_serial_output_before_transmission(self):
        import sys
        from pathlib import Path
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
        import verify_vision_pipeline as verify
        sample = verify.sample_source(True)
        self.assertIn("visible_bounding_box", sample)
        self.assertIn("partial_rescues", sample)
        self.assertNotIn("vision_service.start(", sample)
        self.assertNotIn("vision_service.stop(", sample)
        sample.encode("ascii")
        compile(sample, "compact_sample", "exec")


if __name__ == "__main__":
    unittest.main(verbosity=2)
