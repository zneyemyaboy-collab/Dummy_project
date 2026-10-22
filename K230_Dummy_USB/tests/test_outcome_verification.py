"""Offline visual verdict tests; no claim of a physical grasp is made here."""

import json
import pathlib
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from tools.grasp import auto_grasp as ag
from tools.grasp.outcome_verification import (
    classify_receiver_samples, classify_region_samples,
    classify_release_transition, view_evidence,
)
from test_auto_grasp import SimulatedRunner, target


class OutcomeVerificationTests(unittest.TestCase):
    def test_edge_touching_held_cube_replays_latest_blue_abort(self):
        # Compact replay of grasp_1fa46ec... frames 804-809. The cube is
        # visibly in the predicted gripper region, touching the source by
        # only 2-6% of its box. This is not a source occlusion.
        source = [146.2143, 31.1881, 226.1683, 121.9177]
        held = [136.9094, 122.5533, 246.4374, 240.2356]
        boxes = [[140, y, 89, 209 - y] for y in (119, 120, 119, 119, 116, 117)]
        frames = [{"state": "RUNNING", "frame_seq": 804 + i,
                   "detections": [{"color": "BLUE", "bounding_box": box,
                                   "fresh": True, "is_partial": True,
                                   "quality_verified": True,
                                   "stable_state": "OCCLUDED", "track_id": 1}]}
                  for i, box in enumerate(boxes)]
        def classify(rows):
            return classify_region_samples(
                rows, "BLUE", [12.07, 12.19], [20, 10, 120, 2.74, 20, 0],
                projected_bbox_xyxy=source, held_bbox_xyxy=held)
        result = classify(frames)
        self.assertEqual(result["state"], "absent")
        self.assertEqual(result["held_cube_frames"], 6)
        self.assertEqual(result["held_track_ids"], [1])
        self.assertEqual(result["ambiguous_frames"], 0)
        self.assertEqual(classify(frames[:3])["state"], "unknown")
        self.assertEqual(classify(frames + [frames[0]])["state"], "unknown")
        stale = [{**frame, "detections": [{**frame["detections"][0],
                                          "fresh": False}]} for frame in frames]
        self.assertEqual(classify(stale)["state"], "unknown")
        switched = [{**frame, "detections": [{**frame["detections"][0],
                                             "track_id": i % 2}]}
                    for i, frame in enumerate(frames)]
        self.assertEqual(classify(switched)["state"], "unknown")
        interrupted = [{**frame, "detections": ([] if i in (2, 4) else
                       frame["detections"])} for i, frame in enumerate(frames)]
        self.assertEqual(classify(interrupted)["state"], "unknown")
        jumped = [{**frame, "detections": [{**frame["detections"][0],
                                           "bounding_box": [140 + 30 * (i % 2),
                                                            119, 89, 90]}]}
                  for i, frame in enumerate(frames)]
        self.assertEqual(classify(jumped)["state"], "unknown")

    def test_source_recheck_is_bounded_and_read_only(self):
        runner = SimulatedRunner()
        with patch.object(runner, "_verify_region", side_effect=[
                {"state": "unknown", "reason": "检测不连续或轮廓不完整"},
                {"state": "absent", "reason": "夹持区目标稳定"}]) as verify:
            result = runner._verify_source_with_retry("BLUE", [12, 12], {})
        self.assertEqual(result["state"], "absent")
        self.assertEqual(verify.call_count, 2)
        self.assertEqual(len(runner.outcome["grasp_verification_attempts"]), 2)
        with patch.object(runner, "_verify_region", side_effect=[
                {"state": "unknown", "reason": "复查期间机械臂移动"}]) as verify:
            self.assertEqual(runner._verify_source_with_retry(
                "BLUE", [12, 12], {})["state"], "unknown")
        self.assertEqual(verify.call_count, 1)

    def test_complete_track_that_just_aged_out_gets_same_pose_retry(self):
        snapshot = [{"color": "GREEN", "is_partial": False, "fresh": False,
                     "missed_frames": 0, "quality_verified": True,
                     "stable_state": "TRACK", "confidence": .91,
                     "bounding_box": [239, 131, 51, 71]}]
        reason, retry = ag._observation_failure_reason(snapshot)
        self.assertIn("原观察位重采", reason)
        self.assertTrue(retry)
        snapshot[0]["stable_state"] = "RECOVER"
        self.assertTrue(ag._observation_failure_reason(snapshot)[1])
        snapshot[0]["missed_frames"] = 2
        self.assertFalse(ag._observation_failure_reason(snapshot)[1])

    def test_pre_motion_recheck_retries_a_missed_window_without_motion(self):
        runner = SimulatedRunner()
        locked = {"track_id": 7, "color": "GREEN"}
        with patch.object(ag, "_collect", side_effect=[None, locked]) as collect:
            self.assertIs(runner._recheck_target_before_motion("GREEN", locked), locked)
        self.assertEqual(collect.call_count, 2)
        self.assertEqual(runner.outcome["pre_motion_recheck"],
                         {"attempt_track_ids": [None, 7], "retry_used": True})

    def test_scene_window_uses_distinct_frames_and_read_only_expression(self):
        runner = SimulatedRunner()
        expressions = []
        frames = [{"state": "RUNNING", "frame_seq": sequence,
                   "detections": []} for sequence in range(1, 7)]

        def reply(expression, timeout=20):
            expressions.append(expression)
            return {"samples": frames,
                    "joints_before": [[0] * 6] * 3,
                    "joints_after": [[0] * 6] * 3}

        with patch.object(runner, "value", side_effect=reply):
            evidence = runner._scene_window("GREEN")
        samples = evidence["samples"]
        self.assertEqual([s["frame_seq"] for s in samples], [1, 2, 3, 4, 5, 6])
        self.assertEqual(len(expressions), 1)
        compile(expressions[0], "<k230-read-only>", "eval")
        self.assertIn("collect_scene_window", expressions[0])
        self.assertNotIn("move_j", expressions[0])
        self.assertNotIn("set_pulse", expressions[0])

    def test_six_fresh_frames_distinguish_presence_absence_and_ambiguity(self):
        record = json.loads((ROOT / "calibration_data/grasp_runs/cli" /
                             "grasp_d76cf28bf18d459cbfb682e23d1d49b0.json")
                            .read_text(encoding="utf-8"))
        item = record["target"]
        joints = item["geometry"]["joints_deg"]
        xy = item["cube_fit"]["board_top_center_mm"][:2]
        detection = {"color": "GREEN", "bounding_box": item["bounding_box"],
                     "fresh": True, "is_partial": False,
                     "stable_state": "TRACK", "quality_verified": True}
        frames = lambda detections: [
            {"state": "RUNNING", "frame_seq": i, "detections": detections}
            for i in range(6)]
        self.assertEqual(classify_region_samples(frames([detection]), "GREEN", xy,
                                                 joints)["state"], "present")
        repeated = dict(detection, frame_seq=77)
        self.assertEqual(classify_region_samples(frames([repeated]), "GREEN", xy,
                                                 joints)["state"], "unknown")
        self.assertEqual(classify_region_samples(frames([]), "GREEN", xy,
                                                 joints)["state"], "absent")
        partial = dict(detection, is_partial=True)
        self.assertEqual(classify_region_samples(frames([partial]), "GREEN", xy,
                                                 joints)["state"], "unknown")
        self.assertEqual(classify_region_samples(frames([])[:3], "GREEN", xy,
                                                 joints)["state"], "unknown")

    def test_same_color_outside_projected_source_does_not_prove_empty_source(self):
        # A carried cube and a stationary cube under a biased camera model
        # look identical here.  Neither establishes that the source is empty.
        projected_source = [54, 38, 127, 116]
        carried_partial = {"color": "GREEN", "bounding_box": [145, 130, 50, 70],
                           "fresh": True, "is_partial": True,
                           "stable_state": "OCCLUDED", "quality_verified": False}
        frames = [{"state": "RUNNING", "frame_seq": i,
                   "detections": [carried_partial]} for i in range(6)]
        result = classify_region_samples(
            frames, "GREEN", [22, 222], [-25, 5, 125, 2.742609, 20, 0],
            projected_bbox_xyxy=projected_source)
        self.assertEqual(result["state"], "unknown")
        self.assertEqual(result["same_color_elsewhere_frames"], 6)

        # An incomplete blob at the original position must still block an
        # absence verdict, even when another same-color cube is elsewhere.
        at_source = dict(carried_partial, bounding_box=[60, 45, 40, 50])
        for frame in frames:
            frame["detections"].append(at_source)
        result = classify_region_samples(
            frames, "GREEN", [22, 222], [-25, 5, 125, 2.742609, 20, 0],
            projected_bbox_xyxy=projected_source)
        self.assertEqual(result["state"], "unknown")

    def test_live_missed_grasp_evidence_does_not_confirm_source_or_hold(self):
        record = json.loads((ROOT / "calibration_data/grasp_runs/cli" /
                             "grasp_0f458ac6a01d4424a19b768139bf2799.json")
                            .read_text(encoding="utf-8"))
        source = record["grasp_verification"]
        source_frames = [dict(state="RUNNING", frame_seq=frame["frame_seq"],
                              detections=frame["detections"])
                         for frame in source["sample_detections"]]
        source_result = classify_region_samples(
            source_frames, "GREEN", record["target"]["cube_fit"]["board_top_center_mm"][:2],
            source["view_joints_deg"],
            projected_bbox_xyxy=source["projected_bbox_xyxy"])
        self.assertEqual(source_result["state"], "unknown")
        self.assertEqual(source_result["same_color_elsewhere_frames"], 6)

        held = record["held_before_release"]
        held_frames = [dict(state="RUNNING", frame_seq=frame["frame_seq"],
                            detections=frame["detections"])
                       for frame in held["sample_detections"]]
        self.assertEqual(classify_receiver_samples(
            held_frames, "GREEN", held["held_cube_roi_xyxy"],
            region_name="夹持区", require_complete=True)["state"], "unknown")

    def test_receiver_uses_fixed_image_region_with_empty_before_present_after(self):
        roi = [240, 30, 360, 170]
        elsewhere = {"color": "GREEN", "bounding_box": [20, 20, 30, 30],
                     "fresh": True}
        frames = [{"state": "RUNNING", "frame_seq": i,
                   "detections": [elsewhere]} for i in range(6)]
        self.assertEqual(classify_receiver_samples(frames, "GREEN", roi)["state"],
                         "absent")
        for i, frame in enumerate(frames):
            frame["detections"].append({
                "color": "GREEN", "bounding_box": [270, 80, 35, 35],
                "fresh": True, "is_partial": True, "frame_seq": i})
        self.assertEqual(classify_receiver_samples(frames, "GREEN", roi)["state"],
                         "present")
        for frame in frames[2:]:
            frame["detections"].pop()
        self.assertEqual(classify_receiver_samples(frames, "GREEN", roi)["state"],
                         "unknown")

    def test_release_tracks_cube_even_when_dropped_cube_remains_in_broad_roi(self):
        roi = [145, 120, 260, 240]
        def samples(box, offset):
            return [{"state": "RUNNING", "frame_seq": i + offset,
                     "detections": [{"color": "GREEN", "bounding_box": box,
                                     "fresh": True, "frame_seq": i + offset}]}
                    for i in range(6)]
        def verdict(frames):
            result = classify_receiver_samples(frames, "GREEN", roi,
                                               region_name="夹持区")
            result["sample_detections"] = frames
            return result
        before = verdict(samples([175, 140, 60, 60], 0))
        self.assertEqual(before["state"], "present")
        # It remains within the broad ROI after falling, but its center moves.
        moved = verdict(samples([175, 205, 60, 35], 10))
        self.assertEqual(moved["state"], "present")
        self.assertEqual(classify_release_transition(before, moved, "GREEN")["state"],
                         "success")
        # A cube farther down the camera ray can stay centered and shrink.
        shrunk = verdict(samples([190, 155, 30, 30], 20))
        self.assertEqual(classify_release_transition(before, shrunk, "GREEN")["state"],
                         "success")
        retained = verdict(samples([177, 142, 58, 59], 30))
        self.assertEqual(classify_release_transition(before, retained, "GREEN")["state"],
                         "unknown")

    def test_receiver_view_accepts_small_j6_settling_without_camera_motion(self):
        runner = SimulatedRunner()
        view = {"joints_deg": [74.97717, -24.72699, 130.1421,
                               .662344, .036984, 6.975],
                "held_cube_roi_xyxy": [145, 120, 260, 240]}
        first = list(view["joints_deg"])
        first[-1] = 7.151
        second = list(first)
        second[-1] = 6.954
        frames = [{"state": "RUNNING", "frame_seq": i,
                   "detections": [{"color": "GREEN", "bounding_box": [180, 145, 45, 55],
                                   "fresh": True, "frame_seq": i,
                                   "is_partial": False, "stable_state": "TRACK",
                                   "quality_verified": True}]}
                  for i in range(6)]
        evidence = {"samples": frames,
                    "joints_before": [first] * 3,
                    "joints_after": [second] * 3}
        with patch.object(runner, "_scene_window", return_value=evidence):
            result = runner._verify_receiver(
                "GREEN", view, roi_key="held_cube_roi_xyxy", region_name="夹持区")
        self.assertEqual(result["state"], "present")

    def test_scene_joint_feedback_rejects_camera_axis_motion(self):
        runner = SimulatedRunner()
        before = [0, -35, 150, 2.7, 10, 0]
        after = before.copy()
        after[1] += .2
        current, drift, fault = runner._scene_joint_feedback({
            "samples": [], "joints_before": [before] * 3,
            "joints_after": [after] * 3})
        self.assertIsNone(fault)
        self.assertGreater(drift[1], .1)
        self.assertIsNone(runner._scene_joint_feedback({
            "samples": [], "joints_before": [before] * 3,
            "joints_after": [before, after, after]})[0])

    def test_held_cube_seen_in_gripper_is_not_a_cube_left_elsewhere(self):
        """2026-10-14 green grasp: source empty, the held cube visible at the gripper."""
        record = json.loads((ROOT / "calibration_data/grasp_runs/cli" /
                             "grasp_c58b39e258e64087b393cb1c5737446e.json")
                            .read_text(encoding="utf-8"))
        check = record["grasp_verification"]
        view = record["outcome_view_plan"]["source_view"]
        samples = [{"state": "RUNNING", "frame_seq": item["frame_seq"],
                    "detections": item["detections"]} for item in check["sample_detections"]]
        xy = record["target"]["cube_fit"]["board_top_center_mm"][:2]
        joints = view["joints_deg"]
        projected = view["visibility"]["projected_bbox_xyxy"]
        # Without the held-cube region the recorded verdict is reproduced.
        old = classify_region_samples(samples, "GREEN", xy, joints,
                                      projected_bbox_xyxy=projected)
        self.assertEqual(old["state"], "unknown")
        carried = ag._carrying_profile(ag.require_operator_override_evidence(),
                                       record["targets"],
                                       record["plan"]["descent"][-1]["joints_deg"])
        held = ag.projected_cube_bbox(xy, joints, carried_component=carried["components"][-1])
        new = classify_region_samples(samples, "GREEN", xy, joints,
                                      projected_bbox_xyxy=projected, held_bbox_xyxy=held)
        self.assertEqual(new["state"], "absent")
        self.assertEqual(new["held_cube_frames"], 6)
        # A same-color blob away from both regions still blocks the carry.
        moved = [dict(item, detections=[dict(d, bounding_box=[20, 20, 40, 40])
                                         for d in item["detections"]]) for item in samples]
        still = classify_region_samples(moved, "GREEN", xy, joints,
                                        projected_bbox_xyxy=projected, held_bbox_xyxy=held)
        self.assertEqual(still["state"], "unknown")

    def test_carried_cube_occlusion_rejects_source_view(self):
        record = json.loads((ROOT / "calibration_data/grasp_runs/cli" /
                             "grasp_d76cf28bf18d459cbfb682e23d1d49b0.json")
                            .read_text(encoding="utf-8"))
        item = record["target"]
        profile = ag.require_operator_override_evidence()
        carried = ag._carrying_profile(profile, record["targets"],
                                       record["plan"]["descent"][-1]["joints_deg"])
        component = carried["components"][-1]
        xy = item["cube_fit"]["board_top_center_mm"][:2]
        yaw = item["cube_fit"]["cube_yaw_deg"]
        original = view_evidence(xy, "GREEN", item["geometry"]["joints_deg"],
                                 yaw_deg=yaw, carried_component=component)
        # This off-paper spot (y = 218 mm) is outside the 2026-10-14 route;
        # check the occlusion logic against the photographed pre-route view.
        legacy_view = (0., -45., 155., 2.742609, 10., 0.)
        usable = [pose for pose in (*ag.BOARD_OBSERVATION_POSES, legacy_view)
                  if view_evidence(xy, "GREEN", pose, yaw_deg=yaw,
                                   carried_component=component)["usable"]]
        self.assertFalse(original["usable"])
        self.assertTrue(usable)
        obstructed = view_evidence(xy, "GREEN", usable[0],
                                   yaw_deg=yaw,
                                   obstructing_centers=[[xy[0] + 5, xy[1]]])
        self.assertFalse(obstructed["usable"])

    def test_board_edge_grasp_gets_short_clear_source_view(self):
        record = json.loads((ROOT / "calibration_data/grasp_runs/cli" /
                             "grasp_fbf9280aa9a44f67a879a7f12a7fe16b.json")
                            .read_text(encoding="utf-8"))
        profile = ag.require_operator_override_evidence()
        views = ag._outcome_view_plan(
            record["target"], record["plan"], record["targets"],
            record["place_plan"], profile, {})
        source = views["source_view"]
        self.assertIsNotNone(source)
        self.assertGreaterEqual(source["visibility"]["roi_margin_px"], 20)
        hover = record["plan"]["pregrasp"]["joints_deg"]
        self.assertLess(sum(abs(a - b) for a, b in zip(
            source["joints_deg"], hover)), 40)
        self.assertIsNone(views["destination_view"])
        self.assertIn("210.9 mm", views["destination_unavailable_reasons"][0])

    def test_receiver_candidate_passes_existing_route_preflight_offline(self):
        record = json.loads((ROOT / "calibration_data/grasp_runs/cli" /
                             "grasp_fbf9280aa9a44f67a879a7f12a7fe16b.json")
                            .read_text(encoding="utf-8"))
        profile = ag.require_operator_override_evidence()
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory) / "receiver_view.json"
            path.write_text(json.dumps({
                "schema_version": 1,
                "safe_route_confirmed": True,
                "release_joints_deg": record["place_plan"]["release_joints_deg"],
                "observation_joints_deg": [75, -20, 155, .662344, 0, 6.975],
                "receiver_roi_xyxy": [185, 55, 270, 155],
            }), encoding="utf-8")
            with patch.object(ag, "RECEIVER_VIEW_PATH", path):
                views = ag._outcome_view_plan(
                    record["target"], record["plan"], record["targets"],
                    record["place_plan"], profile, {})
        self.assertEqual(views["destination_method"], "receiver_roi")
        self.assertEqual(views["destination_view"]["receiver_roi_xyxy"],
                         [185.0, 55.0, 270.0, 155.0])

    def test_confirmed_failed_grasp_stops_before_carry(self):
        from test_auto_grasp import IMAGE_JOINTS
        runner = SimulatedRunner()
        profile = ag.require_operator_override_evidence()
        observed = json.loads((ROOT / "calibration_data/grasp_runs/cli" /
                               "grasp_5b10ed4b9e834e8abf832be019f0d528.json")
                              .read_text(encoding="utf-8"))
        release = ag.make_place_plan((150, 180), observed["plan"],
                                     observed["targets"])["place"]["joints_deg"]
        view = {"joints_deg": list(IMAGE_JOINTS),
                "visibility": {"projected_bbox_xyxy": [50, 50, 80, 80]}}
        views = {"source_view": view, "source_unavailable_reasons": [],
                 "destination_view": None, "destination_baseline_view": None,
                 "destination_unavailable_reasons": []}
        with patch.object(ag, "_stable_joints", side_effect=lambda _: runner.q.copy()), \
                patch.object(ag, "_joints", side_effect=lambda _, **_k: runner.q.copy()), \
                patch.object(ag, "_collect", side_effect=[target(), target()]), \
                patch.object(ag, "_outcome_view_plan", return_value=views), \
                patch.object(runner, "_verify_region", return_value={"state": "present"}), \
                patch.object(ag.time, "sleep"):
            result = runner.workflow("YELLOW", True, profile, release)
        self.assertEqual(result["grasp_verdict"], "failed")
        self.assertEqual(result["result"], "grasp_failed_source_still_occupied")
        self.assertFalse(any(".set_pulse_us(2000)" in call for call in runner.calls))
        self.assertFalse(any("带物搬运" in call for call in runner.calls))

    def test_unverified_grasp_stops_before_carry(self):
        runner = SimulatedRunner()
        profile = ag.require_operator_override_evidence()
        observed = json.loads((ROOT / "calibration_data/grasp_runs/cli" /
                               "grasp_5b10ed4b9e834e8abf832be019f0d528.json")
                              .read_text(encoding="utf-8"))
        release = ag.make_place_plan((150, 180), observed["plan"],
                                     observed["targets"])["place"]["joints_deg"]
        view = {"joints_deg": list(observed["target"]["geometry"]["joints_deg"]),
                "visibility": {"projected_bbox_xyxy": [50, 50, 80, 80]}}
        views = {"source_view": view, "source_unavailable_reasons": [],
                 "destination_view": None, "destination_baseline_view": None,
                 "destination_unavailable_reasons": []}
        with patch.object(ag, "_stable_joints", side_effect=lambda _: runner.q.copy()), \
                patch.object(ag, "_joints", side_effect=lambda _, **_k: runner.q.copy()), \
                patch.object(ag, "_collect", side_effect=[target(), target()]), \
                patch.object(ag, "_outcome_view_plan", return_value=views), \
                patch.object(runner, "_verify_region", return_value={
                    "state": "unknown", "reason": "同色物体仍可见但与预测位置不符"}), \
                patch.object(ag.time, "sleep"):
            result = runner.workflow("YELLOW", True, profile, release)
        self.assertEqual(result["grasp_verdict"], "unknown")
        self.assertEqual(result["result"], "grasp_unverified_carry_stopped")
        self.assertFalse(any(".set_pulse_us(2000)" in call for call in runner.calls))
        self.assertFalse(any("带物搬运" in call for call in runner.calls))

    def test_empty_before_and_present_after_confirms_placement(self):
        from test_auto_grasp import IMAGE_JOINTS
        runner = SimulatedRunner()
        profile = ag.require_operator_override_evidence()
        observed = json.loads((ROOT / "calibration_data/grasp_runs/cli" /
                               "grasp_5b10ed4b9e834e8abf832be019f0d528.json")
                              .read_text(encoding="utf-8"))
        release = ag.make_place_plan((150, 180), observed["plan"],
                                     observed["targets"])["place"]["joints_deg"]
        view = {"joints_deg": list(IMAGE_JOINTS),
                "visibility": {"projected_bbox_xyxy": [50, 50, 80, 80]}}
        views = {"source_view": view, "source_unavailable_reasons": [],
                 "destination_view": view, "destination_baseline_view": view,
                 "destination_unavailable_reasons": []}
        reports = [{"state": "absent"}, {"state": "absent"}, {"state": "present"}]
        with patch.object(ag, "_stable_joints", side_effect=lambda _: runner.q.copy()), \
                patch.object(ag, "_joints", side_effect=lambda _, **_k: runner.q.copy()), \
                patch.object(ag, "_collect", side_effect=[target(), target()]), \
                patch.object(ag, "_outcome_view_plan", return_value=views), \
                patch.object(runner, "_verify_region", side_effect=reports), \
                patch.object(ag.time, "sleep"):
            result = runner.workflow("YELLOW", True, profile, release)
        self.assertTrue(result["physical_grasp_verified"])
        self.assertTrue(result["physical_place_verified"])
        self.assertEqual(result["grasp_verdict"], "success")
        self.assertEqual(result["place_verdict"], "success")
        self.assertEqual(result["result"], "placed_visual_success_resting")

    def test_receiver_baseline_and_post_release_view_confirm_transfer(self):
        from test_auto_grasp import IMAGE_JOINTS

        runner = SimulatedRunner()
        profile = ag.require_operator_override_evidence()
        observed = json.loads((ROOT / "calibration_data/grasp_runs/cli" /
                               "grasp_5b10ed4b9e834e8abf832be019f0d528.json")
                              .read_text(encoding="utf-8"))
        release = ag.make_place_plan((150, 180), observed["plan"],
                                     observed["targets"])["place"]["joints_deg"]
        source_view = {"joints_deg": list(IMAGE_JOINTS),
                       "visibility": {"projected_bbox_xyxy": [50, 50, 80, 80]}}
        receiver_view = {"joints_deg": list(IMAGE_JOINTS),
                         "receiver_roi_xyxy": [240, 30, 360, 170]}
        views = {"source_view": source_view, "source_unavailable_reasons": [],
                 "destination_view": receiver_view,
                 "destination_baseline_view": receiver_view,
                 "destination_method": "receiver_roi",
                 "destination_unavailable_reasons": []}
        with patch.object(ag, "_stable_joints", side_effect=lambda _: runner.q.copy()), \
                patch.object(ag, "_joints", side_effect=lambda _, **_k: runner.q.copy()), \
                patch.object(ag, "_collect", side_effect=[target(), target()]), \
                patch.object(ag, "_outcome_view_plan", return_value=views), \
                patch.object(runner, "_verify_region", return_value={"state": "absent"}), \
                patch.object(runner, "_verify_receiver", side_effect=[
                    {"state": "absent"}, {"state": "present"}]) as verify_receiver, \
                patch.object(ag.time, "sleep"):
            result = runner.workflow("YELLOW", True, profile, release)
        self.assertEqual(verify_receiver.call_count, 2)
        self.assertTrue(result["physical_grasp_verified"])
        self.assertTrue(result["physical_place_verified"])
        self.assertEqual(result["place_verdict"], "success")

    def test_visual_release_at_known_pose_reports_gripper_exit(self):
        from test_auto_grasp import IMAGE_JOINTS

        runner = SimulatedRunner()
        profile = ag.require_operator_override_evidence()
        observed = json.loads((ROOT / "calibration_data/grasp_runs/cli" /
                               "grasp_fbf9280aa9a44f67a879a7f12a7fe16b.json")
                              .read_text(encoding="utf-8"))
        place_plan = observed["place_plan"]
        # The recorded plan predates the firmware-resting J4; route back to today's resting.
        place_plan["return_waypoints_deg"] = [ag.RESTING_JOINTS_DEG.tolist()]
        source_view = {"joints_deg": list(IMAGE_JOINTS),
                       "visibility": {"projected_bbox_xyxy": [50, 50, 80, 80]}}
        release_view = {"joints_deg": place_plan["release_joints_deg"],
                        "held_cube_roi_xyxy": [145, 120, 260, 240]}
        views = {"source_view": source_view, "source_unavailable_reasons": [],
                 "release_view": release_view,
                 "destination_view": None, "destination_baseline_view": None,
                 "destination_unavailable_reasons": ["接收盒观察位未标定"]}
        with patch.object(ag, "_stable_joints", side_effect=lambda _: runner.q.copy()), \
                patch.object(ag, "_joints", side_effect=lambda _, **_k: runner.q.copy()), \
                patch.object(ag, "_collect", side_effect=[target(), target()]), \
                patch.object(ag, "make_joint_place_plan", return_value=place_plan), \
                patch.object(ag, "_outcome_view_plan", return_value=views), \
                patch.object(runner, "_verify_region", return_value={"state": "absent"}), \
                patch.object(runner, "_verify_receiver", side_effect=[
                    {"state": "present"}, {"state": "absent"}]) as verify_held, \
                patch.object(ag.time, "sleep"):
            result = runner.workflow(
                "YELLOW", True, profile, place_plan["release_joints_deg"])
        self.assertEqual(verify_held.call_count, 2)
        self.assertEqual(result["release_verdict"], "success")
        self.assertEqual(result["place_verdict"], "released")
        self.assertTrue(result["physical_release_verified"])
        self.assertTrue(result["physical_grasp_verified"])
        self.assertIsNone(result["physical_place_verified"])


class HeldCubeAtImageBottomTests(unittest.TestCase):
    """10-22 实机 20 号格：夹住的方块下沿贴画面底边，跟踪 RECOVER / LOST 交替。"""

    def setUp(self):
        path = pathlib.Path(__file__).with_name("fixtures") / "held_cube_bottom_edge_20261022.json"
        self.data = json.loads(path.read_text(encoding="utf-8"))

    def classify(self, samples):
        d = self.data
        return classify_region_samples(samples, d["color"], np.asarray(d["expected_xy"]), d["joints"],
                                       projected_bbox_xyxy=d["projected_bbox_xyxy"],
                                       held_bbox_xyxy=d["held_bbox_xyxy"])

    def test_real_frames_now_confirm_the_source_is_empty(self):
        result = self.classify(self.data["samples"])
        self.assertEqual(result["state"], "absent", result["reason"])
        self.assertEqual(result["held_cube_frames"], 3)
        self.assertEqual(result["same_color_elsewhere_frames"], 0)

    def test_stale_held_boxes_alone_do_not_prove_anything(self):
        # 只剩沿用旧框（不新鲜）的帧：不能算夹住，也不能当作原位已空的证据之外的东西
        stale = [dict(f, detections=[dict(d, fresh=False, stable_state="LOST") for d in f["detections"]])
                 for f in self.data["samples"]]
        result = self.classify(stale)
        self.assertEqual(result["held_cube_frames"], 0)
        self.assertEqual(result["same_color_elsewhere_frames"], 0)

    def test_a_cube_still_at_the_source_is_not_masked_by_the_held_rule(self):
        # 夹持区规则不能掩盖原位置还有方块：给每帧补一个落在原位置预测框内的完整检测 → 不能判空
        x0, y0, x1, y1 = self.data["projected_bbox_xyxy"]
        source = {"color": "BLUE", "bounding_box": [int(x0) + 2, int(y0) + 2, int(x1 - x0) - 4, int(y1 - y0) - 4],
                  "fresh": True, "quality_verified": True, "stable_state": "TRACK", "is_partial": False}
        samples = [dict(f, detections=f["detections"] + [dict(source, frame_seq=f["frame_seq"])])
                   for f in self.data["samples"]]
        self.assertNotEqual(self.classify(samples)["state"], "absent")


if __name__ == "__main__":
    unittest.main()
