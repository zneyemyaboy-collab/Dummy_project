"""Pure-Python unit tests for dual-camera + read-only joint fusion."""

from __future__ import annotations

import base64
import json
from pathlib import Path
import sys
import unittest

_HERE = Path(__file__).resolve().parent
if (_HERE / "fusion.py").is_file():
    if str(_HERE) not in sys.path:
        sys.path.insert(0, str(_HERE))
    import fusion
else:
    from dummy_driver import fusion

_MS = 1_000_000
_VALID_JPEG_B64 = base64.b64encode(b"\xff\xd8\xff\xe0\x00\x10JFIF\x00\xff\xd9").decode("ascii")


def _cam_rec(
    name: str,
    seq: int,
    received_ms: float,
    *,
    sent_ms: float | None = None,
    jpeg_b64: str = _VALID_JPEG_B64,
) -> dict:
    return {
        "name": name,
        "seq": seq,
        "received_ns": int(round(received_ms * _MS)),
        "sent_ns": None if sent_ms is None else int(round(sent_ms * _MS)),
        "jpeg_b64": jpeg_b64,
    }


def _joint_rec(
    seq: int,
    received_ms: float,
    q_deg: list[float] | None = None,
    *,
    age_ms: int = 4,
    rtt_ms: float = 3.5,
    enabled: bool = False,
    state: int = 0,
    fault: int = 0,
) -> dict:
    return {
        "name": "joints",
        "seq": seq,
        "received_ns": int(round(received_ms * _MS)),
        "q_deg": [0.0, 10.0, 20.0, 30.0, 40.0, 50.0] if q_deg is None else q_deg,
        "age_ms": age_ms,
        "rtt_ms": rtt_ms,
        "enabled": enabled,
        "state": state,
        "fault": fault,
    }


class TestRelativeRosClockMapper(unittest.TestCase):
    def test_anchors_once_and_preserves_exact_ns_deltas(self) -> None:
        mapper = fusion.RelativeRosClockMapper()
        self.assertFalse(mapper.anchored)

        ros_base = 1_700_000_000_000_000_000
        host_base = 500_000_000_000
        self.assertTrue(mapper.anchor(host_base, ros_base))
        self.assertFalse(mapper.anchor(host_base + 999, ros_base + 999))

        t_top = mapper.map_ns(host_base + 12_345_678)
        t_wrist = mapper.map_ns(host_base - 2_000_000)
        self.assertEqual(t_top - t_wrist, 14_345_678)
        self.assertEqual(t_top, ros_base + 12_345_678)
        self.assertEqual(t_wrist, ros_base - 2_000_000)


class TestCameraJointFusion(unittest.TestCase):
    def test_linear_interpolation_and_metadata_fields(self) -> None:
        fuser = fusion.CameraJointFuser()
        mapper = fusion.RelativeRosClockMapper()

        r0 = fuser.push_dict(_joint_rec(1, 100.0, [0, 10, 20, 30, 40, 50], enabled=False))
        self.assertIsNotNone(r0.accepted_joint)
        mapper.anchor(r0.accepted_joint.received_ns, 2_000_000_000_000_000_000)

        r_top = fuser.push_dict(_cam_rec("cam_top", 1, 110.0, sent_ms=108.0))
        self.assertIsNotNone(r_top.accepted_frame)
        r_wrist = fuser.push_dict(_cam_rec("cam_wrist", 1, 120.0, sent_ms=None))
        self.assertIsNotNone(r_wrist.accepted_frame)

        # Trigger look-ahead pairing with next cam_top frame, then provide right joint.
        r_top2 = fuser.push_dict(_cam_rec("cam_top", 2, 150.0))
        self.assertEqual(len(r_top2.fused_pairs), 0)
        self.assertEqual(fuser.pending_pair_count, 1)

        r_j2 = fuser.push_dict(_joint_rec(2, 140.0, [40, 50, 60, 70, 80, 90], enabled=False))
        self.assertEqual(len(r_j2.fused_pairs), 1)
        fused = r_j2.fused_pairs[0]

        # Midpoint of 110ms and 120ms is 115ms -> alpha = (115-100)/(140-100) = 0.375
        self.assertEqual(fused.mid_ns, 115 * _MS)
        self.assertEqual(fused.reason, "ok")
        self.assertEqual(fused.interpolation_mode, "linear")
        self.assertFalse(fused.enabled)
        self.assertFalse(fused.execution_allowed)
        self.assertEqual(fused.left_joint_seq, 1)
        self.assertEqual(fused.right_joint_seq, 2)
        self.assertEqual(fused.left_joint_received_ns, 100 * _MS)
        self.assertEqual(fused.right_joint_received_ns, 140 * _MS)
        assert fused.q_deg is not None
        for got, exp in zip(fused.q_deg, [15.0, 25.0, 35.0, 45.0, 55.0, 65.0]):
            self.assertAlmostEqual(got, exp, places=6)

        raw_json = fused.to_metadata_json(clock_mapper=mapper)
        self.assertNotIn(_VALID_JPEG_B64, raw_json)
        meta = json.loads(raw_json)
        for key in (
            "top_seq",
            "wrist_seq",
            "skew_ns",
            "mid_ns",
            "q_deg",
            "enabled",
            "execution_allowed",
            "reason",
            "left_joint_seq",
            "right_joint_seq",
            "left_joint_received_ns",
            "right_joint_received_ns",
            "pairing_mode",
            "time_note",
            "hardware_synced",
            "exposure_time_available",
        ):
            self.assertIn(key, meta)
        self.assertEqual(meta["top_seq"], 1)
        self.assertEqual(meta["wrist_seq"], 1)
        self.assertEqual(meta["skew_ns"], 10 * _MS)
        self.assertEqual(meta["ros_skew_ns"], 10 * _MS)
        self.assertIs(meta["execution_allowed"], False)
        self.assertIs(meta["hardware_synced"], False)
        self.assertIs(meta["exposure_time_available"], False)

    def test_exact_timestamp_match_without_extrapolation(self) -> None:
        fuser = fusion.CameraJointFuser()
        fuser.push_dict(_joint_rec(5, 100.0, [1, 2, 3, 4, 5, 6], enabled=True))
        fuser.push_dict(_cam_rec("cam_top", 1, 100.0))
        res = fuser.push_dict(_cam_rec("cam_wrist", 1, 100.0))
        self.assertEqual(len(res.fused_pairs), 1)
        fused = res.fused_pairs[0]
        self.assertEqual(fused.reason, "ok")
        self.assertEqual(fused.interpolation_mode, "exact")
        self.assertEqual(fused.q_deg, (1.0, 2.0, 3.0, 4.0, 5.0, 6.0))
        self.assertIs(fused.enabled, True)
        self.assertIs(fused.execution_allowed, False)

    def test_joint_gap_80ms_boundary(self) -> None:
        # Exactly 80ms passes.
        f_ok = fusion.CameraJointFuser()
        f_ok.push_dict(_joint_rec(1, 100.0, [0, 0, 0, 0, 0, 0]))
        f_ok.push_dict(_joint_rec(2, 180.0, [80, 0, 0, 0, 0, 0]))
        f_ok.push_dict(_cam_rec("cam_top", 1, 140.0))
        res_ok = f_ok.push_dict(_cam_rec("cam_wrist", 1, 140.0))
        self.assertEqual(len(res_ok.fused_pairs), 1)
        self.assertEqual(res_ok.fused_pairs[0].reason, "ok")
        self.assertAlmostEqual(res_ok.fused_pairs[0].q_deg[0], 40.0, places=6)

        # 80ms + 1ns fails.
        f_bad = fusion.CameraJointFuser()
        j1 = _joint_rec(1, 100.0, [0, 0, 0, 0, 0, 0])
        j2 = _joint_rec(2, 180.0, [80, 0, 0, 0, 0, 0])
        j2["received_ns"] += 1
        f_bad.push_dict(j1)
        f_bad.push_dict(j2)
        f_bad.push_dict(_cam_rec("cam_top", 1, 140.0))
        res_bad = f_bad.push_dict(_cam_rec("cam_wrist", 1, 140.0))
        self.assertEqual(len(res_bad.fused_pairs), 1)
        self.assertIsNone(res_bad.fused_pairs[0].q_deg)
        self.assertEqual(res_bad.fused_pairs[0].reason, "joint_gap_exceeded")
        self.assertIs(res_bad.fused_pairs[0].execution_allowed, False)

    def test_no_extrapolation_before_first_or_after_last_joint(self) -> None:
        fuser = fusion.CameraJointFuser()
        # Pair at 100ms before first joint at 120ms -> no left sample.
        fuser.push_dict(_cam_rec("cam_top", 1, 100.0))
        fuser.push_dict(_cam_rec("cam_wrist", 1, 100.0))
        r1 = fuser.push_dict(_joint_rec(1, 120.0, [1, 1, 1, 1, 1, 1]))
        self.assertEqual(len(r1.fused_pairs), 1)
        self.assertIsNone(r1.fused_pairs[0].q_deg)
        self.assertEqual(r1.fused_pairs[0].reason, "joint_no_left_sample")

        # Pair at 130ms after last joint at 120ms -> no right sample on EOF.
        fuser.push_dict(_cam_rec("cam_top", 2, 130.0))
        fuser.push_dict(_cam_rec("cam_wrist", 2, 130.0))
        flushed = fuser.flush()
        self.assertEqual(len(flushed), 1)
        self.assertIsNone(flushed[0].q_deg)
        self.assertEqual(flushed[0].reason, "joint_no_right_sample")

    def test_rejects_bridging_across_dropped_joint_seq(self) -> None:
        fuser = fusion.CameraJointFuser()
        fuser.push_dict(_joint_rec(10, 100.0, [0, 0, 0, 0, 0, 0]))
        fuser.push_dict(_joint_rec(12, 130.0, [30, 0, 0, 0, 0, 0]))  # seq 11 dropped
        fuser.push_dict(_cam_rec("cam_top", 1, 115.0))
        res = fuser.push_dict(_cam_rec("cam_wrist", 1, 115.0))
        self.assertEqual(len(res.fused_pairs), 1)
        self.assertIsNone(res.fused_pairs[0].q_deg)
        self.assertEqual(res.fused_pairs[0].reason, "joint_seq_gap")
        self.assertEqual(res.fused_pairs[0].left_joint_seq, 10)
        self.assertEqual(res.fused_pairs[0].right_joint_seq, 12)

    def test_enabled_stationary_allowed_but_switch_cannot_be_bridged(self) -> None:
        fuser = fusion.CameraJointFuser()
        fuser.push_dict(_joint_rec(1, 100.0, [0, 0, 0, 0, 0, 0], enabled=True))
        fuser.push_dict(_joint_rec(2, 120.0, [20, 0, 0, 0, 0, 0], enabled=True))
        fuser.push_dict(_joint_rec(3, 140.0, [40, 0, 0, 0, 0, 0], enabled=False))

        # Stationary enabled=True bracket works and annotates enabled=True, execution_allowed=False.
        fuser.push_dict(_cam_rec("cam_top", 1, 110.0))
        r_ok = fuser.push_dict(_cam_rec("cam_wrist", 1, 110.0))
        self.assertEqual(len(r_ok.fused_pairs), 1)
        self.assertEqual(r_ok.fused_pairs[0].reason, "ok")
        self.assertAlmostEqual(r_ok.fused_pairs[0].q_deg[0], 10.0, places=6)
        self.assertIs(r_ok.fused_pairs[0].enabled, True)
        self.assertIs(r_ok.fused_pairs[0].execution_allowed, False)

        # Crossing True -> False MUST fail.
        fuser.push_dict(_cam_rec("cam_top", 2, 130.0))
        r_switch = fuser.push_dict(_cam_rec("cam_wrist", 2, 130.0))
        self.assertEqual(len(r_switch.fused_pairs), 1)
        self.assertIsNone(r_switch.fused_pairs[0].q_deg)
        self.assertIsNone(r_switch.fused_pairs[0].enabled)
        self.assertEqual(r_switch.fused_pairs[0].reason, "joint_enabled_changed")
        self.assertIs(r_switch.fused_pairs[0].execution_allowed, False)

    def test_bad_joints_rejected_and_clear_interpolation_history(self) -> None:
        bad_cases = [
            ("non_finite_q", _joint_rec(2, 115.0, [float("nan"), 0, 0, 0, 0, 0]), "joint_non_finite"),
            ("non_finite_rtt", _joint_rec(2, 115.0, rtt_ms=float("inf")), "joint_non_finite"),
            ("fault", _joint_rec(2, 115.0, fault=1), "joint_fault"),
            ("busy_state", _joint_rec(2, 115.0, state=1), "joint_busy_state"),
            ("latency_exact_25", _joint_rec(2, 115.0, age_ms=20, rtt_ms=5.0), "joint_stale_latency"),
            ("latency_over_25", _joint_rec(2, 115.0, age_ms=15, rtt_ms=10.5), "joint_stale_latency"),
            ("dup_seq", _joint_rec(1, 115.0), "joint_duplicate_seq"),
            ("backward_ts", _joint_rec(2, 99.0), "joint_non_monotonic_received_ns"),
        ]

        for label, bad_rec, expected_reason in bad_cases:
            with self.subTest(case=label):
                fuser = fusion.CameraJointFuser()
                self.assertIsNotNone(fuser.push_dict(_joint_rec(1, 100.0)).accepted_joint)
                self.assertEqual(fuser.joints.buffered_count, 1)

                # Pending pair at 110ms waits for right bracket.
                fuser.push_dict(_cam_rec("cam_top", 1, 110.0))
                fuser.push_dict(_cam_rec("cam_wrist", 1, 110.0))
                self.assertEqual(fuser.pending_pair_count, 1)

                # Bad joint is rejected and clears interpolation history.
                r_bad = fuser.push_dict(bad_rec)
                self.assertIsNone(r_bad.accepted_joint)
                self.assertEqual(r_bad.rejected_reason, expected_reason)
                self.assertEqual(fuser.joints.buffered_count, 0)

                # Next valid joint at 130ms MUST NOT bridge across bad frame with seq 1.
                r_next = fuser.push_dict(_joint_rec(3, 130.0, [30, 30, 30, 30, 30, 30]))
                self.assertIsNotNone(r_next.accepted_joint)
                self.assertEqual(len(r_next.fused_pairs), 1)
                self.assertIsNone(r_next.fused_pairs[0].q_deg)
                self.assertEqual(r_next.fused_pairs[0].reason, "joint_history_cleared")
                self.assertEqual(r_next.fused_pairs[0].last_joint_reject_reason, expected_reason)

                # Recovery: two consecutive clean joints after reset interpolate normally.
                fuser.push_dict(_joint_rec(4, 150.0, [50, 50, 50, 50, 50, 50]))
                fuser.push_dict(_cam_rec("cam_top", 2, 140.0))
                r_rec = fuser.push_dict(_cam_rec("cam_wrist", 2, 140.0))
                self.assertEqual(len(r_rec.fused_pairs), 1)
                self.assertEqual(r_rec.fused_pairs[0].reason, "ok")
                self.assertAlmostEqual(r_rec.fused_pairs[0].q_deg[0], 40.0, places=6)

    def test_latency_below_25_is_accepted_and_bad_json_line_handled(self) -> None:
        fuser = fusion.CameraJointFuser()
        r_ok = fuser.push_dict(_joint_rec(1, 100.0, age_ms=20, rtt_ms=4.99))
        self.assertIsNotNone(r_ok.accepted_joint)
        r_nan_line = fuser.push_line(
            '{"name":"joints","seq":2,"received_ns":120000000,"q_deg":[NaN,0,0,0,0,0],'
            '"age_ms":1,"rtt_ms":1.0,"enabled":false,"state":0,"fault":0}'
        )
        self.assertIsNone(r_nan_line.accepted_joint)
        self.assertEqual(r_nan_line.rejected_reason, "joint_non_finite")
        self.assertEqual(fuser.joints.buffered_count, 0)

        r_bad_json = fuser.push_line("{not-json")
        self.assertEqual(r_bad_json.rejected_reason, "invalid_json")

    def test_joint_dropout_missing_and_eof_still_emit_pairs(self) -> None:
        fuser = fusion.CameraJointFuser(pending_pair_timeout_ms=100.0)
        # Missing joints completely while cameras advance past timeout.
        fuser.push_dict(_cam_rec("cam_top", 1, 100.0))
        fuser.push_dict(_cam_rec("cam_wrist", 1, 100.0))
        r_timeout = fuser.push_dict(_cam_rec("cam_top", 2, 250.0))
        self.assertEqual(len(r_timeout.fused_pairs), 1)
        self.assertIsNone(r_timeout.fused_pairs[0].q_deg)
        self.assertEqual(r_timeout.fused_pairs[0].reason, "joint_missing")

        # Pair at 250ms flushed on EOF.
        fuser.push_dict(_cam_rec("cam_wrist", 2, 250.0))
        flushed = fuser.flush()
        self.assertEqual(len(flushed), 1)
        self.assertIsNone(flushed[0].q_deg)
        self.assertEqual(flushed[0].reason, "joint_missing")

    def test_bounded_buffers_under_overflow(self) -> None:
        fuser = fusion.CameraJointFuser(
            max_camera_buffer_size=4,
            max_joint_buffer_size=4,
            max_pending_pairs=3,
            pending_pair_timeout_ms=1000.0,
        )
        emitted = []
        for i in range(10):
            r_t = fuser.push_dict(_cam_rec("cam_top", i, i * 10.0))
            r_w = fuser.push_dict(_cam_rec("cam_wrist", i, i * 10.0))
            emitted.extend(r_t.fused_pairs)
            emitted.extend(r_w.fused_pairs)
            self.assertLessEqual(fuser.pending_pair_count, 3)

        self.assertGreaterEqual(len(emitted), 7)
        for i in range(10):
            r_j = fuser.push_dict(_joint_rec(i, 500.0 + i * 10.0))
            emitted.extend(r_j.fused_pairs)
            self.assertLessEqual(fuser.joints.buffered_count, 4)

        flushed = fuser.flush()
        self.assertEqual(len(emitted) + len(flushed), 10)
        self.assertEqual(fuser.pending_pair_count, 0)

    def test_joint_schema_and_order_rejections(self) -> None:
        fuser = fusion.CameraJointFuser()
        self.assertIsNotNone(fuser.push_dict(_joint_rec(10, 100.0)).accepted_joint)

        # Out-of-order seq (< last_accepted_seq)
        r_ooo = fuser.push_dict(_joint_rec(9, 110.0))
        self.assertEqual(r_ooo.rejected_reason, "joint_out_of_order_seq")
        self.assertEqual(fuser.joints.buffered_count, 0)

        # Duplicate received_ns
        self.assertIsNotNone(fuser.push_dict(_joint_rec(11, 120.0)).accepted_joint)
        r_dup_ts = fuser.push_dict(_joint_rec(12, 120.0))
        self.assertEqual(r_dup_ts.rejected_reason, "joint_duplicate_received_ns")
        self.assertEqual(fuser.joints.buffered_count, 0)

        # Schema violations
        bad_q_len = _joint_rec(13, 130.0, [0, 1, 2, 3, 4])
        self.assertEqual(fuser.push_dict(bad_q_len).rejected_reason, "invalid_q_deg_length")

        bad_enabled = _joint_rec(13, 130.0)
        bad_enabled["enabled"] = 1
        self.assertEqual(fuser.push_dict(bad_enabled).rejected_reason, "invalid_enabled")

        bad_age = _joint_rec(13, 130.0)
        bad_age["age_ms"] = 1.5
        self.assertEqual(fuser.push_dict(bad_age).rejected_reason, "invalid_age_ms")

        missing_fault = _joint_rec(13, 130.0)
        del missing_fault["fault"]
        self.assertEqual(fuser.push_dict(missing_fault).rejected_reason, "missing_field")

    def test_camera_skew_limit_30ms_enforced_by_dual_camera_pairer(self) -> None:
        fuser = fusion.CameraJointFuser(max_skew_ms=30.0)
        fuser.push_dict(_cam_rec("cam_top", 1, 100.0))
        fuser.push_dict(_cam_rec("cam_wrist", 1, 131.0))  # 31ms > 30ms
        self.assertEqual(len(fuser.flush()), 0)
        stats = fuser.get_stats()
        self.assertEqual(stats["camera_pairer"]["paired_count"], 0)
        self.assertEqual(stats["camera_pairer"]["drop_reasons"].get("skew_exceeded"), 1)

    def test_camera_live_source_safety_invariants(self) -> None:
        live_path = _HERE / "camera_live.py"
        if not live_path.is_file():
            live_path = _HERE.parent / "dummy_driver" / "camera_live.py"
        if not live_path.is_file():
            self.skipTest("camera_live.py not located next to test")
        src = live_path.read_text(encoding="utf-8")
        self.assertIn("/dummy_observe/cam_top/image_raw/compressed", src)
        self.assertIn("/dummy_observe/cam_wrist/image_raw/compressed", src)
        self.assertIn("/dummy_observe/camera_pairs", src)
        self.assertIn('RCUTILS_LOGGING_USE_STDOUT', src)
        # Must not publish /joint_states or invoke print() to stdout.
        self.assertNotIn("create_publisher(JointState", src)
        self.assertNotIn("print(", src)


if __name__ == "__main__":
    unittest.main()
