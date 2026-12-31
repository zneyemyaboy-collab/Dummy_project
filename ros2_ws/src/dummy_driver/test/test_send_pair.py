"""Pure-Python unit tests for send-time dual-camera pairing and live fusion."""

from __future__ import annotations

import ast
import base64
import json
from pathlib import Path
import sys
import unittest

_HERE = Path(__file__).resolve().parent
if (_HERE / "send_pair.py").is_file():
    if str(_HERE) not in sys.path:
        sys.path.insert(0, str(_HERE))
    import fusion
    import send_pair
else:
    from dummy_driver import fusion, send_pair

_MS = 1_000_000
_VALID_JPEG_B64 = base64.b64encode(b"\xff\xd8\xff\xe0\x00\x10JFIF\x00\xff\xd9").decode("ascii")


def _cam_rec(
    name: str,
    seq: int,
    received_ms: float,
    *,
    sent_ms: float | None = None,
    received_ns: int | None = None,
    sent_ns: int | None = None,
    jpeg_b64: str = _VALID_JPEG_B64,
) -> dict:
    recv_val = int(round(received_ms * _MS)) if received_ns is None else received_ns
    if sent_ns is not None:
        sent_val: int | None = sent_ns
    elif sent_ms is not None:
        sent_val = int(round(sent_ms * _MS))
    else:
        sent_val = None
    return {
        "name": name,
        "seq": seq,
        "received_ns": recv_val,
        "sent_ns": sent_val,
        "jpeg_b64": jpeg_b64,
    }


def _joint_rec(
    seq: int,
    received_ms: float,
    q_deg: list[float] | None = None,
    *,
    received_ns: int | None = None,
    age_ms: int = 4,
    rtt_ms: float = 3.5,
    enabled: bool = False,
    state: int = 0,
    fault: int = 0,
) -> dict:
    recv_val = int(round(received_ms * _MS)) if received_ns is None else received_ns
    return {
        "name": "joints",
        "seq": seq,
        "received_ns": recv_val,
        "q_deg": [0.0, 10.0, 20.0, 30.0, 40.0, 50.0] if q_deg is None else q_deg,
        "age_ms": age_ms,
        "rtt_ms": rtt_ms,
        "enabled": enabled,
        "state": state,
        "fault": fault,
    }


class TestSendTimePairingAndFusion(unittest.TestCase):
    def test_100ms_wireless_delay_received_basis_mismatches_while_sent_basis_matches(self) -> None:
        # Chronological arrival stream where cam_top has 5ms delay and cam_wrist has 100ms wireless delay.
        events = [
            _joint_rec(1, 80.0, [80.0, 0, 0, 0, 0, 0]),
            _joint_rec(2, 100.0, [100.0, 0, 0, 0, 0, 0]),
            _cam_rec("cam_top", 1, 105.0, sent_ms=100.0),
            _joint_rec(3, 120.0, [120.0, 0, 0, 0, 0, 0]),
            _cam_rec("cam_top", 2, 138.0, sent_ms=133.0),
            _joint_rec(4, 140.0, [140.0, 0, 0, 0, 0, 0]),
            _joint_rec(5, 160.0, [160.0, 0, 0, 0, 0, 0]),
            _cam_rec("cam_top", 3, 171.0, sent_ms=166.0),
            _joint_rec(6, 180.0, [180.0, 0, 0, 0, 0, 0]),
            _joint_rec(7, 200.0, [200.0, 0, 0, 0, 0, 0]),
            _cam_rec("cam_wrist", 1, 202.0, sent_ms=102.0),  # 100ms delay; arrives near top#4
            _cam_rec("cam_top", 4, 205.0, sent_ms=200.0),
            _joint_rec(8, 220.0, [220.0, 0, 0, 0, 0, 0]),
            _cam_rec("cam_wrist", 2, 235.0, sent_ms=135.0),  # 100ms delay; arrives near top#5
            _cam_rec("cam_top", 5, 238.0, sent_ms=233.0),
            _joint_rec(9, 240.0, [240.0, 0, 0, 0, 0, 0]),
        ]

        fuser_recv = fusion.CameraJointFuser(pair_basis="received")
        fuser_sent = fusion.CameraJointFuser(pair_basis="sent")
        mapper = fusion.RelativeRosClockMapper()
        ros_base = 1_700_000_000_000_000_000

        recv_pairs: list[fusion.FusedCameraPair] = []
        sent_pairs: list[fusion.FusedCameraPair] = []
        for ev in events:
            if not mapper.anchored:
                mapper.anchor(ev["received_ns"], ros_base)
            recv_pairs.extend(fuser_recv.push_dict(ev).fused_pairs)
            sent_pairs.extend(fuser_sent.push_dict(ev).fused_pairs)
        recv_pairs.extend(fuser_recv.flush())
        sent_pairs.extend(fuser_sent.flush())

        # Received-time pairing picks the WRONG top frames (seq 4 & 5 instead of seq 1 & 2).
        self.assertEqual(len(recv_pairs), 2)
        self.assertEqual((recv_pairs[0].pair.cam_top.seq, recv_pairs[0].pair.cam_wrist.seq), (4, 1))
        self.assertEqual((recv_pairs[1].pair.cam_top.seq, recv_pairs[1].pair.cam_wrist.seq), (5, 2))
        self.assertEqual(recv_pairs[0].send_skew_ns, 98 * _MS)
        self.assertEqual(recv_pairs[0].receive_skew_ns, 3 * _MS)

        # Send-time pairing recovers the TRUE corresponding top frames (seq 1 & 2).
        self.assertEqual(len(sent_pairs), 2)
        p0, p1 = sent_pairs
        self.assertEqual((p0.pair.cam_top.seq, p0.pair.cam_wrist.seq), (1, 1))
        self.assertEqual((p1.pair.cam_top.seq, p1.pair.cam_wrist.seq), (2, 2))

        # Joint interpolation uses sent_ns midpoint: (100 + 102) / 2 = 101ms, (133 + 135) / 2 = 134ms.
        self.assertEqual(p0.mid_ns, 101 * _MS)
        self.assertEqual(p0.reason, "ok")
        self.assertEqual(p0.interpolation_mode, "linear")
        assert p0.q_deg is not None
        self.assertAlmostEqual(p0.q_deg[0], 101.0, places=6)
        self.assertEqual(p0.left_joint_seq, 2)
        self.assertEqual(p0.right_joint_seq, 3)

        self.assertEqual(p1.mid_ns, 134 * _MS)
        self.assertEqual(p1.reason, "ok")
        assert p1.q_deg is not None
        self.assertAlmostEqual(p1.q_deg[0], 134.0, places=6)

        # Verify full metadata consistency and ROS header skew preservation.
        raw_json = p0.to_metadata_json(clock_mapper=mapper)
        self.assertNotIn(_VALID_JPEG_B64, raw_json)
        meta = json.loads(raw_json)
        self.assertEqual(meta["pairing_basis"], "sent_ns")
        self.assertEqual(meta["time_source"], "board_sent_ns_software_nearest")
        self.assertEqual(meta["pairing_mode"], "software_sent_time_nearest")
        self.assertEqual(meta["top_received_ns"], 105 * _MS)
        self.assertEqual(meta["wrist_received_ns"], 202 * _MS)
        self.assertEqual(meta["top_sent_ns"], 100 * _MS)
        self.assertEqual(meta["wrist_sent_ns"], 102 * _MS)
        self.assertEqual(meta["send_skew_ns"], 2 * _MS)
        self.assertEqual(meta["receive_skew_ns"], 97 * _MS)
        self.assertEqual(meta["skew_ns"], 2 * _MS)
        self.assertEqual(meta["signed_skew_ns"], -2 * _MS)
        self.assertEqual(meta["mid_ns"], 101 * _MS)
        self.assertEqual(meta["ros_stamp_top_ns"], mapper.map_ns(105 * _MS))
        self.assertEqual(meta["ros_stamp_wrist_ns"], mapper.map_ns(202 * _MS))
        self.assertEqual(meta["ros_stamp_mid_ns"], mapper.map_ns(101 * _MS))
        self.assertEqual(meta["ros_skew_ns"], 97 * _MS)
        self.assertEqual(meta["ros_signed_skew_ns"], -97 * _MS)
        self.assertIs(meta["hardware_synced"], False)
        self.assertIs(meta["exposure_time_available"], False)
        self.assertIs(meta["execution_allowed"], False)

    def test_200ms_wrist_lag_boundary_and_over_200ms_rejected(self) -> None:
        # Exact 200ms transport latency + 30ms skew: cam_top history retained across 230ms.
        pairer_ok = send_pair.SendTimeCameraPairer(max_skew_ms=30.0, max_transport_latency_ms=200.0)
        self.assertEqual(pairer_ok.push_dict(_cam_rec("cam_top", 1, 100.0, sent_ms=100.0)), [])
        self.assertEqual(pairer_ok.push_dict(_cam_rec("cam_top", 2, 165.0, sent_ms=165.0)), [])
        self.assertEqual(pairer_ok.push_dict(_cam_rec("cam_top", 3, 230.0, sent_ms=230.0)), [])
        self.assertEqual(pairer_ok.push_dict(_cam_rec("cam_top", 4, 330.0, sent_ms=330.0)), [])
        pairs = pairer_ok.push_dict(_cam_rec("cam_wrist", 1, 330.0, sent_ms=130.0))
        self.assertEqual(len(pairs), 1)
        self.assertEqual(pairs[0].cam_top.seq, 1)
        self.assertEqual(pairs[0].cam_wrist.seq, 1)
        self.assertEqual(pairs[0].send_skew_ns, 30 * _MS)
        self.assertEqual(pairs[0].receive_skew_ns, 230 * _MS)

        # 200ms + 1ns transport latency on cam_wrist MUST NOT pair, raw frame still accepted.
        fuser_late_w = fusion.CameraJointFuser(pair_basis="sent")
        fuser_late_w.push_dict(_cam_rec("cam_top", 1, 105.0, sent_ms=100.0))
        res_late = fuser_late_w.push_dict(
            _cam_rec("cam_wrist", 1, 0.0, received_ns=300 * _MS + 1, sent_ns=100 * _MS)
        )
        self.assertIsNotNone(res_late.accepted_frame)
        self.assertEqual(res_late.fused_pairs, [])
        self.assertEqual(fuser_late_w.flush(), [])
        stats_w = fuser_late_w.get_stats()["camera_pairer"]
        self.assertEqual(stats_w["paired_count"], 0)
        self.assertEqual(stats_w["drop_reasons"].get("transport_latency_exceeded"), 1)

        # 200ms + 1ns transport latency on cam_top MUST NOT pair either.
        fuser_late_t = fusion.CameraJointFuser(pair_basis="sent")
        res_t = fuser_late_t.push_dict(
            _cam_rec("cam_top", 1, 0.0, received_ns=300 * _MS + 1, sent_ns=100 * _MS)
        )
        self.assertIsNotNone(res_t.accepted_frame)
        fuser_late_t.push_dict(_cam_rec("cam_wrist", 1, 120.0, sent_ms=100.0))
        self.assertEqual(fuser_late_t.flush(), [])
        stats_t = fuser_late_t.get_stats()["camera_pairer"]
        self.assertEqual(stats_t["paired_count"], 0)
        self.assertEqual(stats_t["drop_reasons"].get("transport_latency_exceeded"), 1)

    def test_missing_sent_ns_never_forges_pair_or_disguises_received_ns(self) -> None:
        fuser = fusion.CameraJointFuser(pair_basis="sent")
        r_top = fuser.push_dict(_cam_rec("cam_top", 1, 105.0, sent_ms=100.0))
        self.assertIsNotNone(r_top.accepted_frame)

        # Identical received_ns, but sent_ns is None -> raw frame kept, pairing forbidden.
        r_wrist = fuser.push_dict(_cam_rec("cam_wrist", 1, 105.0, sent_ms=None))
        self.assertIsNotNone(r_wrist.accepted_frame)
        assert r_wrist.accepted_frame is not None
        self.assertIsNone(r_wrist.accepted_frame.sent_ns)
        self.assertEqual(r_wrist.accepted_frame.received_ns, 105 * _MS)
        self.assertEqual(r_wrist.fused_pairs, [])
        self.assertEqual(fuser.flush(), [])

        stats = fuser.get_stats()["camera_pairer"]
        self.assertEqual(stats["paired_count"], 0)
        self.assertEqual(stats["drop_reasons"].get("missing_sent_ns"), 1)

        # Missing sent_ns on cam_top also never pairs.
        pairer = send_pair.SendTimeCameraPairer()
        pairer.push_dict(_cam_rec("cam_top", 1, 105.0, sent_ms=None))
        pairer.push_dict(_cam_rec("cam_wrist", 1, 105.0, sent_ms=100.0))
        self.assertEqual(pairer.flush(), [])
        self.assertEqual(pairer.get_stats().drop_reasons.get("missing_sent_ns"), 1)

    def test_max_skew_30ms_boundary(self) -> None:
        # Exact 30ms passes.
        p_ok = send_pair.SendTimeCameraPairer(max_skew_ms=30.0)
        p_ok.push_dict(_cam_rec("cam_top", 1, 105.0, sent_ms=100.0))
        p_ok.push_dict(_cam_rec("cam_wrist", 1, 135.0, sent_ms=130.0))
        emitted = p_ok.flush()
        self.assertEqual(len(emitted), 1)
        self.assertEqual(emitted[0].send_skew_ns, 30 * _MS)

        # 30ms + 1ns fails with skew_exceeded.
        p_bad = send_pair.SendTimeCameraPairer(max_skew_ms=30.0)
        p_bad.push_dict(_cam_rec("cam_top", 1, 105.0, sent_ms=100.0))
        p_bad.push_dict(
            _cam_rec("cam_wrist", 1, 0.0, received_ns=135 * _MS, sent_ns=130 * _MS + 1)
        )
        self.assertEqual(p_bad.flush(), [])
        self.assertEqual(p_bad.get_stats().paired_count, 0)
        self.assertGreaterEqual(p_bad.get_stats().drop_reasons.get("skew_exceeded", 0), 1)

    def test_uniqueness_no_reuse_and_nearest_top_lookahead(self) -> None:
        # One cam_top frame cannot be reused by two nearby wrist frames.
        pairer = send_pair.SendTimeCameraPairer()
        pairer.push_dict(_cam_rec("cam_top", 1, 105.0, sent_ms=100.0))
        p1 = pairer.push_dict(_cam_rec("cam_wrist", 1, 195.0, sent_ms=95.0))
        self.assertEqual(len(p1), 1)
        self.assertEqual((p1[0].cam_top.seq, p1[0].cam_wrist.seq), (1, 1))

        p2 = pairer.push_dict(_cam_rec("cam_wrist", 2, 205.0, sent_ms=105.0))
        self.assertEqual(p2, [])
        self.assertEqual(pairer.flush(), [])
        self.assertEqual(pairer.get_stats().paired_count, 1)
        self.assertEqual(pairer.get_stats().drop_reasons.get("flush_unpaired"), 1)

        # Look-ahead waits for a closer cam_top instead of greedily pairing earlier top,
        # and drops superseded earlier top without crossing order.
        p_la = send_pair.SendTimeCameraPairer()
        self.assertEqual(p_la.push_dict(_cam_rec("cam_top", 1, 105.0, sent_ms=100.0)), [])
        # W0(118) is 18ms after T0(100); cam_top hasn't passed 118 yet so wait for T1.
        self.assertEqual(p_la.push_dict(_cam_rec("cam_wrist", 1, 125.0, sent_ms=118.0)), [])
        # T1(120) is only 2ms from W0(118) -> supersedes T0 and pairs (T1, W0).
        matched = p_la.push_dict(_cam_rec("cam_top", 2, 128.0, sent_ms=120.0))
        self.assertEqual(len(matched), 1)
        self.assertEqual((matched[0].cam_top.seq, matched[0].cam_wrist.seq), (2, 1))
        self.assertEqual(matched[0].send_skew_ns, 2 * _MS)
        self.assertEqual(p_la.get_stats().drop_reasons.get("superseded"), 1)

        # Next wrist frame W1(122) cannot reuse T1 or reach back to superseded T0.
        self.assertEqual(p_la.push_dict(_cam_rec("cam_wrist", 2, 132.0, sent_ms=122.0)), [])
        self.assertEqual(p_la.flush(), [])
        self.assertEqual(p_la.get_stats().paired_count, 1)

    def test_duplicate_out_of_order_and_non_monotonic_interception(self) -> None:
        fuser = fusion.CameraJointFuser(pair_basis="sent")
        self.assertIsNotNone(
            fuser.push_dict(_cam_rec("cam_top", 10, 105.0, sent_ms=100.0)).accepted_frame
        )

        # Duplicate seq
        r_dup = fuser.push_dict(_cam_rec("cam_top", 10, 110.0, sent_ms=105.0))
        self.assertIsNone(r_dup.accepted_frame)
        self.assertEqual(r_dup.rejected_reason, "duplicate_seq")

        # Out-of-order seq (< last_seq)
        r_ooo = fuser.push_dict(_cam_rec("cam_top", 9, 115.0, sent_ms=110.0))
        self.assertIsNone(r_ooo.accepted_frame)
        self.assertEqual(r_ooo.rejected_reason, "out_of_order_seq")

        # Non-monotonic received_ns
        r_recv = fuser.push_dict(_cam_rec("cam_top", 11, 104.0, sent_ms=101.0))
        self.assertIsNone(r_recv.accepted_frame)
        self.assertEqual(r_recv.rejected_reason, "non_monotonic_received_ns")

        # Non-monotonic sent_ns
        r_sent = fuser.push_dict(_cam_rec("cam_top", 11, 120.0, sent_ms=99.0))
        self.assertIsNone(r_sent.accepted_frame)
        self.assertEqual(r_sent.rejected_reason, "non_monotonic_sent_ns")

        # sent_ns > received_ns
        r_future = fuser.push_dict(_cam_rec("cam_top", 11, 120.0, sent_ms=125.0))
        self.assertIsNone(r_future.accepted_frame)
        self.assertEqual(r_future.rejected_reason, "sent_after_received")

        stats = fuser.get_stats()["camera_pairer"]
        self.assertEqual(stats["duplicate_dropped"], 1)
        self.assertEqual(stats["bad_data_dropped"], 4)
        self.assertEqual(stats["accepted_frames"], 1)

    def test_stream_dropout_bounded_buffers_and_eof_cleanup(self) -> None:
        # 1) cam_wrist dropout: cam_top frames expire via stale_timeout instead of growing forever.
        p_no_wrist = send_pair.SendTimeCameraPairer(max_buffer_size=32)
        for i in range(12):
            sent_ms = 100.0 + i * 50.0
            p_no_wrist.push_dict(_cam_rec("cam_top", i + 1, sent_ms + 5.0, sent_ms=sent_ms))
        stats_nw = p_no_wrist.get_stats()
        self.assertEqual(stats_nw.paired_count, 0)
        self.assertGreaterEqual(stats_nw.drop_reasons.get("stale_timeout", 0), 6)
        self.assertLessEqual(stats_nw.buffered_by_camera["cam_top"], 6)
        self.assertEqual(p_no_wrist.flush(), [])
        self.assertEqual(p_no_wrist.get_stats().buffered_by_camera, {"cam_top": 0, "cam_wrist": 0})

        # 2) cam_top dropout: pending wrist candidate resolves on timeout without unbounded wait.
        p_no_top = send_pair.SendTimeCameraPairer()
        self.assertEqual(p_no_top.push_dict(_cam_rec("cam_top", 1, 105.0, sent_ms=100.0)), [])
        self.assertEqual(p_no_top.push_dict(_cam_rec("cam_wrist", 1, 115.0, sent_ms=110.0)), [])
        # Advance clock past 110 + 10 (best_diff) + 200 (max_transport_latency) = 320ms.
        resolved = p_no_top.advance_time(321 * _MS)
        self.assertEqual(len(resolved), 1)
        self.assertEqual((resolved[0].cam_top.seq, resolved[0].cam_wrist.seq), (1, 1))

        # Additional wrist frames with no cam_top expire via stale_timeout.
        for i in range(8):
            sent_ms = 200.0 + i * 50.0
            p_no_top.push_dict(_cam_rec("cam_wrist", i + 2, sent_ms + 50.0, sent_ms=sent_ms))
        self.assertGreaterEqual(p_no_top.get_stats().drop_reasons.get("stale_timeout", 0), 4)
        self.assertEqual(p_no_top.flush(), [])
        self.assertEqual(p_no_top.get_stats().buffered_by_camera, {"cam_top": 0, "cam_wrist": 0})

        # 3) Strict max_buffer_size constraint under rapid burst.
        p_small = send_pair.SendTimeCameraPairer(max_buffer_size=3)
        for i in range(10):
            t_ms = 100.0 + i * 10.0
            p_small.push_dict(_cam_rec("cam_top", i + 1, t_ms + 2.0, sent_ms=t_ms))
            self.assertLessEqual(p_small.get_stats().buffered_by_camera["cam_top"], 3)
        self.assertGreaterEqual(p_small.get_stats().drop_reasons.get("buffer_overflow", 0), 7)
        self.assertEqual(p_small.flush(), [])
        self.assertEqual(p_small.get_stats().buffered_by_camera, {"cam_top": 0, "cam_wrist": 0})

    def test_joint_safety_gates_preserved_in_sent_mode(self) -> None:
        # 80ms gap boundary + execution_allowed=False
        f_gap = fusion.CameraJointFuser(pair_basis="sent")
        f_gap.push_dict(_joint_rec(1, 100.0, [0, 0, 0, 0, 0, 0]))
        f_gap.push_dict(_joint_rec(2, 0.0, [80, 0, 0, 0, 0, 0], received_ns=180 * _MS + 1))
        f_gap.push_dict(_cam_rec("cam_top", 1, 145.0, sent_ms=140.0))
        res_gap = f_gap.push_dict(_cam_rec("cam_wrist", 1, 240.0, sent_ms=140.0))
        self.assertEqual(len(res_gap.fused_pairs), 1)
        self.assertIsNone(res_gap.fused_pairs[0].q_deg)
        self.assertEqual(res_gap.fused_pairs[0].reason, "joint_gap_exceeded")
        self.assertIs(res_gap.fused_pairs[0].execution_allowed, False)

        # Dropped joint seq cannot be bridged
        f_seq = fusion.CameraJointFuser(pair_basis="sent")
        f_seq.push_dict(_joint_rec(1, 100.0, [0, 0, 0, 0, 0, 0]))
        f_seq.push_dict(_joint_rec(3, 140.0, [40, 0, 0, 0, 0, 0]))
        f_seq.push_dict(_cam_rec("cam_top", 1, 125.0, sent_ms=120.0))
        res_seq = f_seq.push_dict(_cam_rec("cam_wrist", 1, 220.0, sent_ms=120.0))
        self.assertEqual(res_seq.fused_pairs[0].reason, "joint_seq_gap")
        self.assertIsNone(res_seq.fused_pairs[0].q_deg)

        # Fault / stale latency (>=25ms) clears history
        f_fault = fusion.CameraJointFuser(pair_basis="sent")
        f_fault.push_dict(_joint_rec(1, 100.0, [0, 0, 0, 0, 0, 0]))
        self.assertEqual(f_fault.push_dict(_joint_rec(2, 120.0, fault=2)).rejected_reason, "joint_fault")
        f_fault.push_dict(_joint_rec(3, 140.0, [40, 0, 0, 0, 0, 0]))
        f_fault.push_dict(_cam_rec("cam_top", 1, 115.0, sent_ms=110.0))
        res_fault = f_fault.push_dict(_cam_rec("cam_wrist", 1, 210.0, sent_ms=110.0))
        self.assertEqual(res_fault.fused_pairs[0].reason, "joint_history_cleared")
        self.assertEqual(res_fault.fused_pairs[0].last_joint_reject_reason, "joint_fault")

        f_lat = fusion.CameraJointFuser(pair_basis="sent")
        f_lat.push_dict(_joint_rec(1, 100.0, [0, 0, 0, 0, 0, 0]))
        self.assertEqual(
            f_lat.push_dict(_joint_rec(2, 120.0, age_ms=20, rtt_ms=5.0)).rejected_reason,
            "joint_stale_latency",
        )

        # Enabled state transition cannot be bridged
        f_en = fusion.CameraJointFuser(pair_basis="sent")
        f_en.push_dict(_joint_rec(1, 100.0, [0, 0, 0, 0, 0, 0], enabled=True))
        f_en.push_dict(_joint_rec(2, 140.0, [40, 0, 0, 0, 0, 0], enabled=False))
        f_en.push_dict(_cam_rec("cam_top", 1, 125.0, sent_ms=120.0))
        res_en = f_en.push_dict(_cam_rec("cam_wrist", 1, 220.0, sent_ms=120.0))
        self.assertEqual(res_en.fused_pairs[0].reason, "joint_enabled_changed")
        self.assertIsNone(res_en.fused_pairs[0].q_deg)
        self.assertIs(res_en.fused_pairs[0].execution_allowed, False)

    def test_default_fuser_compatibility_and_parameter_validation(self) -> None:
        f_default = fusion.CameraJointFuser()
        self.assertEqual(f_default.pair_basis, "received")
        f_default.push_dict(_cam_rec("cam_top", 1, 100.0, sent_ms=95.0))
        res = f_default.push_dict(_cam_rec("cam_wrist", 1, 100.0, sent_ms=None))
        self.assertEqual(len(res.fused_pairs), 0)
        flushed = f_default.flush()
        self.assertEqual(len(flushed), 1)
        meta = flushed[0].to_metadata_dict()
        self.assertEqual(meta["pairing_basis"], "received_ns")
        self.assertEqual(meta["receive_skew_ns"], 0)
        self.assertIsNone(meta["send_skew_ns"])
        self.assertEqual(meta["skew_ns"], 0)

        with self.assertRaises(ValueError):
            fusion.CameraJointFuser(pair_basis="invalid")
        with self.assertRaises(ValueError):
            fusion.CameraJointFuser(pair_basis="sent", max_transport_latency_ms=-1.0)

    def test_camera_live_defaults_to_sent_and_preserves_ros_invariants(self) -> None:
        live_path = _HERE / "camera_live.py"
        if not live_path.is_file():
            live_path = _HERE.parent / "dummy_driver" / "camera_live.py"
        if not live_path.is_file():
            self.skipTest("camera_live.py not located next to test")
        src = live_path.read_text(encoding="utf-8")
        tree = ast.parse(src)

        self.assertIn('declare_parameter("pair_basis", DEFAULT_LIVE_PAIR_BASIS)', src)
        self.assertIn("DEFAULT_LIVE_PAIR_BASIS = PAIR_BASIS_SENT", src)
        self.assertIn("pair_basis=self._pair_basis", src)
        self.assertIn("self._clock_mapper.map_ns(frame.received_ns)", src)
        self.assertNotIn("self._clock_mapper.map_ns(frame.sent_ns)", src)
        self.assertIn("/dummy_observe/cam_top/image_raw/compressed", src)
        self.assertIn("/dummy_observe/cam_wrist/image_raw/compressed", src)
        self.assertIn("/dummy_observe/camera_pairs", src)
        self.assertIn("RCUTILS_LOGGING_USE_STDOUT", src)
        self.assertNotIn("create_publisher(JointState", src)
        self.assertNotIn("print(", src)

        # Verify _publish_frame exists and never references sent_ns.
        publish_fn = None
        for node in ast.walk(tree):
            if isinstance(node, ast.FunctionDef) and node.name == "_publish_frame":
                publish_fn = node
                break
        self.assertIsNotNone(publish_fn)
        assert publish_fn is not None
        publish_attrs = {
            n.attr for n in ast.walk(publish_fn) if isinstance(n, ast.Attribute)
        }
        self.assertIn("received_ns", publish_attrs)
        self.assertNotIn("sent_ns", publish_attrs)


if __name__ == "__main__":
    unittest.main()
