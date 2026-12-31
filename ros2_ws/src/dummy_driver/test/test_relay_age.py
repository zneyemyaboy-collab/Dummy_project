"""Pure-Python offline unit tests for relay_age staleness filtering."""

from __future__ import annotations

import base64
from pathlib import Path
import sys
import unittest

_HERE = Path(__file__).resolve().parent
if (_HERE / "relay_age.py").is_file():
    if str(_HERE) not in sys.path:
        sys.path.insert(0, str(_HERE))
    import fusion
    from relay_age import (
        DEFAULT_MAX_FUTURE_JUMP_MS,
        DEFAULT_MAX_RELAY_DELAY_MS,
        RelayAgeFilter,
    )
else:
    from dummy_driver import fusion
    from dummy_driver.relay_age import (
        DEFAULT_MAX_FUTURE_JUMP_MS,
        DEFAULT_MAX_RELAY_DELAY_MS,
        RelayAgeFilter,
    )

_MS = 1_000_000
_SEC = 1_000_000_000
_VALID_JPEG_B64 = base64.b64encode(b"\xff\xd8\xff\xe0\x00\x10JFIF\x00\xff\xd9").decode("ascii")


def _cam_rec(name: str, seq: int, received_ns: int) -> dict:
    return {
        "name": name,
        "seq": seq,
        "received_ns": received_ns,
        "sent_ns": None,
        "jpeg_b64": _VALID_JPEG_B64,
    }


def _joint_rec(
    seq: int,
    received_ns: int,
    q_deg: list[float] | None = None,
) -> dict:
    return {
        "name": "joints",
        "seq": seq,
        "received_ns": received_ns,
        "q_deg": [0.0, 10.0, 20.0, 30.0, 40.0, 50.0] if q_deg is None else q_deg,
        "age_ms": 4,
        "rtt_ms": 3.5,
        "enabled": False,
        "state": 0,
        "fault": 0,
    }


class TestRelayAgeFilter(unittest.TestCase):
    def test_first_packet_always_kept_and_sets_baseline(self) -> None:
        flt = RelayAgeFilter()
        self.assertEqual(flt.max_relay_delay_ms, DEFAULT_MAX_RELAY_DELAY_MS)
        self.assertTrue(flt.enabled)

        # Arbitrary large offset between VM monotonic clock and Windows perf_counter_ns.
        host_ns = 900 * _SEC
        vm_ns = 12_345 * _SEC
        res = flt.check_record(_cam_rec("cam_top", 1, host_ns), now_ns=vm_ns)
        self.assertTrue(res.keep)
        self.assertIsNone(res.reason)
        self.assertEqual(res.extra_ms, 0.0)
        self.assertEqual(flt.min_delta_ns, vm_ns - host_ns)
        self.assertEqual(flt.dropped_count, 0)

    def test_normal_jitter_and_baseline_tightening(self) -> None:
        flt = RelayAgeFilter(max_relay_delay_ms=200.0)
        host0 = 100 * _SEC
        vm0 = 500 * _SEC

        # First packet arrives with 50ms transport latency relative to ideal.
        r0 = flt.check_record(_cam_rec("cam_top", 1, host0), now_ns=vm0 + 50 * _MS)
        self.assertTrue(r0.keep)

        # Faster packet arrives 20ms earlier relative to host clock -> tightens baseline.
        r1 = flt.check_record(
            _cam_rec("cam_wrist", 1, host0 + 30 * _MS),
            now_ns=vm0 + 60 * _MS,
        )
        self.assertTrue(r1.keep)
        self.assertEqual(r1.extra_ms, 0.0)
        self.assertEqual(flt.min_delta_ns, (vm0 + 60 * _MS) - (host0 + 30 * _MS))

        # Packet with exactly 200ms extra delay is kept.
        r2 = flt.check_record(
            _joint_rec(1, host0 + 60 * _MS),
            now_ns=vm0 + 290 * _MS,
        )
        self.assertTrue(r2.keep)
        self.assertAlmostEqual(r2.extra_ms, 200.0, places=6)
        self.assertEqual(flt.dropped_count, 0)
        self.assertAlmostEqual(flt.peak_extra_ms, 200.0, places=6)

    def test_long_backlog_dropped_and_recovers(self) -> None:
        flt = RelayAgeFilter(max_relay_delay_ms=200.0)
        host0 = 200 * _SEC
        vm0 = 800 * _SEC

        # Establish baseline.
        self.assertTrue(flt.check_record(_cam_rec("cam_top", 1, host0), now_ns=vm0).keep)

        # SSH stalls for 3 seconds, then flushes old records from 3s ago.
        stale1 = flt.check_record(
            _cam_rec("cam_top", 2, host0 + 30 * _MS),
            now_ns=vm0 + 3_030 * _MS,
        )
        self.assertFalse(stale1.keep)
        self.assertEqual(stale1.reason, "relay_delay_exceeded")
        self.assertAlmostEqual(stale1.extra_ms, 3000.0, places=3)

        stale2 = flt.check_record(
            _joint_rec(2, host0 + 500 * _MS),
            now_ns=vm0 + 3_050 * _MS,
        )
        self.assertFalse(stale2.keep)
        self.assertEqual(stale2.reason, "relay_delay_exceeded")
        self.assertAlmostEqual(stale2.extra_ms, 2550.0, places=3)

        self.assertEqual(flt.dropped_count, 2)
        self.assertAlmostEqual(flt.peak_extra_ms, 3000.0, places=3)

        # Recovery: fresh packet arrives near current VM time.
        fresh = flt.check_record(
            _cam_rec("cam_wrist", 3, host0 + 3_100 * _MS),
            now_ns=vm0 + 3_120 * _MS,
        )
        self.assertTrue(fresh.keep)
        self.assertAlmostEqual(fresh.extra_ms, 20.0, places=3)
        self.assertEqual(flt.dropped_count, 2)

    def test_future_anomaly_rejected_without_corrupting_baseline(self) -> None:
        flt = RelayAgeFilter(
            max_relay_delay_ms=200.0,
            max_future_jump_ms=DEFAULT_MAX_FUTURE_JUMP_MS,
        )
        host0 = 300 * _SEC
        vm0 = 900 * _SEC

        self.assertTrue(flt.check_record(_joint_rec(1, host0), now_ns=vm0).keep)
        baseline_before = flt.min_delta_ns

        # Timestamp jumps 15 seconds into the future (> 10s limit).
        future = flt.check_record(
            _joint_rec(2, host0 + 15 * _SEC),
            now_ns=vm0 + 20 * _MS,
        )
        self.assertFalse(future.keep)
        self.assertEqual(future.reason, "relay_future_timestamp")
        self.assertEqual(flt.min_delta_ns, baseline_before)
        self.assertEqual(flt.dropped_count, 1)

        # Subsequent normal packet is still accepted against intact baseline.
        normal = flt.check_record(
            _joint_rec(3, host0 + 40 * _MS),
            now_ns=vm0 + 50 * _MS,
        )
        self.assertTrue(normal.keep)
        self.assertAlmostEqual(normal.extra_ms, 10.0, places=3)

    def test_invalid_records_do_not_update_baseline_and_preserve_fuser_diagnostics(self) -> None:
        flt = RelayAgeFilter(max_relay_delay_ms=200.0)
        fuser = fusion.CameraJointFuser()

        bad_inputs = [
            (["not-a-dict"], "invalid_record_type"),
            ({"name": "unknown_stream", "received_ns": 100}, "unknown_stream_name"),
            ({"name": "joints", "seq": 1}, "missing_field"),
            (
                {
                    "name": "joints",
                    "seq": 1,
                    "received_ns": -5,
                    "q_deg": [0, 0, 0, 0, 0, 0],
                    "age_ms": 1,
                    "rtt_ms": 1.0,
                    "enabled": False,
                    "state": 0,
                    "fault": 0,
                },
                "invalid_received_ns",
            ),
            (
                {
                    "name": "joints",
                    "seq": 1,
                    "received_ns": True,
                    "q_deg": [0, 0, 0, 0, 0, 0],
                    "age_ms": 1,
                    "rtt_ms": 1.0,
                    "enabled": False,
                    "state": 0,
                    "fault": 0,
                },
                "invalid_received_ns",
            ),
        ]

        for rec, expected_reason in bad_inputs:
            chk = flt.check_record(rec, now_ns=1_000 * _SEC)
            self.assertTrue(chk.keep)
            self.assertIsNone(flt.min_delta_ns)
            res = fuser.push_dict(rec)
            self.assertEqual(res.rejected_reason, expected_reason)

        self.assertEqual(flt.dropped_count, 0)

    def test_dropped_joint_preserves_seq_gap_and_no_bridging(self) -> None:
        flt = RelayAgeFilter(max_relay_delay_ms=200.0)
        fuser = fusion.CameraJointFuser()
        host0 = 400 * _SEC
        vm0 = 1_000 * _SEC

        # seq 10 arrives on time.
        j10 = _joint_rec(10, host0 + 100 * _MS, [0, 0, 0, 0, 0, 0])
        self.assertTrue(flt.check_record(j10, now_ns=vm0 + 100 * _MS).keep)
        self.assertIsNotNone(fuser.push_dict(j10).accepted_joint)

        # seq 11 is delayed by 500ms -> dropped before entering fuser.
        j11 = _joint_rec(11, host0 + 120 * _MS, [20, 0, 0, 0, 0, 0])
        chk11 = flt.check_record(j11, now_ns=vm0 + 620 * _MS)
        self.assertFalse(chk11.keep)
        self.assertEqual(flt.dropped_count, 1)

        # seq 12 arrives on time.
        j12 = _joint_rec(12, host0 + 140 * _MS, [40, 0, 0, 0, 0, 0])
        self.assertTrue(flt.check_record(j12, now_ns=vm0 + 140 * _MS).keep)
        self.assertIsNotNone(fuser.push_dict(j12).accepted_joint)

        # Camera pair at 120ms falls between seq 10 and seq 12 -> MUST NOT bridge.
        c_top = _cam_rec("cam_top", 1, host0 + 120 * _MS)
        c_wrist = _cam_rec("cam_wrist", 1, host0 + 120 * _MS)
        self.assertTrue(flt.check_record(c_top, now_ns=vm0 + 120 * _MS).keep)
        self.assertTrue(flt.check_record(c_wrist, now_ns=vm0 + 120 * _MS).keep)
        fuser.push_dict(c_top)
        res = fuser.push_dict(c_wrist)

        self.assertEqual(len(res.fused_pairs), 1)
        fused = res.fused_pairs[0]
        self.assertIsNone(fused.q_deg)
        self.assertEqual(fused.reason, "joint_seq_gap")
        self.assertEqual(fused.left_joint_seq, 10)
        self.assertEqual(fused.right_joint_seq, 12)
        self.assertIs(fused.execution_allowed, False)

    def test_disabled_mode_allows_replay(self) -> None:
        flt = RelayAgeFilter(max_relay_delay_ms=0.0)
        self.assertFalse(flt.enabled)

        host0 = 100 * _SEC
        vm0 = 500 * _SEC
        self.assertTrue(flt.check_record(_cam_rec("cam_top", 1, host0), now_ns=vm0).keep)
        # Even 30 seconds late is kept when disabled.
        self.assertTrue(
            flt.check_record(_cam_rec("cam_top", 2, host0 + 10 * _MS), now_ns=vm0 + 30 * _SEC).keep
        )
        self.assertEqual(flt.dropped_count, 0)
        self.assertEqual(flt.peak_extra_ms, 0.0)
        self.assertEqual(flt.get_stats(), {"relay_dropped": 0, "relay_peak_extra_ms": 0.0})

    def test_invalid_params_rejected(self) -> None:
        for bad in (-1.0, float("nan"), float("inf"), True, "200"):
            with self.assertRaises(ValueError):
                RelayAgeFilter(max_relay_delay_ms=bad)  # type: ignore[arg-type]


if __name__ == "__main__":
    unittest.main()
