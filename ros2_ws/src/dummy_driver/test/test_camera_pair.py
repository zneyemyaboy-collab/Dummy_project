"""Unit tests for pure-Python dual-camera validation and nearest-neighbor pairing."""

from __future__ import annotations

import base64
import json
from pathlib import Path
import sys
from typing import Any, Optional

import pytest

_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from dummy_driver import camera_pair as cp  # noqa: E402

_MS = 1_000_000
VALID_JPEG_BYTES = b"\xff\xd8\xff\xe0\x00\x10JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00\xff\xd9"
VALID_JPEG_B64 = base64.b64encode(VALID_JPEG_BYTES).decode("ascii")
MINIMAL_JPEG_B64 = base64.b64encode(b"\xff\xd8\xff\xd9").decode("ascii")


def make_record(
    name: str,
    seq: int,
    received_ms: float,
    *,
    sent_ms: Optional[float] = None,
    include_sent: bool = True,
    jpeg_b64: str = VALID_JPEG_B64,
) -> dict[str, Any]:
    rec: dict[str, Any] = {
        "name": name,
        "seq": seq,
        "received_ns": int(round(received_ms * _MS)),
        "jpeg_b64": jpeg_b64,
    }
    if include_sent:
        rec["sent_ns"] = None if sent_ms is None else int(round(sent_ms * _MS))
    return rec


def assert_conservation(pairer: cp.DualCameraPairer) -> cp.PairerStats:
    stats = pairer.get_stats()
    buffered = sum(stats.buffered_by_camera.values())
    assert stats.total_inputs == (
        stats.accepted_frames + stats.duplicate_dropped + stats.bad_data_dropped
    )
    assert stats.accepted_frames == (
        2 * stats.paired_count + stats.expired_dropped + buffered
    )
    return stats


def test_pure_python_no_ros_imports() -> None:
    forbidden = {"rclpy", "sensor_msgs", "std_msgs", "builtin_interfaces"}
    source = Path(cp.__file__).read_text(encoding="utf-8")
    for mod in forbidden:
        assert f"import {mod}" not in source
        assert f"from {mod}" not in source


def test_parse_valid_frames_and_optional_sent_ns() -> None:
    f_with_sent = cp.parse_frame_dict(
        make_record("cam_top", 1, 100.0, sent_ms=85.5, jpeg_b64=VALID_JPEG_B64)
    )
    assert f_with_sent.name == cp.CAMERA_TOP
    assert f_with_sent.seq == 1
    assert f_with_sent.received_ns == 100 * _MS
    assert f_with_sent.sent_ns == int(85.5 * _MS)
    assert f_with_sent.transport_latency_ns == int(14.5 * _MS)
    assert f_with_sent.transport_latency_ms == pytest.approx(14.5)
    assert f_with_sent.jpeg_bytes == VALID_JPEG_BYTES

    f_null_sent = cp.parse_frame_dict(
        make_record("cam_wrist", 2, 105.0, sent_ms=None, jpeg_b64=MINIMAL_JPEG_B64)
    )
    assert f_null_sent.sent_ns is None
    assert f_null_sent.transport_latency_ns is None
    assert f_null_sent.transport_latency_ms is None

    f_omitted_sent = cp.parse_frame_dict(
        make_record("cam_wrist", 3, 110.0, include_sent=False)
    )
    assert f_omitted_sent.sent_ns is None
    assert f_omitted_sent.transport_latency_ns is None


@pytest.mark.parametrize(
    "bad_input",
    [
        "",
        "   ",
        "{not valid json",
        "[]",
        '"just a string"',
        "123",
        json.dumps({"name": "cam_left", "seq": 1, "received_ns": 1000, "jpeg_b64": VALID_JPEG_B64}),
        json.dumps({"name": "cam_top", "seq": -1, "received_ns": 1000, "jpeg_b64": VALID_JPEG_B64}),
        json.dumps({"name": "cam_top", "seq": True, "received_ns": 1000, "jpeg_b64": VALID_JPEG_B64}),
        json.dumps({"name": "cam_top", "seq": 1.5, "received_ns": 1000, "jpeg_b64": VALID_JPEG_B64}),
        json.dumps({"name": "cam_top", "seq": 1, "received_ns": -5, "jpeg_b64": VALID_JPEG_B64}),
        json.dumps({"name": "cam_top", "seq": 1, "received_ns": False, "jpeg_b64": VALID_JPEG_B64}),
        json.dumps(
            {
                "name": "cam_top",
                "seq": 1,
                "received_ns": 1000,
                "sent_ns": 1001,
                "jpeg_b64": VALID_JPEG_B64,
            }
        ),
        json.dumps(
            {
                "name": "cam_top",
                "seq": 1,
                "received_ns": 1000,
                "sent_ns": -1,
                "jpeg_b64": VALID_JPEG_B64,
            }
        ),
        json.dumps(
            {
                "name": "cam_top",
                "seq": 1,
                "received_ns": 1000,
                "sent_ns": True,
                "jpeg_b64": VALID_JPEG_B64,
            }
        ),
        json.dumps({"name": "cam_top", "seq": 1, "received_ns": 1000}),
        json.dumps({"name": "cam_top", "seq": 1, "received_ns": 1000, "jpeg_b64": ""}),
        json.dumps({"name": "cam_top", "seq": 1, "received_ns": 1000, "jpeg_b64": "!!!bad_b64!!!"}),
        json.dumps(
            {
                "name": "cam_top",
                "seq": 1,
                "received_ns": 1000,
                "jpeg_b64": base64.b64encode(b"not a jpeg").decode("ascii"),
            }
        ),
        json.dumps(
            {
                "name": "cam_top",
                "seq": 1,
                "received_ns": 1000,
                "jpeg_b64": base64.b64encode(b"\xff\xd8\xff\xe0\x00\x10truncated").decode("ascii"),
            }
        ),
    ],
)
def test_bad_data_rejected_safely(bad_input: str) -> None:
    pairer = cp.DualCameraPairer()
    assert pairer.push_line(bad_input) == []
    stats = assert_conservation(pairer)
    assert stats.bad_data_dropped == 1
    assert stats.accepted_frames == 0
    assert stats.buffered_by_camera == {cp.CAMERA_TOP: 0, cp.CAMERA_WRIST: 0}
    assert len(pairer.recent_drops) == 1


def test_lookahead_avoids_greedy_first_match_top_first() -> None:
    pairer = cp.DualCameraPairer(max_skew_ms=30.0)

    # top@0 and wrist@25 are within 30ms, but pairer must wait for next top frame.
    assert pairer.push_dict(make_record("cam_top", 0, 0.0)) == []
    assert pairer.push_dict(make_record("cam_wrist", 0, 25.0)) == []

    # top@26 is much closer (1ms) to wrist@25 than top@0 (25ms); top@0 is dropped.
    assert pairer.push_dict(make_record("cam_top", 1, 26.0)) == []
    assert pairer.get_stats().drop_reasons.get("superseded") == 1

    # wrist@60 confirms wrist@25 is the closest wrist frame for top@26.
    pairs = pairer.push_dict(make_record("cam_wrist", 1, 60.0))
    assert len(pairs) == 1
    pair = pairs[0]
    assert pair.cam_top.seq == 1
    assert pair.cam_wrist.seq == 0
    assert pair.skew_ns == 1 * _MS
    assert pair.signed_skew_ns == 1 * _MS

    assert pairer.flush() == []
    stats = assert_conservation(pairer)
    assert stats.paired_count == 1
    assert stats.expired_dropped == 2  # top@0 superseded + wrist@60 flush_unpaired


def test_lookahead_avoids_greedy_first_match_wrist_first() -> None:
    pairer = cp.DualCameraPairer(max_skew_ms=30.0)

    assert pairer.push_dict(make_record("cam_wrist", 0, 0.0)) == []
    assert pairer.push_dict(make_record("cam_top", 0, 25.0)) == []
    assert pairer.push_dict(make_record("cam_wrist", 1, 27.0)) == []

    pairs = pairer.push_dict(make_record("cam_top", 1, 60.0))
    assert len(pairs) == 1
    assert pairs[0].cam_top.seq == 0
    assert pairs[0].cam_wrist.seq == 1
    assert pairs[0].skew_ns == 2 * _MS
    assert pairs[0].signed_skew_ns == -2 * _MS


def test_phase_shifted_30fps_stream_locks_onto_nearest_pairs() -> None:
    pairer = cp.DualCameraPairer(max_skew_ms=30.0)
    events = [
        ("cam_top", 0, 0.0),
        ("cam_wrist", 0, 25.0),
        ("cam_top", 1, 33.0),
        ("cam_wrist", 1, 58.0),
        ("cam_top", 2, 66.0),
        ("cam_wrist", 2, 91.0),
        ("cam_top", 3, 99.0),
        ("cam_wrist", 3, 124.0),
    ]
    pairs: list[cp.CameraPair] = []
    for name, seq, t_ms in events:
        pairs.extend(pairer.push_dict(make_record(name, seq, t_ms)))
    pairs.extend(pairer.flush())

    assert [(p.cam_top.seq, p.cam_wrist.seq) for p in pairs] == [(1, 0), (2, 1), (3, 2)]
    assert all(p.skew_ns == 8 * _MS for p in pairs)
    stats = assert_conservation(pairer)
    assert stats.paired_count == 3
    assert stats.expired_dropped == 2  # top@0 superseded + wrist@3 flush_unpaired


def test_tie_prefers_earlier_frame_and_preserves_later_for_next_match() -> None:
    pairer = cp.DualCameraPairer(max_skew_ms=30.0)

    assert pairer.push_dict(make_record("cam_top", 0, 0.0)) == []
    assert pairer.push_dict(make_record("cam_wrist", 0, 10.0)) == []
    # top@20 ties top@0 (both 10ms from wrist@10) -> emit (top@0, wrist@10) and keep top@20.
    pairs = pairer.push_dict(make_record("cam_top", 1, 20.0))
    assert len(pairs) == 1
    assert (pairs[0].cam_top.seq, pairs[0].cam_wrist.seq) == (0, 0)
    assert pairs[0].skew_ns == 10 * _MS

    assert pairer.push_dict(make_record("cam_wrist", 1, 25.0)) == []
    tail = pairer.flush()
    assert len(tail) == 1
    assert (tail[0].cam_top.seq, tail[0].cam_wrist.seq) == (1, 1)
    assert tail[0].skew_ns == 5 * _MS


def test_exact_zero_skew_emits_immediately() -> None:
    pairer = cp.DualCameraPairer(max_skew_ms=30.0)
    assert pairer.push_dict(make_record("cam_top", 0, 50.0)) == []
    pairs = pairer.push_dict(make_record("cam_wrist", 0, 50.0))
    assert len(pairs) == 1
    assert pairs[0].skew_ns == 0
    assert_conservation(pairer)


def test_threshold_exact_boundary_and_custom_config() -> None:
    # Default threshold is 30ms: exactly 30_000_000 ns passes, 30_000_001 ns fails.
    p_exact = cp.DualCameraPairer()
    assert p_exact.max_skew_ms == pytest.approx(30.0)
    p_exact.push_dict(make_record("cam_top", 0, 100.0))
    p_exact.push_dict(make_record("cam_wrist", 0, 130.0))
    pairs = p_exact.flush()
    assert len(pairs) == 1
    assert pairs[0].skew_ns == 30 * _MS

    p_over = cp.DualCameraPairer()
    p_over.push_dict(
        {
            "name": "cam_top",
            "seq": 0,
            "received_ns": 100 * _MS,
            "sent_ns": None,
            "jpeg_b64": VALID_JPEG_B64,
        }
    )
    p_over.push_dict(
        {
            "name": "cam_wrist",
            "seq": 0,
            "received_ns": 130 * _MS + 1,
            "sent_ns": None,
            "jpeg_b64": VALID_JPEG_B64,
        }
    )
    assert p_over.flush() == []
    stats = assert_conservation(p_over)
    assert stats.paired_count == 0
    assert stats.drop_reasons.get("skew_exceeded") == 1

    # Custom threshold 10ms rejects 15ms skew.
    p_tight = cp.DualCameraPairer(max_skew_ms=10.0)
    p_tight.push_dict(make_record("cam_top", 0, 10.0))
    p_tight.push_dict(make_record("cam_wrist", 0, 25.0))
    assert p_tight.flush() == []
    assert p_tight.get_stats().paired_count == 0

    with pytest.raises(ValueError):
        cp.DualCameraPairer(max_skew_ms=-1.0)
    with pytest.raises(ValueError):
        cp.DualCameraPairer(max_buffer_size=1)
    with pytest.raises(ValueError):
        cp.DualCameraPairer(max_skew_ms=50.0, stale_timeout_ms=20.0)


def test_pairing_uses_only_received_ns_not_sent_ns() -> None:
    # Case A: received_ns differs by 5ms (<=30ms), sent_ns differs by 60ms -> MUST pair.
    p_a = cp.DualCameraPairer(max_skew_ms=30.0)
    p_a.push_dict(make_record("cam_top", 0, 100.0, sent_ms=40.0))
    p_a.push_dict(make_record("cam_wrist", 0, 105.0, sent_ms=100.0))
    pairs_a = p_a.flush()
    assert len(pairs_a) == 1
    assert pairs_a[0].skew_ns == 5 * _MS
    assert pairs_a[0].cam_top.transport_latency_ns == 60 * _MS
    assert pairs_a[0].cam_wrist.transport_latency_ns == 5 * _MS

    # Case B: sent_ns identical (50ms), received_ns differs by 40ms (>30ms) -> MUST NOT pair.
    p_b = cp.DualCameraPairer(max_skew_ms=30.0)
    p_b.push_dict(make_record("cam_top", 0, 60.0, sent_ms=50.0))
    p_b.push_dict(make_record("cam_wrist", 0, 100.0, sent_ms=50.0))
    assert p_b.flush() == []
    assert p_b.get_stats().paired_count == 0


def test_duplicate_out_of_order_and_no_frame_reuse() -> None:
    pairer = cp.DualCameraPairer(max_skew_ms=30.0)
    pairs: list[cp.CameraPair] = []

    pairs.extend(pairer.push_dict(make_record("cam_top", 10, 100.0)))
    # Immediate duplicate seq -> rejected as duplicate
    pairs.extend(pairer.push_dict(make_record("cam_top", 10, 101.0)))
    # Out-of-order seq (< last_seq and unseen) -> rejected as bad data
    pairs.extend(pairer.push_dict(make_record("cam_top", 8, 102.0)))
    # Non-monotonic received_ns -> rejected as bad data
    pairs.extend(pairer.push_dict(make_record("cam_top", 11, 99.0)))

    pairs.extend(pairer.push_dict(make_record("cam_wrist", 20, 105.0)))
    pairs.extend(pairer.push_dict(make_record("cam_top", 11, 133.0)))
    # Delayed duplicate of earlier accepted seq=10 -> rejected as duplicate
    pairs.extend(pairer.push_dict(make_record("cam_top", 10, 134.0)))
    pairs.extend(pairer.push_dict(make_record("cam_wrist", 21, 135.0)))
    pairs.extend(pairer.flush())

    assert len(pairs) == 2
    top_seqs = [p.cam_top.seq for p in pairs]
    wrist_seqs = [p.cam_wrist.seq for p in pairs]
    assert top_seqs == [10, 11]
    assert wrist_seqs == [20, 21]
    assert len(set(top_seqs)) == len(top_seqs)
    assert len(set(wrist_seqs)) == len(wrist_seqs)

    stats = assert_conservation(pairer)
    assert stats.duplicate_dropped == 2
    assert stats.bad_data_dropped == 2
    assert stats.drop_reasons.get("duplicate_seq") == 2
    assert stats.drop_reasons.get("out_of_order_seq") == 1
    assert stats.drop_reasons.get("non_monotonic_received_ns") == 1


def test_disconnect_timeout_and_bounded_buffers_never_accumulate() -> None:
    # Single-camera disconnect: cam_top streams 100 frames, cam_wrist is silent.
    pairer = cp.DualCameraPairer(max_skew_ms=30.0, max_buffer_size=4, stale_timeout_ms=100.0)
    for seq in range(100):
        assert pairer.push_dict(make_record("cam_top", seq, seq * 33.0)) == []
        stats = pairer.get_stats()
        assert stats.buffered_by_camera[cp.CAMERA_TOP] <= 4
        assert stats.buffered_by_camera[cp.CAMERA_WRIST] == 0

    stats = assert_conservation(pairer)
    assert stats.paired_count == 0
    assert stats.expired_dropped >= 96
    assert stats.drop_reasons.get("stale_timeout", 0) > 0

    # Fast burst within 1ms hits max_buffer_size cap immediately.
    burst_pairer = cp.DualCameraPairer(
        max_skew_ms=30.0, max_buffer_size=3, stale_timeout_ms=500.0
    )
    for seq in range(20):
        burst_pairer.push_dict(make_record("cam_wrist", seq, seq * 0.1))
        assert burst_pairer.get_stats().buffered_by_camera[cp.CAMERA_WRIST] <= 3

    burst_stats = assert_conservation(burst_pairer)
    assert burst_stats.drop_reasons.get("buffer_overflow") == 17


def test_waiting_pair_resolves_on_stall_or_advance_time() -> None:
    pairer = cp.DualCameraPairer(max_skew_ms=30.0, stale_timeout_ms=100.0)
    assert pairer.push_dict(make_record("cam_top", 0, 0.0)) == []
    assert pairer.push_dict(make_record("cam_wrist", 0, 20.0)) == []

    # Still within stale_timeout_ms -> keep waiting for possible closer cam_top frame.
    assert pairer.advance_time(110 * _MS) == []

    # Past stale_timeout_ms since later frame (20ms + 100ms = 120ms) -> emit waiting pair.
    pairs = pairer.advance_time(121 * _MS)
    assert len(pairs) == 1
    assert (pairs[0].cam_top.seq, pairs[0].cam_wrist.seq) == (0, 0)
    assert_conservation(pairer)


def test_metadata_records_provenance_and_not_hardware_synced() -> None:
    pairer = cp.DualCameraPairer(max_skew_ms=30.0)
    pairer.push_dict(make_record("cam_top", 7, 200.0, sent_ms=190.0))
    pairer.push_dict(make_record("cam_wrist", 9, 204.0, sent_ms=None))
    pairs = pairer.flush()
    assert len(pairs) == 1

    meta = pairs[0].to_metadata_dict(stats=pairer.get_stats().to_dict())
    assert meta["pair_index"] == 0
    assert meta["time_source"] == cp.TIME_SOURCE_HOST_RECEIVED_NEAREST
    assert meta["pairing_basis"] == "received_ns"
    assert meta["hardware_synced"] is False
    assert "not_exposure" in meta["sent_time_note"]
    assert meta["skew_ns"] == 4 * _MS
    assert meta["signed_skew_ns"] == -4 * _MS
    assert meta["cam_top"]["seq"] == 7
    assert meta["cam_top"]["received_ns"] == 200 * _MS
    assert meta["cam_top"]["sent_ns"] == 190 * _MS
    assert meta["cam_top"]["transport_latency_ns"] == 10 * _MS
    assert meta["cam_wrist"]["seq"] == 9
    assert meta["cam_wrist"]["sent_ns"] is None
    assert meta["cam_wrist"]["transport_latency_ns"] is None
    assert meta["stats"]["paired_count"] == 1
    # Must be JSON-serializable without raw JPEG bytes.
    encoded = json.dumps(meta)
    assert "jpeg_b64" not in encoded


def test_pair_jsonl_file_end_to_end(tmp_path: Path) -> None:
    jsonl_path = tmp_path / "dual_cam.jsonl"
    lines = [
        json.dumps(make_record("cam_top", 0, 0.0, sent_ms=None)),
        "not-json-garbage",
        json.dumps(make_record("cam_wrist", 0, 22.0, sent_ms=15.0)),
        json.dumps(make_record("cam_top", 1, 24.0, sent_ms=20.0)),
        json.dumps(make_record("cam_top", 1, 25.0, sent_ms=21.0)),  # duplicate
        "",
        json.dumps(make_record("cam_wrist", 1, 56.0, sent_ms=50.0)),
        json.dumps(make_record("cam_top", 2, 58.0, sent_ms=52.0)),
    ]
    jsonl_path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    pairs, stats = cp.pair_jsonl_file(jsonl_path, max_skew_ms=30.0)
    assert [(p.cam_top.seq, p.cam_wrist.seq) for p in pairs] == [(1, 0), (2, 1)]
    assert [p.skew_ns for p in pairs] == [2 * _MS, 2 * _MS]
    assert stats.paired_count == 2
    assert stats.bad_data_dropped == 1
    assert stats.duplicate_dropped == 1
    assert stats.expired_dropped == 1  # top@0 superseded
    assert stats.buffered_by_camera == {cp.CAMERA_TOP: 0, cp.CAMERA_WRIST: 0}

    with pytest.raises(FileNotFoundError):
        cp.pair_jsonl_file(tmp_path / "missing.jsonl")
