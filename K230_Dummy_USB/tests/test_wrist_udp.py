"""Unit tests for CamWristUdpClient reassembly, counters, stale handling, and safety guards."""

from __future__ import annotations

import socket
import struct
import threading
import time

import pytest

from tools.imitation.cameras import (
    CamWristUdpClient,
    DualCameraHub,
    _UDP_CHUNK_BYTES,
    _UDP_FRAME_TTL_S,
    _UDP_HDR_FMT,
    _UDP_MAGIC,
    _UDP_MAX_FRAME_BYTES,
    _UDP_MAX_INFLIGHT,
    _udp_seq_gap,
)


def _make_pkt(
    frame_id: int,
    b_ms: int,
    total_len: int,
    offset: int,
    payload: bytes,
    magic: bytes = _UDP_MAGIC,
) -> bytes:
    return struct.pack(_UDP_HDR_FMT, magic, frame_id, b_ms, total_len, offset) + payload


def _split_frame(frame_id: int, b_ms: int, data: bytes) -> list[bytes]:
    total = len(data)
    pkts = []
    for off in range(0, total, _UDP_CHUNK_BYTES):
        chunk = data[off:off + _UDP_CHUNK_BYTES]
        pkts.append(_make_pkt(frame_id, b_ms, total, off, chunk))
    return pkts


def _make_jpeg(size: int, tag: bytes = b"X") -> bytes:
    assert size >= 4
    body = (tag * ((size - 4) // len(tag) + 1))[: size - 4]
    return b"\xff\xd8" + body + b"\xff\xd9"


def _new_client() -> CamWristUdpClient:
    return CamWristUdpClient("127.0.0.1", 50000, session_token="a" * 32, log=lambda _: None)


def test_in_order_and_reordered_fragments():
    client = _new_client()
    inflight: dict[int, dict] = {}
    last_id = None

    # Frame 1: in-order 3 chunks
    f1 = _make_jpeg(_UDP_CHUNK_BYTES * 2 + 200, b"1")
    pkts1 = _split_frame(1, 100, f1)
    assert len(pkts1) == 3
    for i, pkt in enumerate(pkts1):
        completed, last_id = client._reassemble(pkt, 1.0 + i * 0.001, inflight, last_id)
        if i < 2:
            assert completed is None
        else:
            assert completed == (1, 100, f1)
    assert last_id == 1
    assert client.udp_reordered == 0
    assert client.udp_incomplete == 0
    assert client.udp_missing == 0

    # Frame 2: out-of-order (chunk 2, chunk 0, chunk 1) -> 2 reordered arrivals
    f2 = _make_jpeg(_UDP_CHUNK_BYTES * 2 + 300, b"2")
    pkts2 = _split_frame(2, 133, f2)
    completed, last_id = client._reassemble(pkts2[2], 2.000, inflight, last_id)
    assert completed is None
    completed, last_id = client._reassemble(pkts2[0], 2.001, inflight, last_id)
    assert completed is None
    completed, last_id = client._reassemble(pkts2[1], 2.002, inflight, last_id)
    assert completed == (2, 133, f2)
    assert last_id == 2
    assert client.udp_reordered == 2
    assert client.udp_incomplete == 0
    assert client.udp_missing == 0


def test_missing_fragment_and_eviction_counters():
    client = _new_client()
    inflight: dict[int, dict] = {}
    last_id = None

    # Frame 1 completes
    f1 = _make_jpeg(500, b"A")
    completed, last_id = client._reassemble(_split_frame(1, 10, f1)[0], 1.0, inflight, last_id)
    assert completed == (1, 10, f1)

    # Frame 2 only gets 1 of 2 chunks
    f2 = _make_jpeg(_UDP_CHUNK_BYTES + 100, b"B")
    completed, last_id = client._reassemble(_split_frame(2, 20, f2)[0], 1.01, inflight, last_id)
    assert completed is None
    assert 2 in inflight

    # Frame 3 completes -> evicts incomplete frame 2; missing gap between 1 and 3 is 1
    f3 = _make_jpeg(600, b"C")
    completed, last_id = client._reassemble(_split_frame(3, 30, f3)[0], 1.02, inflight, last_id)
    assert completed == (3, 30, f3)
    assert 2 not in inflight
    assert client.udp_incomplete == 1
    assert client.udp_missing == 1

    # Exceed _UDP_MAX_INFLIGHT -> oldest incomplete frame evicted
    for fid in range(4, 4 + _UDP_MAX_INFLIGHT + 1):
        f_partial = _make_jpeg(_UDP_CHUNK_BYTES + 50, b"P")
        client._reassemble(_split_frame(fid, fid * 10, f_partial)[0], 1.05 + fid * 0.001, inflight, last_id)
    assert len(inflight) == _UDP_MAX_INFLIGHT
    assert 4 not in inflight
    assert client.udp_incomplete == 2


def test_duplicate_fragment_and_stale_frame_id():
    client = _new_client()
    inflight: dict[int, dict] = {}
    last_id = None

    f1 = _make_jpeg(_UDP_CHUNK_BYTES + 123, b"D")
    p0, p1 = _split_frame(10, 500, f1)

    # Send p0 twice; duplicate should not count as invalid or reordered
    assert client._reassemble(p0, 1.00, inflight, last_id)[0] is None
    assert client._reassemble(p0, 1.01, inflight, last_id)[0] is None
    assert client.invalid_packets == 0
    assert client.udp_reordered == 0

    completed, last_id = client._reassemble(p1, 1.02, inflight, last_id)
    assert completed == (10, 500, f1)
    assert last_id == 10

    # Late duplicate of already-completed frame 10 -> ignored, no inflight allocation
    completed, last_id = client._reassemble(p0, 1.03, inflight, last_id)
    assert completed is None
    assert inflight == {}
    assert client.invalid_packets == 0


def test_ttl_expiry_prunes_inflight_and_counts_incomplete():
    client = _new_client()
    inflight: dict[int, dict] = {}
    last_id = None

    f1 = _make_jpeg(_UDP_CHUNK_BYTES + 50, b"T")
    client._reassemble(_split_frame(1, 100, f1)[0], 10.0, inflight, last_id)
    assert 1 in inflight

    # Idle prune after TTL
    client._prune_inflight(inflight, 10.0 + _UDP_FRAME_TTL_S + 0.01)
    assert inflight == {}
    assert client.udp_incomplete == 1


def test_strict_validation_rejects_bad_packets_without_allocating():
    client = _new_client()
    inflight: dict[int, dict] = {}
    last_id = None

    bad_packets = [
        b"short",                                                               # <= header size
        _make_pkt(1, 1, 100, 0, b"x" * 100, magic=b"BAD!"),                     # bad magic
        _make_pkt(0, 1, 100, 0, b"x" * 100),                                    # frame_id == 0
        _make_pkt(1, 1, 0, 0, b"x"),                                            # total_len == 0
        _make_pkt(1, 1, _UDP_MAX_FRAME_BYTES + 1, 0, b"x" * _UDP_CHUNK_BYTES),  # total_len > max
        _make_pkt(1, 1, 2000, 100, b"x" * _UDP_CHUNK_BYTES),                    # offset not multiple of 1400
        _make_pkt(1, 1, 2000, 2800, b"x" * 10),                                 # offset >= total_len
        _make_pkt(1, 1, 2800, 0, b"x" * 100),                                   # small non-final fragment
        _make_pkt(1, 1, 1500, 1400, b"x" * 99),                                 # truncated final fragment
        _make_pkt(1, 1, 1500, 1400, b"x" * 101),                                # oversized final fragment
    ]
    for pkt in bad_packets:
        completed, last_id = client._reassemble(pkt, 1.0, inflight, last_id)
        assert completed is None
        assert inflight == {}
    assert client.invalid_packets == len(bad_packets)

    # Boundary valid sizes: 1 byte, exact 1400 bytes, exact _UDP_MAX_FRAME_BYTES
    for fid, sz in ((1, 1), (2, _UDP_CHUNK_BYTES), (3, _UDP_MAX_FRAME_BYTES)):
        data = b"Z" * sz
        pkts = _split_frame(fid, fid * 10, data)
        completed = None
        for pkt in pkts:
            completed, last_id = client._reassemble(pkt, 2.0, inflight, last_id)
        assert completed == (fid, fid * 10, data)
    assert inflight == {}

    # Conflicting metadata for existing inflight frame
    f_ok = _make_jpeg(_UDP_CHUNK_BYTES + 100, b"M")
    p0, _ = _split_frame(20, 999, f_ok)
    client._reassemble(p0, 3.0, inflight, last_id)
    bad_meta_total = _make_pkt(20, 999, _UDP_CHUNK_BYTES + 200, _UDP_CHUNK_BYTES, b"y" * 200)
    bad_meta_bms = _make_pkt(20, 1000, _UDP_CHUNK_BYTES + 100, _UDP_CHUNK_BYTES, b"y" * 100)
    prev_invalid = client.invalid_packets
    assert client._reassemble(bad_meta_total, 3.01, inflight, last_id)[0] is None
    assert client._reassemble(bad_meta_bms, 3.02, inflight, last_id)[0] is None
    assert client.invalid_packets == prev_invalid + 2


def test_frame_id_wraparound_skips_zero():
    assert _udp_seq_gap(0xFFFFFFFF, 1) == 0
    assert _udp_seq_gap(0xFFFFFFFE, 1) == 1
    assert _udp_seq_gap(0xFFFFFFFF, 2) == 1
    assert _udp_seq_gap(0xFFFFFFFE, 2) == 2

    client = _new_client()
    inflight: dict[int, dict] = {}
    last_id = None

    for fid in (0xFFFFFFFF, 1, 3):
        data = _make_jpeg(64, b"W")
        completed, last_id = client._reassemble(_split_frame(fid, 10, data)[0], 1.0, inflight, last_id)
        assert completed == (fid, 10, data)
    # 0xFFFFFFFF -> 1 has gap 0 (0 skipped); 1 -> 3 has gap 1 (frame 2 missing)
    assert client.udp_missing == 1


def test_abnormal_stream_clears_stale_frame_and_preserves_seq_and_heartbeat():
    class _DummyClock:
        def sent_ns(self, b_ms: int, stamp: int) -> int:
            return stamp - 1_000_000

    token = "0123456789abcdef0123456789abcdef"
    srv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    srv.bind(("127.0.0.1", 0))
    srv.settimeout(2.0)
    port = srv.getsockname()[1]

    received_tokens: list[bytes] = []
    stop_srv = threading.Event()
    phase_partial = threading.Event()

    def _server():
        try:
            data, peer = srv.recvfrom(128)
            received_tokens.append(data)
            # Send frame_id=1 and frame_id=3 (missing frame 2)
            for fid in (1, 3):
                jpg = _make_jpeg(_UDP_CHUNK_BYTES + 200, bytes([65 + fid]))
                for pkt in _split_frame(fid, fid * 33, jpg):
                    srv.sendto(pkt, peer)
                time.sleep(0.02)
            phase_partial.set()
            # Keep sending only partial fragments so recv() does not time out,
            # verifying that stale _frame is still cleared after stale_s (0.55s).
            partial_jpg = _make_jpeg(_UDP_CHUNK_BYTES + 200, b"Z")
            fid = 10
            while not stop_srv.is_set():
                srv.sendto(_split_frame(fid, fid * 33, partial_jpg)[0], peer)
                fid += 1
                time.sleep(0.05)
        except OSError:
            pass

    t = threading.Thread(target=_server, daemon=True)
    t.start()
    client = CamWristUdpClient("127.0.0.1", port, session_token=token, clock=_DummyClock(), log=lambda _: None)
    try:
        client.start(wait_ready_s=2.0)
        assert phase_partial.wait(timeout=1.5)
        time.sleep(0.05)
        frame = client.latest()
        assert frame is not None
        assert frame.seq == 2  # Continuous client seq despite frame_id jumping 1 -> 3
        assert client.udp_missing == 1
        assert received_tokens and received_tokens[0] == token.encode("ascii")

        # Wait past stale_s (0.55s with clock) while receiving only partial fragments
        deadline = time.monotonic() + 1.2
        while time.monotonic() < deadline and client.latest() is not None:
            time.sleep(0.03)
        assert client.latest() is None
        assert client.fps == 0.0
    finally:
        stop_srv.set()
        client.stop()
        srv.close()
        t.join(timeout=1.0)


def test_external_ip_disables_udp():
    with pytest.raises(ValueError):
        DualCameraHub(wrist_udp=True, wrist_ip="192.168.1.50", enable_top=False, log=lambda _: None)
