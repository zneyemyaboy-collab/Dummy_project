"""Offline unit tests for live_feed.py using injected fake hardware."""

from __future__ import annotations

import base64
from dataclasses import dataclass
import io
import json
from pathlib import Path
import threading
import time
import unittest
from unittest import mock
from typing import Any

import live_feed


VALID_PORTS = {
    "cam_wrist_repl": "COM11",
    "cam_wrist_ctrl": "COM12",
    "cam_top_ctrl": "COM13",
    "cam_top_otg": "COM14",
}


class FakeClock:
    def __init__(self, start_ns: int = 1_000_000_000) -> None:
        self.now_ns = start_ns

    def clock_ns(self) -> int:
        return self.now_ns

    def sleep(self, dt: float) -> None:
        self.now_ns += max(1, int(round(dt * 1_000_000_000)))


@dataclass
class FakeFrame:
    name: str
    seq: int
    jpeg: bytes
    received_ns: int
    sent_ns: int | None = None


@dataclass
class FakeSnapshot:
    flags: int = 0
    tick: int | None = 1000
    state: int = 0
    fault: int = 0
    age_ms: int | float = 1
    q: tuple[float, ...] = (0.0, 10.0, -20.0, 5.0, 0.0, 15.0)


class FakeCameraClient:
    def __init__(self, frames: list[FakeFrame | None]) -> None:
        self._frames = list(frames)
        self._idx = 0

    def latest(self) -> FakeFrame | None:
        if not self._frames:
            return None
        if self._idx < len(self._frames):
            item = self._frames[self._idx]
            self._idx += 1
            return item
        return self._frames[-1]


class FakeHub:
    def __init__(
        self,
        top_frames: list[FakeFrame | None],
        wrist_frames: list[FakeFrame | None],
        *,
        start_error: Exception | None = None,
        stop_error: Exception | None = None,
    ) -> None:
        self.top_client = FakeCameraClient(top_frames)
        self.wrist_client = FakeCameraClient(wrist_frames)
        self._start_error = start_error
        self._stop_error = stop_error
        self.started = 0
        self.stop_calls: list[bool] = []

    def start(self) -> None:
        self.started += 1
        if self._start_error is not None:
            raise self._start_error

    def stop(self, *, stop_wrist_board: bool = False) -> None:
        self.stop_calls.append(stop_wrist_board)
        if self._stop_error is not None:
            raise self._stop_error


class FakeArmDevice:
    def __init__(
        self,
        snapshots: list[FakeSnapshot],
        *,
        power_val: int = 0,
        rtt_ms: float = 0.7,
        auto_advance_tick: bool = True,
        rtt_sequence: list[float] | None = None,
    ) -> None:
        self._snapshots = list(snapshots)
        self._idx = 0
        self._call_num = 0
        self._power_val = power_val
        self.rtt_ms = rtt_ms
        self._auto_advance_tick = auto_advance_tick
        self._rtt_sequence = list(rtt_sequence) if rtt_sequence is not None else None
        self.entered = 0
        self.exited = 0
        self.calls: list[str] = []

    def __enter__(self) -> "FakeArmDevice":
        self.entered += 1
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> bool:
        self.exited += 1
        return False

    def power(self) -> int:
        self.calls.append("power")
        return self._power_val

    def snapshot(self) -> FakeSnapshot:
        self.calls.append("snapshot")
        if self._rtt_sequence is not None:
            r_idx = min(self._call_num, len(self._rtt_sequence) - 1)
            self.rtt_ms = self._rtt_sequence[r_idx]
        if self._idx < len(self._snapshots):
            snap = self._snapshots[self._idx]
            self._idx += 1
        else:
            snap = self._snapshots[-1]
        call_num = self._call_num
        self._call_num += 1
        if self._auto_advance_tick and snap.tick is not None:
            return FakeSnapshot(
                flags=snap.flags,
                tick=(snap.tick + call_num * 33_000) & 0xFFFFFFFF,
                state=snap.state,
                fault=snap.fault,
                age_ms=snap.age_ms,
                q=snap.q,
            )
        return snap


class BlockingStream:
    def __init__(self, first_write_started: threading.Event, release_writes: threading.Event) -> None:
        self._started = first_write_started
        self._release = release_writes
        self.lines: list[str] = []

    def write(self, data: str) -> int:
        if not self._started.is_set():
            self._started.set()
            self._release.wait(timeout=2.0)
        self.lines.append(data)
        return len(data)

    def flush(self) -> None:
        pass


class BrokenStream:
    def __init__(self, fail_after: int = 1) -> None:
        self._fail_after = fail_after
        self.count = 0

    def write(self, data: str) -> int:
        self.count += 1
        if self.count > self._fail_after:
            raise BrokenPipeError("consumer disconnected")
        return len(data)

    def flush(self) -> None:
        pass


def _make_seq_frames(name: str, count: int, base_ns: int, *, sent_none: bool = False) -> list[FakeFrame]:
    return [
        FakeFrame(
            name=name,
            seq=i + 1,
            jpeg=f"{name}-{i + 1}".encode("ascii"),
            received_ns=base_ns + i * 33_000_000,
            sent_ns=None if sent_none else base_ns + i * 33_000_000 - 1_000_000,
        )
        for i in range(count)
    ]


class LiveFeedTests(unittest.TestCase):
    def test_project_paths_and_root(self) -> None:
        resolved = Path(live_feed.__file__).resolve()
        expected_root = resolved.parents[2] if len(resolved.parents) > 2 else resolved.parent
        self.assertEqual(live_feed.ROOT, expected_root)
        fake_sys_path: list[str] = []
        with mock.patch.object(live_feed.sys, "path", fake_sys_path):
            p_cam, p_arm = live_feed.ensure_project_paths()
        self.assertEqual(p_cam, live_feed.ROOT / "K230_Dummy_USB")
        self.assertEqual(p_arm, live_feed.ROOT / "ros2_ws" / "src" / "dummy_driver")
        self.assertIn(str(p_cam), fake_sys_path)
        self.assertIn(str(p_arm), fake_sys_path)

    def test_default_cli_does_not_touch_hardware(self) -> None:
        called = False

        def fail_call() -> Any:
            nonlocal called
            called = True
            raise AssertionError("hardware must not be called without --live")

        deps = live_feed.HardwareDeps(fail_call, fail_call, fail_call)
        out, err = io.StringIO(), io.StringIO()
        rc = live_feed.main([], deps=deps, stdout=out, stderr=err)
        self.assertEqual(rc, 0)
        self.assertFalse(called)
        self.assertEqual(out.getvalue(), "")
        summary = json.loads(err.getvalue().strip())
        self.assertTrue(summary["dry_run"])
        self.assertEqual(summary["error"], "none")

    def test_invalid_bounds_rejected_without_hardware_calls(self) -> None:
        called = False

        def fail_call() -> Any:
            nonlocal called
            called = True
            raise AssertionError("should not call hardware")

        deps = live_feed.HardwareDeps(fail_call, fail_call, fail_call)
        for argv in (
            ["--live", "--seconds", "61"],
            ["--live", "--seconds", "0"],
            ["--live", "--seconds", "-1"],
            ["--live", "--joint-hz", "19"],
            ["--live", "--joint-hz", "41"],
        ):
            out, err = io.StringIO(), io.StringIO()
            rc = live_feed.main(argv, deps=deps, stdout=out, stderr=err)
            self.assertEqual(rc, 1)
            self.assertFalse(called)
            self.assertEqual(json.loads(err.getvalue())["error"], "invalid_args")

    def test_port_validation_missing_duplicate_and_non_unique(self) -> None:
        bad_cases = [
            {"cam_wrist_repl": "COM1", "cam_wrist_ctrl": "COM2", "cam_top_ctrl": "COM3"},
            {**VALID_PORTS, "cam_top_otg": ""},
            {**VALID_PORTS, "cam_top_otg": "COM11"},
            {**VALID_PORTS, "cam_top_otg": ["COM14", "COM15"]},
            {**VALID_PORTS, "cam_top_otg": []},
        ]
        for ports in bad_cases:
            self.assertFalse(live_feed.validate_hardware_ports(ports))
            arm = FakeArmDevice([FakeSnapshot()])
            hub = FakeHub([], [])
            deps = live_feed.HardwareDeps(lambda: ports, lambda: hub, lambda: arm)
            err = io.StringIO()
            stats = live_feed.run_live_feed(seconds=1.0, deps=deps, stdout=io.StringIO(), stderr=err)
            self.assertEqual(stats.error, "port_check_failed")
            self.assertEqual(arm.entered, 0)
            self.assertEqual(hub.started, 0)

    def test_normal_live_capture_jsonl_schema_dedup_and_cleanup(self) -> None:
        clk = FakeClock(start_ns=5_000_000_000)
        f1 = FakeFrame("top_raw", 1, b"\xff\xd8top1", received_ns=9_000_000_001, sent_ns=8_999_000_001)
        f2 = FakeFrame("top_raw", 2, b"\xff\xd8top2", received_ns=9_033_000_001, sent_ns=8_999_500_001)
        w1 = FakeFrame("wrist_raw", 10, b"\xff\xd8w1", received_ns=9_010_000_002, sent_ns=None)
        # Repeat seq=1 and seq=10 to verify strict seq deduplication.
        hub = FakeHub([f1, f1, f2], [w1, w1])
        arm = FakeArmDevice([FakeSnapshot()])
        deps = live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub, lambda: arm)
        out, err = io.StringIO(), io.StringIO()

        rc = live_feed.main(
            ["--live", "--seconds", "0.2", "--joint-hz", "30"],
            deps=deps,
            stdout=out,
            stderr=err,
            clock_ns=clk.clock_ns,
            sleep_fn=clk.sleep,
        )
        self.assertEqual(rc, 0)
        self.assertEqual(hub.started, 1)
        self.assertEqual(hub.stop_calls, [True])
        self.assertEqual(arm.entered, 1)
        self.assertEqual(arm.exited, 1)
        self.assertTrue(set(arm.calls) <= {"power", "snapshot"})

        records = [json.loads(line) for line in out.getvalue().splitlines()]
        top_recs = [r for r in records if r["name"] == "cam_top"]
        wrist_recs = [r for r in records if r["name"] == "cam_wrist"]
        joint_recs = [r for r in records if r["name"] == "joints"]

        self.assertEqual([r["seq"] for r in top_recs], [1, 2])
        self.assertEqual(top_recs[0]["received_ns"], 9_000_000_001)
        self.assertEqual(top_recs[0]["sent_ns"], 8_999_000_001)
        self.assertEqual(base64.b64decode(top_recs[0]["jpeg_b64"]), b"\xff\xd8top1")

        self.assertEqual([r["seq"] for r in wrist_recs], [10])
        self.assertEqual(wrist_recs[0]["received_ns"], 9_010_000_002)
        self.assertIsNone(wrist_recs[0]["sent_ns"])

        # 0.2s at 30Hz -> ~6 samples (within 20..40Hz bounds: 4..8)
        self.assertGreaterEqual(len(joint_recs), 5)
        self.assertLessEqual(len(joint_recs), 7)
        self.assertEqual([r["seq"] for r in joint_recs], list(range(1, len(joint_recs) + 1)))
        first_j = joint_recs[0]
        self.assertEqual(
            set(first_j.keys()),
            {"name", "seq", "received_ns", "q_deg", "age_ms", "rtt_ms", "enabled", "state", "fault"},
        )
        self.assertFalse(first_j["enabled"])
        self.assertIs(type(first_j["age_ms"]), int)
        self.assertGreaterEqual(first_j["age_ms"], 0)
        self.assertEqual(first_j["q_deg"], [0.0, 10.0, -20.0, 5.0, 0.0, 15.0])

    def test_arm_precheck_protections(self) -> None:
        clk = FakeClock()
        # 1. Not awake (power != 0)
        arm = FakeArmDevice([FakeSnapshot()], power_val=1)
        hub = FakeHub(_make_seq_frames("top", 2, 5_000_000_000), _make_seq_frames("wrist", 2, 5_000_000_000))
        stats = live_feed.run_live_feed(
            seconds=0.2,
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub, lambda: arm),
            stdout=io.StringIO(),
            stderr=io.StringIO(),
            clock_ns=clk.clock_ns,
            sleep_fn=clk.sleep,
        )
        self.assertEqual(stats.error, "arm_not_awake")
        self.assertEqual(hub.started, 0)

        # 2. Unstable during 3-sample precheck (> 0.1 deg)
        unstable = [
            FakeSnapshot(q=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)),
            FakeSnapshot(q=(0.05, 0.0, 0.0, 0.0, 0.0, 0.0)),
            FakeSnapshot(q=(0.12, 0.0, 0.0, 0.0, 0.0, 0.0)),
        ]
        arm = FakeArmDevice(unstable)
        hub = FakeHub([], [])
        stats = live_feed.run_live_feed(
            seconds=0.2,
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub, lambda: arm),
            stdout=io.StringIO(),
            stderr=io.StringIO(),
            clock_ns=clk.clock_ns,
            sleep_fn=clk.sleep,
        )
        self.assertEqual(stats.error, "arm_unstable")
        self.assertEqual(hub.started, 0)

        # 3. Initial enabled rejected by default
        arm = FakeArmDevice([FakeSnapshot(flags=0x7E01)])
        hub = FakeHub([], [])
        stats = live_feed.run_live_feed(
            seconds=0.2,
            observe_stationary_enabled=False,
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub, lambda: arm),
            stdout=io.StringIO(),
            stderr=io.StringIO(),
            clock_ns=clk.clock_ns,
            sleep_fn=clk.sleep,
        )
        self.assertEqual(stats.error, "arm_enabled_rejected")

        # 4. Initial enabled with flag but not all 6 axes in-position (0x7e00)
        arm = FakeArmDevice([FakeSnapshot(flags=0x7C01)])
        stats = live_feed.run_live_feed(
            seconds=0.2,
            observe_stationary_enabled=True,
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub, lambda: arm),
            stdout=io.StringIO(),
            stderr=io.StringIO(),
            clock_ns=clk.clock_ns,
            sleep_fn=clk.sleep,
        )
        self.assertEqual(stats.error, "arm_not_settled")

        # 5. Initial enabled with flag AND (flags & 0x7e00) == 0x7e00 allowed
        arm = FakeArmDevice([FakeSnapshot(flags=0x7E01)])
        hub = FakeHub(_make_seq_frames("top", 3, 5_000_000_000), _make_seq_frames("wrist", 3, 5_000_000_000))
        out = io.StringIO()
        stats = live_feed.run_live_feed(
            seconds=0.1,
            observe_stationary_enabled=True,
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub, lambda: arm),
            stdout=out,
            stderr=io.StringIO(),
            clock_ns=clk.clock_ns,
            sleep_fn=clk.sleep,
        )
        self.assertIsNone(stats.error)
        joints = [json.loads(l) for l in out.getvalue().splitlines() if '"joints"' in l]
        self.assertTrue(joints and all(j["enabled"] is True for j in joints))

    def test_arm_runtime_abort_on_drift_enable_change_or_activity(self) -> None:
        cases = [
            (
                "arm_motion_detected",
                [FakeSnapshot()] * 5 + [FakeSnapshot(q=(0.26, 10.0, -20.0, 5.0, 0.0, 15.0))],
                False,
            ),
            (
                "arm_enable_changed",
                [FakeSnapshot()] * 5 + [FakeSnapshot(flags=0x7E01)],
                False,
            ),
            (
                "arm_active",
                [FakeSnapshot()] * 5 + [FakeSnapshot(flags=0x0004)],
                False,
            ),
            (
                "arm_fault",
                [FakeSnapshot()] * 5 + [FakeSnapshot(fault=2)],
                False,
            ),
            (
                "arm_not_settled",
                [FakeSnapshot(flags=0x7E01)] * 5 + [FakeSnapshot(flags=0x7A01)],
                True,
            ),
        ]
        for expected_err, snaps, obs_enabled in cases:
            clk = FakeClock()
            arm = FakeArmDevice(snaps)
            hub = FakeHub(_make_seq_frames("top", 10, 5_000_000_000), _make_seq_frames("wrist", 10, 5_000_000_000))
            stats = live_feed.run_live_feed(
                seconds=1.0,
                observe_stationary_enabled=obs_enabled,
                deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub, lambda: arm),
                stdout=io.StringIO(),
                stderr=io.StringIO(),
                clock_ns=clk.clock_ns,
                sleep_fn=clk.sleep,
            )
            self.assertEqual(stats.error, expected_err)
            self.assertEqual(hub.stop_calls, [True])
            self.assertEqual(arm.exited, 1)

    def test_brief_no_frame_allowed_but_sustained_no_frame_fails(self) -> None:
        clk = FakeClock()
        # Brief gap (3 None polls), then steady valid frames -> ok
        top: list[FakeFrame | None] = [None, None, None, *_make_seq_frames("top", 30, 5_000_000_000)]
        wrist: list[FakeFrame | None] = [None, None, *_make_seq_frames("wrist", 30, 5_000_000_000)]
        hub = FakeHub(top, wrist)
        arm = FakeArmDevice([FakeSnapshot()])
        stats = live_feed.run_live_feed(
            seconds=0.1,
            frame_timeout_s=0.05,
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub, lambda: arm),
            stdout=io.StringIO(),
            stderr=io.StringIO(),
            clock_ns=clk.clock_ns,
            sleep_fn=clk.sleep,
        )
        self.assertIsNone(stats.error)

        # Sustained no frame on wrist -> fail with camera_no_frame
        clk2 = FakeClock()
        hub2 = FakeHub(_make_seq_frames("top", 30, 5_000_000_000), [None])
        arm2 = FakeArmDevice([FakeSnapshot()])
        stats2 = live_feed.run_live_feed(
            seconds=1.0,
            frame_timeout_s=0.05,
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub2, lambda: arm2),
            stdout=io.StringIO(),
            stderr=io.StringIO(),
            clock_ns=clk2.clock_ns,
            sleep_fn=clk2.sleep,
        )
        self.assertEqual(stats2.error, "camera_no_frame")
        self.assertEqual(hub2.stop_calls, [True])

        # Stalled duplicate seq beyond timeout also fails with camera_no_frame
        clk3 = FakeClock()
        stale_wrist = FakeFrame("wrist", 1, b"jpg", received_ns=5_000_000_001)
        hub3 = FakeHub(_make_seq_frames("top", 50, 5_000_000_000), [stale_wrist])
        arm3 = FakeArmDevice([FakeSnapshot()])
        stats3 = live_feed.run_live_feed(
            seconds=0.2,
            frame_timeout_s=0.05,
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub3, lambda: arm3),
            stdout=io.StringIO(),
            stderr=io.StringIO(),
            clock_ns=clk3.clock_ns,
            sleep_fn=clk3.sleep,
        )
        self.assertEqual(stats3.error, "camera_no_frame")
        self.assertEqual(hub3.stop_calls, [True])

    def test_missing_received_ns_rejected_without_clock_substitution(self) -> None:
        clk = FakeClock()
        bad_frame = FakeFrame("top", 1, b"jpg", received_ns=0)
        hub = FakeHub([bad_frame], _make_seq_frames("wrist", 5, 5_000_000_000))
        arm = FakeArmDevice([FakeSnapshot()])
        stats = live_feed.run_live_feed(
            seconds=0.1,
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub, lambda: arm),
            stdout=io.StringIO(),
            stderr=io.StringIO(),
            clock_ns=clk.clock_ns,
            sleep_fn=clk.sleep,
        )
        self.assertEqual(stats.error, "camera_invalid_frame")
        self.assertEqual(hub.stop_calls, [True])

    def test_startup_error_cleanup_and_no_sensitive_leak(self) -> None:
        clk = FakeClock()
        secret_exc = RuntimeError("192.168.4.1 ssid=LabWiFi pass=TopSecret123")
        hub = FakeHub([], [], start_error=secret_exc)
        arm = FakeArmDevice([FakeSnapshot()])
        out, err = io.StringIO(), io.StringIO()
        stats = live_feed.run_live_feed(
            seconds=1.0,
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub, lambda: arm),
            stdout=out,
            stderr=err,
            clock_ns=clk.clock_ns,
            sleep_fn=clk.sleep,
        )
        self.assertEqual(stats.error, "camera_start_failed")
        self.assertEqual(hub.stop_calls, [True])
        self.assertEqual(arm.exited, 1)
        combined = out.getvalue() + err.getvalue()
        for sensitive in ("192.168.4.1", "LabWiFi", "TopSecret123"):
            self.assertNotIn(sensitive, combined)

    def test_stop_failure_not_retried_and_no_leak(self) -> None:
        clk = FakeClock()
        hub = FakeHub(
            _make_seq_frames("top", 2, 5_000_000_000),
            _make_seq_frames("wrist", 2, 5_000_000_000),
            stop_error=RuntimeError("10.0.0.99 private_cfg"),
        )
        arm = FakeArmDevice([FakeSnapshot()])
        err = io.StringIO()
        stats = live_feed.run_live_feed(
            seconds=0.05,
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub, lambda: arm),
            stdout=io.StringIO(),
            stderr=err,
            clock_ns=clk.clock_ns,
            sleep_fn=clk.sleep,
        )
        self.assertEqual(hub.stop_calls, [True])
        self.assertTrue(stats.stop_error)
        self.assertEqual(stats.error, "camera_stop_failed")
        self.assertNotIn("10.0.0.99", err.getvalue())

    def test_slow_consumer_drops_oldest_without_stalling_and_broken_pipe_cleans_up(self) -> None:
        # 1. Slow consumer -> bounded queue drops oldest
        started = threading.Event()
        release = threading.Event()
        slow_out = BlockingStream(started, release)
        writer = live_feed.BoundedJsonlWriter(slow_out, maxlen=3)
        for i in range(10):
            self.assertTrue(writer.enqueue({"seq": i}))
            if i == 0:
                started.wait(timeout=1.0)
        release.set()
        writer.close(drain=True, timeout=1.0)
        self.assertGreater(writer.dropped, 0)
        received_seqs = [json.loads(line)["seq"] for line in slow_out.lines]
        self.assertEqual(received_seqs[-1], 9)
        self.assertLessEqual(len(received_seqs), 4)

        # 2. Broken consumer -> quick abort and full hardware cleanup
        clk = FakeClock()

        def yielding_sleep(dt: float) -> None:
            clk.sleep(dt)
            time.sleep(0.001)

        hub = FakeHub(
            _make_seq_frames("top", 100, 5_000_000_000),
            _make_seq_frames("wrist", 100, 5_000_000_000),
        )
        arm = FakeArmDevice([FakeSnapshot()])
        broken_out = BrokenStream(fail_after=1)
        stats = live_feed.run_live_feed(
            seconds=10.0,
            queue_size=4,
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub, lambda: arm),
            stdout=broken_out,
            stderr=io.StringIO(),
            clock_ns=clk.clock_ns,
            sleep_fn=yielding_sleep,
        )
        self.assertEqual(stats.error, "stdout_broken")
        self.assertLess(stats.elapsed_s, 5.0)
        self.assertEqual(hub.stop_calls, [True])
        self.assertEqual(arm.exited, 1)

    def test_precheck_freshness_jitter_retry_tick_wraparound_and_no_tick(self) -> None:
        # 1. Jitter (stale age+rtt, negative age) followed by 3 consecutive fresh samples with 32-bit tick wraparound
        clk = FakeClock()
        snaps = [
            FakeSnapshot(age_ms=24.5, tick=0xFFFFFFD0),  # 24.5 + 0.7 >= 25 -> stale
            FakeSnapshot(age_ms=-0.1, tick=0xFFFFFFE0),  # negative age -> stale
            FakeSnapshot(age_ms=1.0, tick=0xFFFFFFF0),   # fresh 1
            FakeSnapshot(age_ms=1.0, tick=0x00000010),   # fresh 2 (wraparound)
            FakeSnapshot(age_ms=1.0, tick=0x00000030),   # fresh 3
            FakeSnapshot(age_ms=1.0, tick=0x00000050),   # post-start recheck
            FakeSnapshot(age_ms=1.0, tick=0x00000070),   # runtime 1
            FakeSnapshot(age_ms=1.0, tick=0x00000090),   # runtime 2
            FakeSnapshot(age_ms=1.0, tick=0x000000B0),   # runtime 3
            FakeSnapshot(age_ms=1.0, tick=0x000000D0),   # runtime 4
        ]
        arm = FakeArmDevice(snaps, rtt_ms=0.7, auto_advance_tick=False)
        hub = FakeHub(_make_seq_frames("top", 10, 5_000_000_000), _make_seq_frames("wrist", 10, 5_000_000_000))
        stats = live_feed.run_live_feed(
            seconds=0.1,
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub, lambda: arm),
            stdout=io.StringIO(),
            stderr=io.StringIO(),
            clock_ns=clk.clock_ns,
            sleep_fn=clk.sleep,
        )
        self.assertIsNone(stats.error)
        self.assertEqual(hub.started, 1)

        # 2. Generic fake device without tick (tick=None) is compatible
        clk2 = FakeClock()
        arm_no_tick = FakeArmDevice([FakeSnapshot(tick=None)], auto_advance_tick=False)
        hub2 = FakeHub(_make_seq_frames("top", 10, 5_000_000_000), _make_seq_frames("wrist", 10, 5_000_000_000))
        stats2 = live_feed.run_live_feed(
            seconds=0.1,
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub2, lambda: arm_no_tick),
            stdout=io.StringIO(),
            stderr=io.StringIO(),
            clock_ns=clk2.clock_ns,
            sleep_fn=clk2.sleep,
        )
        self.assertIsNone(stats2.error)

        # 3. Frozen tick across 12 attempts fails with arm_stale_feedback without starting hub
        clk3 = FakeClock()
        arm_frozen = FakeArmDevice([FakeSnapshot(tick=5000)], auto_advance_tick=False)
        hub3 = FakeHub([], [])
        stats3 = live_feed.run_live_feed(
            seconds=0.1,
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub3, lambda: arm_frozen),
            stdout=io.StringIO(),
            stderr=io.StringIO(),
            clock_ns=clk3.clock_ns,
            sleep_fn=clk3.sleep,
        )
        self.assertEqual(stats3.error, "arm_stale_feedback")
        self.assertEqual(hub3.started, 0)
        self.assertEqual(arm_frozen.calls.count("snapshot"), live_feed.PRECHECK_MAX_ATTEMPTS)

        # 4. Pose change during precheck is rejected immediately without retrying
        clk4 = FakeClock()
        arm_moved = FakeArmDevice(
            [
                FakeSnapshot(age_ms=30.0, q=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)),
                FakeSnapshot(age_ms=30.0, q=(0.0, 0.0, 0.0, 0.0, 0.0, 0.15)),
            ]
        )
        hub4 = FakeHub([], [])
        stats4 = live_feed.run_live_feed(
            seconds=0.1,
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub4, lambda: arm_moved),
            stdout=io.StringIO(),
            stderr=io.StringIO(),
            clock_ns=clk4.clock_ns,
            sleep_fn=clk4.sleep,
        )
        self.assertEqual(stats4.error, "arm_unstable")
        self.assertEqual(arm_moved.calls.count("snapshot"), 2)
        self.assertEqual(hub4.started, 0)

    def test_post_start_recheck_blocks_before_emitting_images(self) -> None:
        cases = [
            ("arm_motion_detected", FakeSnapshot(q=(0.0, 10.0, -20.0, 5.0, 0.0, 15.26))),
            ("arm_enable_changed", FakeSnapshot(flags=0x7E01)),
            ("arm_fault", FakeSnapshot(fault=1)),
        ]
        for expected_err, post_snap in cases:
            clk = FakeClock()
            # 3 good precheck samples, then bad sample right after hub.start()
            arm = FakeArmDevice([FakeSnapshot()] * 3 + [post_snap])
            hub = FakeHub(_make_seq_frames("top", 5, 5_000_000_000), _make_seq_frames("wrist", 5, 5_000_000_000))
            out = io.StringIO()
            stats = live_feed.run_live_feed(
                seconds=0.2,
                deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub, lambda: arm),
                stdout=out,
                stderr=io.StringIO(),
                clock_ns=clk.clock_ns,
                sleep_fn=clk.sleep,
            )
            self.assertEqual(stats.error, expected_err)
            self.assertEqual(out.getvalue(), "")
            self.assertEqual(stats.cam_top_frames, 0)
            self.assertEqual(stats.cam_wrist_frames, 0)
            self.assertEqual(hub.started, 1)
            self.assertEqual(hub.stop_calls, [True])

    def test_age_ms_preserves_int_and_ceils_float_without_masking_overrun(self) -> None:
        parsed_int = live_feed._extract_joints(FakeSnapshot(age_ms=2))
        self.assertIsNotNone(parsed_int)
        assert parsed_int is not None
        self.assertIs(type(parsed_int[4]), int)
        self.assertEqual(parsed_int[4], 2)

        parsed_float = live_feed._extract_joints(FakeSnapshot(age_ms=1.2))
        self.assertIsNotNone(parsed_float)
        assert parsed_float is not None
        self.assertIs(type(parsed_float[4]), int)
        self.assertEqual(parsed_float[4], 2)

        parsed_over = live_feed._extract_joints(FakeSnapshot(age_ms=24.1))
        self.assertIsNotNone(parsed_over)
        assert parsed_over is not None
        self.assertIs(type(parsed_over[4]), int)
        self.assertEqual(parsed_over[4], 25)
        self.assertFalse(live_feed._is_fresh_feedback(parsed_over[4], 0.0, 100, 200))

        parsed_neg = live_feed._extract_joints(FakeSnapshot(age_ms=-0.1))
        self.assertIsNotNone(parsed_neg)
        assert parsed_neg is not None
        self.assertIs(type(parsed_neg[4]), int)
        self.assertLess(parsed_neg[4], 0)
        self.assertFalse(live_feed._is_fresh_feedback(parsed_neg[4], 0.5, 100, 200))

    def test_runtime_stale_or_non_advancing_tick_omitted_with_seq_gap_and_aborts_if_sustained(self) -> None:
        # 1. Transient duplicate tick, regressing tick, and stale age_ms are omitted with seq gaps
        clk = FakeClock()
        snaps = [
            FakeSnapshot(age_ms=1, tick=100),   # precheck 1
            FakeSnapshot(age_ms=1, tick=200),   # precheck 2
            FakeSnapshot(age_ms=1, tick=300),   # precheck 3
            FakeSnapshot(age_ms=1, tick=400),   # post-start recheck
            FakeSnapshot(age_ms=1.2, tick=500), # runtime seq=1 (fresh, age_ms -> int 2)
            FakeSnapshot(age_ms=1, tick=500),   # runtime seq=2 (duplicate tick -> omitted)
            FakeSnapshot(age_ms=1, tick=450),   # runtime seq=3 (regressing tick -> omitted)
            FakeSnapshot(age_ms=25, tick=600),  # runtime seq=4 (stale age_ms -> omitted)
            FakeSnapshot(age_ms=2, tick=700),   # runtime seq=5 (fresh -> emitted with gap)
            FakeSnapshot(age_ms=2, tick=800),   # runtime seq=6 (fresh)
        ]
        arm = FakeArmDevice(snaps, rtt_ms=0.7, auto_advance_tick=False)
        hub = FakeHub(_make_seq_frames("top", 20, 5_000_000_000), _make_seq_frames("wrist", 20, 5_000_000_000))
        out = io.StringIO()
        stats = live_feed.run_live_feed(
            seconds=0.18,
            joint_hz=30.0,
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub, lambda: arm),
            stdout=out,
            stderr=io.StringIO(),
            clock_ns=clk.clock_ns,
            sleep_fn=clk.sleep,
        )
        self.assertIsNone(stats.error)
        joint_recs = [json.loads(line) for line in out.getvalue().splitlines() if '"joints"' in line]
        self.assertEqual([r["seq"] for r in joint_recs], [1, 5, 6])
        self.assertEqual([r["age_ms"] for r in joint_recs], [2, 2, 2])
        self.assertTrue(all(type(r["age_ms"]) is int and r["age_ms"] >= 0 for r in joint_recs))
        self.assertEqual(stats.joint_samples, 3)

        # 2. Sustained stale feedback emits zero stale joints and aborts after 0.5s
        clk2 = FakeClock()
        snaps2 = [FakeSnapshot(age_ms=1)] * 4 + [FakeSnapshot(age_ms=30)]
        arm2 = FakeArmDevice(snaps2)
        hub2 = FakeHub(_make_seq_frames("top", 100, 5_000_000_000), _make_seq_frames("wrist", 100, 5_000_000_000))
        out2 = io.StringIO()
        stats2 = live_feed.run_live_feed(
            seconds=2.0,
            joint_hz=30.0,
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub2, lambda: arm2),
            stdout=out2,
            stderr=io.StringIO(),
            clock_ns=clk2.clock_ns,
            sleep_fn=clk2.sleep,
        )
        self.assertEqual(stats2.error, "arm_stale_feedback")
        joint_recs2 = [json.loads(line) for line in out2.getvalue().splitlines() if '"joints"' in line]
        self.assertEqual(joint_recs2, [])
        self.assertEqual(stats2.joint_samples, 0)
        self.assertEqual(hub2.stop_calls, [True])

    def test_queue_size_capped_at_128(self) -> None:
        called = False

        def fail_call() -> Any:
            nonlocal called
            called = True
            raise AssertionError("should not call hardware")

        deps = live_feed.HardwareDeps(fail_call, fail_call, fail_call)
        err = io.StringIO()
        rc = live_feed.main(["--live", "--queue-size", "129"], deps=deps, stdout=io.StringIO(), stderr=err)
        self.assertEqual(rc, 1)
        self.assertFalse(called)
        self.assertEqual(json.loads(err.getvalue())["error"], "invalid_args")

        writer = live_feed.BoundedJsonlWriter(io.StringIO(), maxlen=256)
        try:
            self.assertEqual(writer._maxlen, 128)
        finally:
            writer.close(drain=False)

    def test_camera_sent_ns_slightly_after_received_ns_sets_none_without_dropping_jpeg(self) -> None:
        clk = FakeClock(start_ns=5_000_000_000)
        f_skew = FakeFrame("top", 1, b"\xff\xd8skewed", received_ns=9_000_000_000, sent_ns=9_000_500_000)
        w_ok = FakeFrame("wrist", 1, b"\xff\xd8ok", received_ns=9_000_000_000, sent_ns=8_999_000_000)
        hub = FakeHub([f_skew], [w_ok])
        arm = FakeArmDevice([FakeSnapshot()])
        out = io.StringIO()
        stats = live_feed.run_live_feed(
            seconds=0.1,
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub, lambda: arm),
            stdout=out,
            stderr=io.StringIO(),
            clock_ns=clk.clock_ns,
            sleep_fn=clk.sleep,
        )
        self.assertIsNone(stats.error)
        top_recs = [json.loads(l) for l in out.getvalue().splitlines() if '"cam_top"' in l]
        self.assertEqual(len(top_recs), 1)
        self.assertIsNone(top_recs[0]["sent_ns"])
        self.assertEqual(base64.b64decode(top_recs[0]["jpeg_b64"]), b"\xff\xd8skewed")

    def test_wrist_skip_cli_validation_and_real_deps_default(self) -> None:
        # 1. Invalid wrist_skip values rejected without touching hardware
        called = False

        def fail_call() -> Any:
            nonlocal called
            called = True
            raise AssertionError("should not call hardware")

        deps = live_feed.HardwareDeps(fail_call, fail_call, fail_call)
        for bad_val in ("0", "4", "-1"):
            err = io.StringIO()
            rc = live_feed.main(["--live", "--wrist-skip", bad_val], deps=deps, stdout=io.StringIO(), stderr=err)
            self.assertEqual(rc, 1)
            self.assertFalse(called)
            self.assertEqual(json.loads(err.getvalue())["error"], "invalid_args")

        # 2. Valid wrist_skip forwarded to create_hub when accepted, and recorded in diagnostics
        seen_wrist_skips: list[int] = []
        for ws in (1, 2, 3):
            clk = FakeClock(start_ns=5_000_000_000)
            hub = FakeHub(_make_seq_frames("top", 3, 5_000_000_000), _make_seq_frames("wrist", 3, 5_000_000_000))
            arm = FakeArmDevice([FakeSnapshot()])

            def _make_hub(wrist_skip: int = 1, _hub: FakeHub = hub) -> FakeHub:
                seen_wrist_skips.append(wrist_skip)
                return _hub

            err = io.StringIO()
            rc = live_feed.main(
                ["--live", "--seconds", "0.1", "--wrist-skip", str(ws)],
                deps=live_feed.HardwareDeps(lambda: VALID_PORTS, _make_hub, lambda: arm),
                stdout=io.StringIO(),
                stderr=err,
                clock_ns=clk.clock_ns,
                sleep_fn=clk.sleep,
            )
            self.assertEqual(rc, 0)
            summary = json.loads(err.getvalue().strip())
            self.assertEqual(summary["diagnostics"]["wrist_skip"], ws)
        self.assertEqual(seen_wrist_skips, [1, 2, 3])

        # 3. Default CLI wrist_skip is 1
        args = live_feed.build_parser().parse_args([])
        self.assertEqual(args.wrist_skip, 1)

    def test_diagnostics_metrics_client_counters_before_stop_and_short_empty_safe(self) -> None:
        clk = FakeClock(start_ns=10_000_000_000)
        top_frames = [
            FakeFrame("top", 1, b"a" * 100, received_ns=10_000_000_000, sent_ns=9_990_000_000),   # lat=10ms
            FakeFrame("top", 2, b"b" * 200, received_ns=10_050_000_000, sent_ns=10_030_000_000),  # dt=50ms, lat=20ms
            FakeFrame("top", 5, b"c" * 300, received_ns=10_300_000_000, sent_ns=None),            # missed=2, dt=250ms (>200ms)
        ]
        wrist_frames = [
            FakeFrame("wrist", 10, b"w" * 50, received_ns=10_010_000_000, sent_ns=10_005_000_000),  # lat=5ms
        ]

        class CounterHub(FakeHub):
            def __init__(self) -> None:
                super().__init__(top_frames, wrist_frames)
                self.top_client.reconnects = 1
                self.top_client.coalesced = 4
                self.top_client.invalid_packets = 2
                self.top_client.expired = 3
                # wrist_client intentionally omits counters -> must yield None

            def stop(self, *, stop_wrist_board: bool = False) -> None:
                # Reset counters on stop to verify diagnostics captured them BEFORE hub.stop()
                self.top_client.reconnects = 999
                self.top_client.coalesced = 999
                self.top_client.invalid_packets = 999
                self.top_client.expired = 999
                super().stop(stop_wrist_board=stop_wrist_board)

        hub = CounterHub()
        arm = FakeArmDevice([FakeSnapshot()])
        err = io.StringIO()
        stats = live_feed.run_live_feed(
            seconds=0.2,
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub, lambda: arm),
            stdout=io.StringIO(),
            stderr=err,
            clock_ns=clk.clock_ns,
            sleep_fn=clk.sleep,
        )
        self.assertIsNone(stats.error)
        summary = json.loads(err.getvalue().strip())
        diag = summary["diagnostics"]
        self.assertEqual(diag["wrist_skip"], 1)

        top_d = diag["cam_top"]
        self.assertGreater(top_d["actual_fps"], 0.0)
        self.assertEqual(top_d["avg_bytes"], 200.0)
        self.assertEqual(top_d["max_interval_ms"], 250.0)
        self.assertEqual(top_d["intervals_over_200ms"], 1)
        self.assertEqual(top_d["latency_ms"]["p50"], 15.0)
        self.assertEqual(top_d["latency_ms"]["p95"], 19.5)
        self.assertEqual(top_d["latency_ms"]["max"], 20.0)
        self.assertAlmostEqual(top_d["valid_sent_ratio"], 2 / 3, places=3)
        self.assertEqual(top_d["missed_seq"], 2)
        self.assertEqual(
            top_d["client"],
            {"reconnects": 1, "coalesced": 4, "invalid_packets": 2, "expired": 3},
        )

        wrist_d = diag["cam_wrist"]
        self.assertEqual(wrist_d["avg_bytes"], 50.0)
        self.assertIsNone(wrist_d["max_interval_ms"])
        self.assertEqual(wrist_d["intervals_over_200ms"], 0)
        self.assertEqual(wrist_d["latency_ms"], {"p50": 5.0, "p95": 5.0, "max": 5.0})
        self.assertEqual(wrist_d["valid_sent_ratio"], 1.0)
        self.assertEqual(wrist_d["missed_seq"], 0)
        self.assertEqual(
            wrist_d["client"],
            {"reconnects": None, "coalesced": None, "invalid_packets": None, "expired": None},
        )

        # Short run with zero frames must not crash and must still emit valid diagnostics
        clk2 = FakeClock()
        hub2 = FakeHub([None], [None])
        arm2 = FakeArmDevice([FakeSnapshot()])
        err2 = io.StringIO()
        stats2 = live_feed.run_live_feed(
            seconds=0.05,
            frame_timeout_s=0.02,
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub2, lambda: arm2),
            stdout=io.StringIO(),
            stderr=err2,
            clock_ns=clk2.clock_ns,
            sleep_fn=clk2.sleep,
        )
        self.assertEqual(stats2.error, "camera_no_frame")
        diag2 = json.loads(err2.getvalue().strip())["diagnostics"]
        self.assertEqual(diag2["cam_top"]["actual_fps"], 0.0)
        self.assertIsNone(diag2["cam_top"]["avg_bytes"])
        self.assertIsNone(diag2["cam_top"]["max_interval_ms"])
        self.assertEqual(diag2["cam_top"]["latency_ms"], {"p50": None, "p95": None, "max": None})
        self.assertIsNone(diag2["cam_top"]["valid_sent_ratio"])

    def test_live_bridge_wrist_skip_default_and_forwarding(self) -> None:
        import live_bridge

        parser = live_bridge.build_parser()
        self.assertEqual(parser.parse_args([]).wrist_skip, 1)
        self.assertEqual(parser.parse_args(["--wrist-skip", "2"]).wrist_skip, 2)
        self.assertEqual(parser.parse_args(["--wrist-skip", "3"]).wrist_skip, 3)
        with self.assertRaises(SystemExit):
            parser.parse_args(["--wrist-skip", "4"])

        spawned_cmds: list[list[str]] = []

        class FakeProc:
            def __init__(self, cmd: list[str]) -> None:
                spawned_cmds.append(cmd)
                self.stdout = io.BytesIO()
                self.returncode = 0

            def poll(self) -> int:
                return 0

            def wait(self, timeout: float | None = None) -> int:
                return 0

            def terminate(self) -> None:
                pass

            def kill(self) -> None:
                pass

        with (
            mock.patch.object(live_bridge, "preflight_remote_node", return_value=True),
            mock.patch.object(live_bridge.subprocess, "Popen", side_effect=lambda cmd, **kw: FakeProc(cmd)),
        ):
            rc = live_bridge.run_bridge(seconds=5, observe_stationary_enabled=False, wrist_skip=2)
        self.assertEqual(rc, 0)
        self.assertGreaterEqual(len(spawned_cmds), 1)
        feed_cmd = spawned_cmds[0]
        idx = feed_cmd.index("--wrist-skip")
        self.assertEqual(feed_cmd[idx + 1], "2")

    def test_wrist_transport_cli_validation_dry_run_and_diagnostics(self) -> None:
        # 1. Default CLI wrist_transport is udp
        args = live_feed.build_parser().parse_args([])
        self.assertEqual(args.wrist_transport, "udp")

        # 2. Invalid CLI choice rejected by parser
        with self.assertRaises(SystemExit):
            live_feed.build_parser().parse_args(["--wrist-transport", "quic"])

        # 3. Invalid wrist_transport rejected in run_live_feed without touching hardware
        called = False

        def fail_call() -> Any:
            nonlocal called
            called = True
            raise AssertionError("should not call hardware")

        deps = live_feed.HardwareDeps(fail_call, fail_call, fail_call)
        err = io.StringIO()
        stats = live_feed.run_live_feed(
            seconds=0.1,
            wrist_transport="quic",
            deps=deps,
            stdout=io.StringIO(),
            stderr=err,
        )
        self.assertEqual(stats.error, "invalid_args")
        self.assertFalse(called)
        self.assertEqual(json.loads(err.getvalue())["error"], "invalid_args")

        # 4. Dry-run with --wrist-transport still does not touch hardware
        for mode in ("udp", "tcp"):
            out, err_dry = io.StringIO(), io.StringIO()
            rc = live_feed.main(["--wrist-transport", mode], deps=deps, stdout=out, stderr=err_dry)
            self.assertEqual(rc, 0)
            self.assertFalse(called)
            self.assertEqual(out.getvalue(), "")
            self.assertTrue(json.loads(err_dry.getvalue())["dry_run"])

        # 5. Valid wrist_transport forwarded to create_hub and recorded in diagnostics
        seen_transports: list[str] = []
        for mode in ("udp", "tcp"):
            clk = FakeClock(start_ns=5_000_000_000)
            hub = FakeHub(_make_seq_frames("top", 3, 5_000_000_000), _make_seq_frames("wrist", 3, 5_000_000_000))
            arm = FakeArmDevice([FakeSnapshot()])

            def _make_hub(wrist_skip: int = 1, wrist_transport: str = "udp", _hub: FakeHub = hub) -> FakeHub:
                seen_transports.append(wrist_transport)
                return _hub

            err_run = io.StringIO()
            rc = live_feed.main(
                ["--live", "--seconds", "0.1", "--wrist-transport", mode],
                deps=live_feed.HardwareDeps(lambda: VALID_PORTS, _make_hub, lambda: arm),
                stdout=io.StringIO(),
                stderr=err_run,
                clock_ns=clk.clock_ns,
                sleep_fn=clk.sleep,
            )
            self.assertEqual(rc, 0)
            summary = json.loads(err_run.getvalue().strip())
            self.assertEqual(summary["diagnostics"]["wrist_transport"], mode)
        self.assertEqual(seen_transports, ["udp", "tcp"])

    def test_load_real_deps_wrist_transport_udp_vs_tcp(self) -> None:
        import types

        hub_calls: list[dict[str, Any]] = []

        class StubDualCameraHub:
            def __init__(self, **kwargs: Any) -> None:
                hub_calls.append(kwargs)

        mod_ref_native = types.ModuleType("dummy_driver.ref_native")
        mod_ref_native.usb_device = lambda: None  # type: ignore[attr-defined]
        mod_dummy_driver = types.ModuleType("dummy_driver")
        mod_dummy_driver.ref_native = mod_ref_native  # type: ignore[attr-defined]

        mod_cameras = types.ModuleType("tools.imitation.cameras")
        mod_cameras.DualCameraHub = StubDualCameraHub  # type: ignore[attr-defined]
        mod_config = types.ModuleType("tools.imitation.config")
        mod_config.detect_hardware_ports = lambda: VALID_PORTS  # type: ignore[attr-defined]
        mod_imitation = types.ModuleType("tools.imitation")
        mod_imitation.cameras = mod_cameras  # type: ignore[attr-defined]
        mod_imitation.config = mod_config  # type: ignore[attr-defined]
        mod_tools = types.ModuleType("tools")
        mod_tools.imitation = mod_imitation  # type: ignore[attr-defined]

        fake_modules = {
            "dummy_driver": mod_dummy_driver,
            "dummy_driver.ref_native": mod_ref_native,
            "tools": mod_tools,
            "tools.imitation": mod_imitation,
            "tools.imitation.cameras": mod_cameras,
            "tools.imitation.config": mod_config,
        }

        with (
            mock.patch.object(live_feed, "ensure_project_paths", return_value=(Path("."), Path("."))),
            mock.patch.dict(live_feed.sys.modules, fake_modules),
        ):
            deps_udp = live_feed._load_real_deps(wrist_skip=2, wrist_transport="udp")
            deps_udp.create_hub()
            deps_tcp = live_feed._load_real_deps(wrist_skip=2, wrist_transport="tcp")
            deps_tcp.create_hub()

        self.assertEqual(len(hub_calls), 2)
        self.assertEqual(hub_calls[0]["skip"], 1)
        self.assertEqual(hub_calls[0]["wrist_skip"], 2)
        self.assertIs(hub_calls[0]["wrist_udp"], True)
        self.assertTrue(callable(hub_calls[0]["log"]))

        self.assertEqual(hub_calls[1]["skip"], 1)
        self.assertEqual(hub_calls[1]["wrist_skip"], 2)
        self.assertNotIn("wrist_udp", hub_calls[1])
        self.assertTrue(callable(hub_calls[1]["log"]))

    def test_diagnostics_udp_client_counters(self) -> None:
        clk = FakeClock(start_ns=10_000_000_000)
        top_frames = _make_seq_frames("top", 2, 10_000_000_000)
        wrist_frames = _make_seq_frames("wrist", 2, 10_000_000_000)

        class UdpCounterHub(FakeHub):
            def __init__(self) -> None:
                super().__init__(top_frames, wrist_frames)
                self.wrist_client.udp_incomplete = 2
                self.wrist_client.udp_missing = 5
                self.wrist_client.udp_reordered = 1

            def stop(self, *, stop_wrist_board: bool = False) -> None:
                self.wrist_client.udp_incomplete = 999
                self.wrist_client.udp_missing = 999
                self.wrist_client.udp_reordered = 999
                super().stop(stop_wrist_board=stop_wrist_board)

        hub = UdpCounterHub()
        arm = FakeArmDevice([FakeSnapshot()])
        err = io.StringIO()
        stats = live_feed.run_live_feed(
            seconds=0.1,
            wrist_transport="udp",
            deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub, lambda: arm),
            stdout=io.StringIO(),
            stderr=err,
            clock_ns=clk.clock_ns,
            sleep_fn=clk.sleep,
        )
        self.assertIsNone(stats.error)
        diag = json.loads(err.getvalue().strip())["diagnostics"]
        self.assertEqual(diag["wrist_transport"], "udp")
        self.assertEqual(diag["cam_wrist"]["client"]["udp_incomplete"], 2)
        self.assertEqual(diag["cam_wrist"]["client"]["udp_missing"], 5)
        self.assertEqual(diag["cam_wrist"]["client"]["udp_reordered"], 1)
        self.assertNotIn("udp_incomplete", diag["cam_top"]["client"])
        self.assertNotIn("udp_missing", diag["cam_top"]["client"])
        self.assertNotIn("udp_reordered", diag["cam_top"]["client"])

    def test_live_bridge_wrist_transport_default_validation_dry_run_and_forwarding(self) -> None:
        import live_bridge

        parser = live_bridge.build_parser()
        self.assertEqual(parser.parse_args([]).wrist_transport, "udp")
        self.assertEqual(parser.parse_args(["--wrist-transport", "udp"]).wrist_transport, "udp")
        self.assertEqual(parser.parse_args(["--wrist-transport", "tcp"]).wrist_transport, "tcp")
        with self.assertRaises(SystemExit):
            parser.parse_args(["--wrist-transport", "quic"])

        # Dry-run does not invoke run_bridge
        with mock.patch.object(live_bridge, "run_bridge", side_effect=AssertionError("must not run")) as _:
            self.assertEqual(live_bridge.main(["--wrist-transport", "tcp"]), 0)

        # Invalid wrist_transport rejected in run_bridge before preflight
        with mock.patch.object(live_bridge, "preflight_remote_node", side_effect=AssertionError("must not preflight")):
            self.assertEqual(
                live_bridge.run_bridge(seconds=5, observe_stationary_enabled=False, wrist_transport="quic"),
                1,
            )

        spawned_cmds: list[list[str]] = []

        class FakeProc:
            def __init__(self, cmd: list[str]) -> None:
                spawned_cmds.append(cmd)
                self.stdout = io.BytesIO()
                self.returncode = 0

            def poll(self) -> int:
                return 0

            def wait(self, timeout: float | None = None) -> int:
                return 0

            def terminate(self) -> None:
                pass

            def kill(self) -> None:
                pass

        with (
            mock.patch.object(live_bridge, "preflight_remote_node", return_value=True),
            mock.patch.object(live_bridge.subprocess, "Popen", side_effect=lambda cmd, **kw: FakeProc(cmd)),
        ):
            rc_default = live_bridge.run_bridge(seconds=5, observe_stationary_enabled=False)
            rc_tcp = live_bridge.run_bridge(seconds=5, observe_stationary_enabled=False, wrist_transport="tcp")
        self.assertEqual(rc_default, 0)
        self.assertEqual(rc_tcp, 0)
        feed_cmds = [cmd for cmd in spawned_cmds if str(live_bridge.LIVE_FEED_PATH) in cmd]
        self.assertEqual(len(feed_cmds), 2)
        self.assertEqual(feed_cmds[0][feed_cmds[0].index("--wrist-transport") + 1], "udp")
        self.assertEqual(feed_cmds[1][feed_cmds[1].index("--wrist-transport") + 1], "tcp")

    def test_wrist_quality_cli_validation_and_diagnostics(self) -> None:
        # 1. Default CLI wrist_quality is None
        args = live_feed.build_parser().parse_args([])
        self.assertIsNone(args.wrist_quality)

        # 2. Invalid quality values or TCP + explicit quality rejected without touching hardware
        called = False

        def fail_call() -> Any:
            nonlocal called
            called = True
            raise AssertionError("should not call hardware")

        deps = live_feed.HardwareDeps(fail_call, fail_call, fail_call)
        for argv in (
            ["--live", "--wrist-quality", "20"],
            ["--live", "--wrist-quality", "50"],
            ["--live", "--wrist-transport", "tcp", "--wrist-quality", "25"],
            ["--live", "--wrist-transport", "tcp", "--wrist-quality", "45"],
        ):
            err = io.StringIO()
            rc = live_feed.main(argv, deps=deps, stdout=io.StringIO(), stderr=err)
            self.assertEqual(rc, 1)
            self.assertFalse(called)
            self.assertEqual(json.loads(err.getvalue())["error"], "invalid_args")

        # Bool quality rejected in run_live_feed
        err_bool = io.StringIO()
        stats_bool = live_feed.run_live_feed(
            seconds=0.1,
            wrist_transport="udp",
            wrist_quality=True,  # type: ignore[arg-type]
            deps=deps,
            stdout=io.StringIO(),
            stderr=err_bool,
        )
        self.assertEqual(stats_bool.error, "invalid_args")
        self.assertFalse(called)

        # 3. UDP default resolves to 25, explicit 25/30/35/40/45 preserved, TCP resolves to None
        cases: list[tuple[list[str], int | None]] = [
            (["--live", "--seconds", "0.1", "--wrist-transport", "udp"], 25),
            (["--live", "--seconds", "0.1", "--wrist-transport", "udp", "--wrist-quality", "45"], 45),
            (["--live", "--seconds", "0.1", "--wrist-transport", "tcp"], None),
        ]
        for argv, expected_q in cases:
            clk = FakeClock(start_ns=5_000_000_000)
            hub = FakeHub(_make_seq_frames("top", 3, 5_000_000_000), _make_seq_frames("wrist", 3, 5_000_000_000))
            arm = FakeArmDevice([FakeSnapshot()])
            err_run = io.StringIO()
            rc = live_feed.main(
                argv,
                deps=live_feed.HardwareDeps(lambda: VALID_PORTS, lambda: hub, lambda: arm),
                stdout=io.StringIO(),
                stderr=err_run,
                clock_ns=clk.clock_ns,
                sleep_fn=clk.sleep,
            )
            self.assertEqual(rc, 0)
            summary = json.loads(err_run.getvalue().strip())
            self.assertEqual(summary["diagnostics"]["wrist_quality"], expected_q)

    def test_load_real_deps_wrist_quality_udp_and_tcp(self) -> None:
        import types

        hub_calls: list[dict[str, Any]] = []

        class StubDualCameraHub:
            def __init__(self, **kwargs: Any) -> None:
                hub_calls.append(kwargs)

        mod_ref_native = types.ModuleType("dummy_driver.ref_native")
        mod_ref_native.usb_device = lambda: None  # type: ignore[attr-defined]
        mod_dummy_driver = types.ModuleType("dummy_driver")
        mod_dummy_driver.ref_native = mod_ref_native  # type: ignore[attr-defined]

        mod_cameras = types.ModuleType("tools.imitation.cameras")
        mod_cameras.DualCameraHub = StubDualCameraHub  # type: ignore[attr-defined]
        mod_config = types.ModuleType("tools.imitation.config")
        mod_config.detect_hardware_ports = lambda: VALID_PORTS  # type: ignore[attr-defined]
        mod_imitation = types.ModuleType("tools.imitation")
        mod_imitation.cameras = mod_cameras  # type: ignore[attr-defined]
        mod_imitation.config = mod_config  # type: ignore[attr-defined]
        mod_tools = types.ModuleType("tools")
        mod_tools.imitation = mod_imitation  # type: ignore[attr-defined]

        fake_modules = {
            "dummy_driver": mod_dummy_driver,
            "dummy_driver.ref_native": mod_ref_native,
            "tools": mod_tools,
            "tools.imitation": mod_imitation,
            "tools.imitation.cameras": mod_cameras,
            "tools.imitation.config": mod_config,
        }

        with (
            mock.patch.object(live_feed, "ensure_project_paths", return_value=(Path("."), Path("."))),
            mock.patch.dict(live_feed.sys.modules, fake_modules),
        ):
            deps_udp_default = live_feed._load_real_deps(wrist_skip=1, wrist_transport="udp")
            deps_udp_default.create_hub()
            deps_udp_45 = live_feed._load_real_deps(wrist_skip=1, wrist_transport="udp", wrist_quality=45)
            deps_udp_45.create_hub()
            deps_tcp = live_feed._load_real_deps(wrist_skip=1, wrist_transport="tcp", wrist_quality=None)
            deps_tcp.create_hub()
            with self.assertRaises(ValueError):
                live_feed._load_real_deps(wrist_skip=1, wrist_transport="tcp", wrist_quality=25)

        self.assertEqual(len(hub_calls), 3)
        self.assertEqual(hub_calls[0]["wrist_quality"], 25)
        self.assertIs(hub_calls[0]["wrist_udp"], True)
        self.assertEqual(hub_calls[1]["wrist_quality"], 45)
        self.assertIs(hub_calls[1]["wrist_udp"], True)
        self.assertNotIn("wrist_udp", hub_calls[2])
        self.assertNotIn("wrist_quality", hub_calls[2])

    def test_live_bridge_wrist_quality_default_validation_and_forwarding(self) -> None:
        import live_bridge

        parser = live_bridge.build_parser()
        self.assertIsNone(parser.parse_args([]).wrist_quality)
        for q in (25, 30, 35, 40, 45):
            self.assertEqual(parser.parse_args(["--wrist-quality", str(q)]).wrist_quality, q)
        with self.assertRaises(SystemExit):
            parser.parse_args(["--wrist-quality", "20"])

        # Invalid quality or TCP conflict rejected before preflight
        with mock.patch.object(live_bridge, "preflight_remote_node", side_effect=AssertionError("must not preflight")):
            self.assertEqual(
                live_bridge.run_bridge(seconds=5, observe_stationary_enabled=False, wrist_transport="tcp", wrist_quality=25),
                1,
            )
            self.assertEqual(
                live_bridge.run_bridge(seconds=5, observe_stationary_enabled=False, wrist_transport="udp", wrist_quality=20),
                1,
            )
            self.assertEqual(
                live_bridge.run_bridge(seconds=5, observe_stationary_enabled=False, wrist_transport="udp", wrist_quality=True),  # type: ignore[arg-type]
                1,
            )

        spawned_cmds: list[list[str]] = []

        class FakeProc:
            def __init__(self, cmd: list[str]) -> None:
                spawned_cmds.append(cmd)
                self.stdout = io.BytesIO()
                self.returncode = 0

            def poll(self) -> int:
                return 0

            def wait(self, timeout: float | None = None) -> int:
                return 0

            def terminate(self) -> None:
                pass

            def kill(self) -> None:
                pass

        with (
            mock.patch.object(live_bridge, "preflight_remote_node", return_value=True),
            mock.patch.object(live_bridge.subprocess, "Popen", side_effect=lambda cmd, **kw: FakeProc(cmd)),
        ):
            self.assertEqual(live_bridge.run_bridge(seconds=5, observe_stationary_enabled=False), 0)
            self.assertEqual(live_bridge.run_bridge(seconds=5, observe_stationary_enabled=False, wrist_quality=45), 0)
            self.assertEqual(live_bridge.run_bridge(seconds=5, observe_stationary_enabled=False, wrist_transport="tcp"), 0)

        feed_cmds = [cmd for cmd in spawned_cmds if str(live_bridge.LIVE_FEED_PATH) in cmd]
        self.assertEqual(len(feed_cmds), 3)
        self.assertEqual(feed_cmds[0][feed_cmds[0].index("--wrist-quality") + 1], "25")
        self.assertEqual(feed_cmds[1][feed_cmds[1].index("--wrist-quality") + 1], "45")
        self.assertNotIn("--wrist-quality", feed_cmds[2])

    def test_wrist_stream_and_dual_camera_hub_quality_guards(self) -> None:
        import importlib.util
        import types

        base_dir = Path(live_feed.__file__).resolve().parent

        mod_serial = types.ModuleType("serial")
        mod_serial.Serial = object  # type: ignore[attr-defined]

        mod_pairing = types.ModuleType("tools.imitation.pairing")
        mod_pairing.WINDOW = 16  # type: ignore[attr-defined]
        mod_pairing.MAX_CAMERA_AGE_MS = 200  # type: ignore[attr-defined]
        mod_pairing.Clock = object  # type: ignore[attr-defined]

        mod_config = types.ModuleType("tools.imitation.config")
        mod_config.DEFAULT_IMG_HEIGHT = 480  # type: ignore[attr-defined]
        mod_config.DEFAULT_IMG_WIDTH = 640  # type: ignore[attr-defined]
        mod_config.DEFAULT_WRIST_IMG_HEIGHT = 480  # type: ignore[attr-defined]
        mod_config.DEFAULT_WRIST_IMG_WIDTH = 640  # type: ignore[attr-defined]
        mod_config.DEFAULT_WRIST_SKIP = 1  # type: ignore[attr-defined]
        mod_config.DUAL_WRIST_SKIP = 1  # type: ignore[attr-defined]
        mod_config.DEFAULT_WRIST_TCP_PORT = 5000  # type: ignore[attr-defined]
        mod_config.detect_hardware_ports = lambda: None  # type: ignore[attr-defined]
        mod_config.load_wifi_config = lambda: {}  # type: ignore[attr-defined]

        mod_fast_upload = types.ModuleType("tools.nn.fast_upload")
        mod_fast_upload.RawRepl = object  # type: ignore[attr-defined]
        mod_nn = types.ModuleType("tools.nn")
        mod_nn.fast_upload = mod_fast_upload  # type: ignore[attr-defined]

        mod_imitation = types.ModuleType("tools.imitation")
        mod_imitation.pairing = mod_pairing  # type: ignore[attr-defined]
        mod_imitation.config = mod_config  # type: ignore[attr-defined]
        mod_tools = types.ModuleType("tools")
        mod_tools.imitation = mod_imitation  # type: ignore[attr-defined]
        mod_tools.nn = mod_nn  # type: ignore[attr-defined]

        fake_mods: dict[str, Any] = {
            "serial": mod_serial,
            "tools": mod_tools,
            "tools.imitation": mod_imitation,
            "tools.imitation.pairing": mod_pairing,
            "tools.imitation.config": mod_config,
            "tools.nn": mod_nn,
            "tools.nn.fast_upload": mod_fast_upload,
        }

        with mock.patch.dict(live_feed.sys.modules, fake_mods):
            cam_spec = importlib.util.spec_from_file_location("_test_cameras_mod", base_dir.parents[1] / "K230_Dummy_USB/tools/imitation/cameras.py")
            assert cam_spec is not None and cam_spec.loader is not None
            cam_mod = importlib.util.module_from_spec(cam_spec)
            live_feed.sys.modules[cam_spec.name] = cam_mod
            cam_spec.loader.exec_module(cam_mod)

            mod_imitation.cameras = cam_mod  # type: ignore[attr-defined]
            live_feed.sys.modules["tools.imitation.cameras"] = cam_mod

            ws_spec = importlib.util.spec_from_file_location("_test_wrist_stream_mod", base_dir.parents[1] / "K230_Dummy_USB/workbench/wrist_stream.py")
            assert ws_spec is not None and ws_spec.loader is not None
            ws_mod = importlib.util.module_from_spec(ws_spec)
            live_feed.sys.modules[ws_spec.name] = ws_mod
            ws_spec.loader.exec_module(ws_mod)

            # 1. Default TCP script bytes unchanged and no quality line
            tcp_default = ws_mod._server_script()
            tcp_explicit = ws_mod._server_script(udp=False, quality=None)
            self.assertEqual(tcp_default, tcp_explicit)
            self.assertNotIn("mjpeg_quality_factor", tcp_default)

            # 2. UDP with quality=None has no quality line
            udp_none = ws_mod._server_script(udp=True, quality=None)
            self.assertNotIn("mjpeg_quality_factor", udp_none)

            # 3. UDP with valid quality inserts exact 8-space line above enc.Create
            udp_q25 = ws_mod._server_script(udp=True, quality=25)
            self.assertIn(
                "        attr.mjpeg_quality_factor = 25\n        enc.Create(VENC_CHN_ID_0, attr)",
                udp_q25,
            )

            # 4. Invalid quality / bool / TCP conflict rejected
            for bad_q in (20, 46, "25", True, 25.0):
                with self.assertRaises(ValueError):
                    ws_mod._server_script(udp=True, quality=bad_q)
            with self.assertRaises(ValueError):
                ws_mod._server_script(udp=False, quality=25)

            # 5. DualCameraHub defaults wrist_quality=None for UDP, rejects TCP+quality and bad values
            hub_udp = cam_mod.DualCameraHub(enable_top=False, enable_wrist=False, wrist_udp=True, log=lambda _: None)
            self.assertIsNone(hub_udp.wrist_quality)
            with self.assertRaises(ValueError):
                cam_mod.DualCameraHub(enable_top=False, enable_wrist=False, wrist_udp=False, wrist_quality=25, log=lambda _: None)
            with self.assertRaises(ValueError):
                cam_mod.DualCameraHub(enable_top=False, enable_wrist=False, wrist_udp=True, wrist_quality=True, log=lambda _: None)


if __name__ == "__main__":
    unittest.main()
