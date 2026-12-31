"""Pure standard-library verification probes for paced.py and host.py (--paced).

Run with:
    python -m unittest test_pacing_probe.py
or:
    python test_pacing_probe.py
"""
from dataclasses import dataclass
import io
import json
from pathlib import Path
import queue
import sys
import threading
import time
import types
import unittest
from unittest import mock

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
DRIVER_SRC = HERE.parent / "src" / "dummy_driver"
if DRIVER_SRC.exists() and str(DRIVER_SRC) not in sys.path:
    sys.path.insert(0, str(DRIVER_SRC))


def _ensure_driver_imports():
    """Import real dummy_driver when inside ros2_ws, or install minimal stdlib stubs."""
    try:
        from dummy_driver.ref_motion import MAX_GAP, PERIOD, Cancelled
        from dummy_driver.ref_native import RefError
        return MAX_GAP, PERIOD, Cancelled, RefError
    except ImportError:
        pkg = types.ModuleType("dummy_driver")
        ref_native = types.ModuleType("dummy_driver.ref_native")
        ref_motion = types.ModuleType("dummy_driver.ref_motion")

        class RefError(RuntimeError):
            pass

        class Cancelled(Exception):
            pass

        class GoalTimeout(RefError):
            pass

        class Plan:
            def __init__(self, data=None):
                self._data = data or {}
                self.times = (0.0, 0.2)
                self.positions = ((0.0, -75.0, 180.0, 0.0, 0.0, 0.0),) * 2

            @classmethod
            def from_dict(cls, data):
                return cls(data)

            def as_dict(self):
                return dict(self._data)

        ref_native.RefError = RefError
        ref_native.SERIAL = 0
        ref_native.CRC = 0
        ref_native.VMAX = 30.0
        ref_native.AMAX = 60.0
        ref_native.WATCHDOG_MS = 200
        ref_native.usb_device = None

        ref_motion.MAX_GAP = 0.120
        ref_motion.PERIOD = 0.020
        ref_motion.Cancelled = Cancelled
        ref_motion.GoalTimeout = GoalTimeout
        ref_motion.Plan = Plan
        ref_motion.run = None
        ref_motion.idle_errors = lambda *a, **kw: []

        pkg.ref_native = ref_native
        pkg.ref_motion = ref_motion
        sys.modules.setdefault("dummy_driver", pkg)
        sys.modules.setdefault("dummy_driver.ref_native", ref_native)
        sys.modules.setdefault("dummy_driver.ref_motion", ref_motion)
        return ref_motion.MAX_GAP, ref_motion.PERIOD, Cancelled, RefError


MAX_GAP, PERIOD, Cancelled, RefError = _ensure_driver_imports()
import paced
from paced import PacedSupervisor


@dataclass
class FakeFrame:
    q: tuple = (0.0, -75.0, 180.0, 0.0, 0.0, 0.0)


class FakeUnit:
    def __init__(self, rtt_ms=1.25):
        self.rtt_ms = rtt_ms
        self.sent = 0
        self.stop_confirmed = True


class FakeProc:
    def __init__(self, code=None):
        self._code = code

    def poll(self):
        return self._code

    def kill_with(self, code=1):
        self._code = code


class ScriptedPeer:
    """Thread-safe simulated ROS peer with configurable reply hook & call counters.

    Supports both generic mode (only send/recv) and inbox-hook mode (matching host.Peer).
    """

    def __init__(self, *, handler=None, with_inbox_hook=False, proc=None):
        self.handler = handler
        self.proc = proc
        self.sent = []
        self.recv_calls = []
        self.blocking_recv_calls = 0
        self.nonblocking_recv_calls = 0
        self.timeout_errors = 0
        self._lock = threading.Lock()
        self._inflight = 0
        self.max_inflight = 0
        self.inbox = queue.Queue(16)
        self._on_inbox = None
        self._with_inbox_hook = with_inbox_hook
        if not with_inbox_hook:
            # Hide inbox/set_inbox_callback so PacedSupervisor uses generic path
            self._queue = self.inbox
            del self.inbox
        else:
            self._queue = self.inbox

    def set_inbox_callback(self, callback):
        if not self._with_inbox_hook:
            raise AttributeError("generic peer has no inbox callback")
        self._on_inbox = callback

    def push_raw(self, item):
        self._queue.put(item)
        if self._with_inbox_hook:
            cb = self._on_inbox
            if cb is not None:
                cb()

    def push_after(self, delay_s, item):
        def _deliver():
            if delay_s > 0:
                time.sleep(delay_s)
            self.push_raw(item)

        t = threading.Thread(target=_deliver, daemon=True)
        t.start()
        return t

    def send(self, **message):
        with self._lock:
            self.sent.append(dict(message))
            if message.get("kind") == "feedback":
                self._inflight += 1
                if self._inflight > self.max_inflight:
                    self.max_inflight = self._inflight
        if self.handler is not None:
            self.handler(self, message)

    def mark_acked(self):
        with self._lock:
            if self._inflight > 0:
                self._inflight -= 1

    def recv(self, seconds):
        with self._lock:
            self.recv_calls.append(float(seconds))
            if seconds > 0.0:
                self.blocking_recv_calls += 1
            else:
                self.nonblocking_recv_calls += 1
        try:
            obj = self._queue.get(timeout=seconds)
        except queue.Empty:
            with self._lock:
                self.timeout_errors += 1
            raise TimeoutError("ROS 进程没有按时确认") from None
        if obj is None:
            raise EOFError("ROS 通道已断开或响应无效")
        if isinstance(obj, dict) and obj.get("kind") in ("next", "cancel"):
            self.mark_acked()
        return obj


def _auto_ack_handler(delay_s=0.0):
    def _handle(peer, msg):
        if msg.get("kind") == "feedback":
            idx = msg["index"]
            peer.push_after(delay_s, {"kind": "next", "index": idx})
    return _handle


class TestPacingProbe(unittest.TestCase):
    def test_no_idle_5ms_polling_generic_and_inbox(self):
        """Idle periods must NOT trigger 5ms recv polling spins on either peer type."""
        for use_hook in (False, True):
            with self.subTest(with_inbox_hook=use_hook):
                peer = ScriptedPeer(
                    handler=_auto_ack_handler(0.002),
                    with_inbox_hook=use_hook,
                )
                with PacedSupervisor(peer, feedback_period=0.040, max_gap=0.120) as sup:
                    sup.ack(0, 0.0, FakeFrame(), FakeFrame().q)
                    # Stay idle for 65ms (< 120ms max_gap): old code would do ~13 x 5ms polls
                    time.sleep(0.065)
                    sup.check_active()
                    # Only the initial synchronous ack(0) recv should have blocked so far!
                    self.assertEqual(peer.blocking_recv_calls, 1)
                    self.assertEqual(peer.timeout_errors, 0)
                    sup.finalize()

                self.assertFalse(sup.worker_alive)
                if use_hook:
                    self.assertIsNone(peer._on_inbox)
                    self.assertEqual(peer.blocking_recv_calls, 1)
                else:
                    # 1 blocking recv for ack(0); finalize only adds 1 non-blocking probe
                    self.assertEqual(peer.blocking_recv_calls, 1)

    def test_main_loop_nonblocking_coalescing_single_inflight_and_trace(self):
        """Main loop stays non-blocking while ACK takes 45ms; single in-flight & trace hold."""
        for use_hook in (False, True):
            with self.subTest(with_inbox_hook=use_hook):
                inflight_now = 0
                max_concurrent = 0
                inflight_lock = threading.Lock()

                def slow_handler(peer, msg):
                    nonlocal inflight_now, max_concurrent
                    if msg.get("kind") != "feedback":
                        return
                    idx = msg["index"]
                    with inflight_lock:
                        inflight_now += 1
                        max_concurrent = max(max_concurrent, inflight_now)

                    def _reply():
                        nonlocal inflight_now
                        if idx > 0:
                            time.sleep(0.045)
                        with inflight_lock:
                            inflight_now -= 1
                        peer.push_raw({"kind": "next", "index": idx})

                    threading.Thread(target=_reply, daemon=True).start()

                peer = ScriptedPeer(handler=slow_handler, with_inbox_hook=use_hook)
                unit = FakeUnit(rtt_ms=1.75)
                frame = FakeFrame()
                ack_durations_ms = []

                with PacedSupervisor(
                    peer,
                    feedback_period=0.040,
                    max_gap=0.120,
                    unit=unit,
                ) as sup:
                    sup.ack(0, 0.0, frame, frame.q)
                    t_start = time.perf_counter()
                    for step in range(1, 13):
                        sup.check_active()
                        unit.rtt_ms = 1.0 + step * 0.1
                        t0 = time.perf_counter()
                        sup.ack(step, t0 - t_start, frame, frame.q)
                        ack_durations_ms.append((time.perf_counter() - t0) * 1000.0)
                        time.sleep(0.020)
                    sup.finalize()

                # Main loop ack() calls must never block on 45ms transport RTT
                self.assertLess(max(ack_durations_ms), 15.0)
                # Strictly single in-flight request
                self.assertEqual(max_concurrent, 1)

                m = sup.metrics()
                self.assertTrue(m["paced"])
                self.assertEqual(m["control_steps"], 12)
                self.assertEqual(m["last_acked_step"], 12)
                self.assertEqual(m["last_sent_step"], 12)
                self.assertEqual(m["feedbacks_sent"], m["feedbacks_acked"])
                self.assertGreater(m["coalesced_steps"], 0)
                for key in (
                    "period_ms",
                    "feedback_period_ms",
                    "max_gap_limit_ms",
                    "max_ack_silence_ms",
                    "step_gap_median_ms",
                    "step_gap_p95_ms",
                    "step_gap_max_ms",
                    "ack_median_ms",
                    "ack_max_ms",
                ):
                    self.assertIn(key, m)

                trace = sup.timing_trace()
                # Must be cleanly JSON-serializable
                json.dumps(trace, allow_nan=False)
                self.assertIsNone(trace["terminal_error"])
                self.assertEqual(trace["anomalies"], [])
                self.assertEqual(len(trace["steps"]), 12)
                self.assertIsNone(trace["steps"][0]["gap_ms"])
                for idx_i, st in enumerate(trace["steps"], start=1):
                    self.assertEqual(st["step"], idx_i)
                    self.assertIsInstance(st["t_rel_ms"], float)
                    self.assertAlmostEqual(st["usb_rtt_ms"], round(1.0 + idx_i * 0.1, 3), places=3)
                    self.assertIsNotNone(st["before_step_rel_ms"])
                    self.assertIsNotNone(st["step_exec_ms"])
                    if idx_i > 1:
                        self.assertIsInstance(st["gap_ms"], float)
                        self.assertGreater(st["gap_ms"], 0.0)

                self.assertEqual(len(trace["feedbacks"]), m["feedbacks_sent"])
                for seq_i, fb in enumerate(trace["feedbacks"]):
                    self.assertEqual(fb["seq"], seq_i)
                    self.assertEqual(fb["ack_index"], seq_i)
                    self.assertEqual(fb["ack_kind"], "next")
                    self.assertEqual(fb["status"], "acked")
                    self.assertGreaterEqual(fb["ack_rel_ms"], fb["sent_rel_ms"])
                    self.assertGreaterEqual(fb["ack_rtt_ms"], 0.0)

    def test_usb_rtt_none_when_unavailable_never_fabricated(self):
        peer = ScriptedPeer(handler=_auto_ack_handler(0.001), with_inbox_hook=True)
        frame = FakeFrame()
        with PacedSupervisor(peer, feedback_period=0.020, max_gap=0.120) as sup:
            sup.ack(0, 0.0, frame, frame.q)
            sup.ack(1, 0.02, frame, frame.q)
            sup.ack(2, 0.04, frame, frame.q)
            sup.finalize()
        trace = sup.timing_trace()
        self.assertEqual(len(trace["steps"]), 2)
        for st in trace["steps"]:
            self.assertIsNone(st["usb_rtt_ms"])
            self.assertIsNone(st["step_exec_ms"])

    def test_early_ack_before_send_rejected_never_treated_as_fresh(self):
        """An ACK for seq=1 arriving BEFORE seq=1 is sent must fail closed, never match."""
        for use_hook in (False, True):
            with self.subTest(with_inbox_hook=use_hook):
                def only_ack_zero(peer, msg):
                    if msg.get("kind") == "feedback" and msg["index"] == 0:
                        peer.push_raw({"kind": "next", "index": 0})

                peer = ScriptedPeer(handler=only_ack_zero, with_inbox_hook=use_hook)
                frame = FakeFrame()
                with PacedSupervisor(peer, feedback_period=0.040, max_gap=0.120) as sup:
                    sup.ack(0, 0.0, frame, frame.q)
                    # Inject early ACK for seq=1 BEFORE seq=1 is ever sent
                    peer.push_raw({"kind": "next", "index": 1})
                    time.sleep(0.010)
                    with self.assertRaises(RefError):
                        sup.ack(1, 0.02, frame, frame.q)
                        sup.finalize()

                # seq=1 must NOT have been accepted as fresh!
                self.assertEqual(sup.feedbacks_acked, 1)
                self.assertEqual(len(peer.sent), 1)
                trace = sup.timing_trace()
                self.assertIsNotNone(trace["terminal_error"])
                self.assertEqual(trace["terminal_error"]["type"], "RefError")
                self.assertTrue(any(a["reason"] == "unsolicited_ack" for a in trace["anomalies"]))

    def test_early_ack_during_cooldown_rejected(self):
        """An early ACK for seq=2 arriving during cooldown after seq=1 must fail closed."""
        for use_hook in (False, True):
            with self.subTest(with_inbox_hook=use_hook):
                peer = ScriptedPeer(handler=_auto_ack_handler(0.001), with_inbox_hook=use_hook)
                frame = FakeFrame()
                with PacedSupervisor(peer, feedback_period=0.050, max_gap=0.120) as sup:
                    sup.ack(0, 0.0, frame, frame.q)
                    sup.ack(1, 0.02, frame, frame.q)
                    # Wait for seq=1 to be sent and ACKed
                    deadline = time.perf_counter() + 0.1
                    while sup.feedbacks_acked < 2 and time.perf_counter() < deadline:
                        time.sleep(0.002)
                    self.assertEqual(sup.feedbacks_acked, 2)
                    # Now in cooldown (inflight is None); inject early ACK for seq=2
                    peer.push_raw({"kind": "next", "index": 2})
                    with self.assertRaises(RefError):
                        sup.ack(2, 0.04, frame, frame.q)
                        sup.finalize()

                self.assertEqual(sup.feedbacks_acked, 2)
                trace = sup.timing_trace()
                self.assertEqual(trace["terminal_error"]["type"], "RefError")

    def test_duplicate_ack_rejected(self):
        """Duplicate ACK arriving back-to-back with a valid ACK must fail closed."""
        for use_hook in (False, True):
            with self.subTest(with_inbox_hook=use_hook):
                def dup_handler(peer, msg):
                    if msg.get("kind") != "feedback":
                        return
                    idx = msg["index"]
                    peer.push_raw({"kind": "next", "index": idx})
                    if idx == 1:
                        peer.push_raw({"kind": "next", "index": 1})

                peer = ScriptedPeer(handler=dup_handler, with_inbox_hook=use_hook)
                frame = FakeFrame()
                with PacedSupervisor(peer, feedback_period=0.020, max_gap=0.120) as sup:
                    sup.ack(0, 0.0, frame, frame.q)
                    sup.ack(1, 0.02, frame, frame.q)
                    with self.assertRaises(RefError):
                        sup.finalize()

                trace = sup.timing_trace()
                self.assertEqual(trace["terminal_error"]["type"], "RefError")
                self.assertTrue(trace["anomalies"])

    def test_out_of_order_and_malformed_acks_rejected(self):
        bad_answers = [
            {"kind": "next", "index": 2},
            {"kind": "next", "index": 0},
            {"kind": "next", "index": True},
            {"kind": "next", "index": 1, "extra": 99},
            "not-a-dict",
        ]
        for bad in bad_answers:
            for use_hook in (False, True):
                with self.subTest(bad=bad, with_inbox_hook=use_hook):
                    def handler(peer, msg):
                        if msg.get("kind") != "feedback":
                            return
                        if msg["index"] == 0:
                            peer.push_raw({"kind": "next", "index": 0})
                        else:
                            peer.push_raw(bad)

                    peer = ScriptedPeer(handler=handler, with_inbox_hook=use_hook)
                    frame = FakeFrame()
                    with PacedSupervisor(peer, feedback_period=0.020, max_gap=0.120) as sup:
                        sup.ack(0, 0.0, frame, frame.q)
                        sup.ack(1, 0.02, frame, frame.q)
                        with self.assertRaises(RefError):
                            sup.finalize()
                    self.assertEqual(sup.feedbacks_acked, 1)
                    self.assertEqual(sup.timing_trace()["terminal_error"]["type"], "RefError")

    def test_last_frame_flush_and_last_frame_cancel_never_lost(self):
        """finalize() must flush coalesced final frame and honor last-frame cancel."""
        for use_hook in (False, True):
            with self.subTest(case="last_frame_cancel", with_inbox_hook=use_hook):
                def cancel_on_second(peer, msg):
                    if msg.get("kind") != "feedback":
                        return
                    idx = msg["index"]
                    if idx == 2:
                        peer.push_after(0.005, {"kind": "cancel", "index": 2})
                    else:
                        peer.push_after(0.002, {"kind": "next", "index": idx})

                peer = ScriptedPeer(handler=cancel_on_second, with_inbox_hook=use_hook)
                frame = FakeFrame()
                with PacedSupervisor(peer, feedback_period=0.050, max_gap=0.120) as sup:
                    sup.ack(0, 0.0, frame, frame.q)
                    sup.ack(1, 0.02, frame, frame.q)
                    deadline = time.perf_counter() + 0.1
                    while sup.feedbacks_acked < 2 and time.perf_counter() < deadline:
                        time.sleep(0.002)
                    # Step 2 arrives during 50ms cooldown (not yet sent until finalize flushes it)
                    sup.ack(2, 0.03, frame, frame.q)
                    with self.assertRaises(Cancelled):
                        sup.finalize()

                trace = sup.timing_trace()
                self.assertEqual(trace["terminal_error"]["type"], "Cancelled")
                self.assertEqual(trace["feedbacks"][-1]["ack_kind"], "cancel")
                self.assertEqual(trace["feedbacks"][-1]["status"], "cancelled")

    def test_disconnect_and_proc_exit_fail_closed(self):
        for use_hook in (False, True):
            with self.subTest(mode="eof", with_inbox_hook=use_hook):
                def drop_after_zero(peer, msg):
                    if msg.get("kind") == "feedback":
                        if msg["index"] == 0:
                            peer.push_raw({"kind": "next", "index": 0})
                        else:
                            peer.push_after(0.005, None)

                peer = ScriptedPeer(handler=drop_after_zero, with_inbox_hook=use_hook)
                frame = FakeFrame()
                with PacedSupervisor(peer, feedback_period=0.020, max_gap=0.120) as sup:
                    sup.ack(0, 0.0, frame, frame.q)
                    sup.ack(1, 0.02, frame, frame.q)
                    with self.assertRaises(EOFError):
                        sup.finalize()
                self.assertEqual(sup.timing_trace()["terminal_error"]["type"], "EOFError")

        # Dead proc detected fail-closed
        proc = FakeProc(code=None)
        peer = ScriptedPeer(handler=_auto_ack_handler(0.001), with_inbox_hook=True, proc=proc)
        frame = FakeFrame()
        with PacedSupervisor(peer, feedback_period=0.020, max_gap=0.120) as sup:
            sup.ack(0, 0.0, frame, frame.q)
            proc.kill_with(1)
            with self.assertRaises(EOFError):
                sup.check_active()
        self.assertEqual(sup.timing_trace()["terminal_error"]["type"], "EOFError")

    def test_120ms_silence_stall_fail_closed_and_late_ack_never_fresh(self):
        for use_hook in (False, True):
            with self.subTest(with_inbox_hook=use_hook):
                def stall_on_seq1(peer, msg):
                    if msg.get("kind") != "feedback":
                        return
                    if msg["index"] == 0:
                        peer.push_raw({"kind": "next", "index": 0})
                    elif msg["index"] == 1:
                        # Exceeds 120ms max_gap (like ref_action.py's 175ms stall)
                        peer.push_after(0.165, {"kind": "next", "index": 1})

                peer = ScriptedPeer(handler=stall_on_seq1, with_inbox_hook=use_hook)
                frame = FakeFrame()
                with PacedSupervisor(peer, feedback_period=0.040, max_gap=0.120) as sup:
                    sup.ack(0, 0.0, frame, frame.q)
                    with self.assertRaises(TimeoutError):
                        for step in range(1, 15):
                            sup.check_active()
                            sup.ack(step, step * 0.02, frame, frame.q)
                            time.sleep(0.020)
                        sup.finalize()

                self.assertEqual(sup.feedbacks_sent, 2)
                self.assertEqual(sup.feedbacks_acked, 1)
                trace = sup.timing_trace()
                self.assertEqual(trace["terminal_error"]["type"], "TimeoutError")
                self.assertGreaterEqual(len(trace["steps"]), 1)
                self.assertEqual(trace["feedbacks"][1]["seq"], 1)
                self.assertIsNone(trace["feedbacks"][1]["ack_index"])
                self.assertIn(trace["feedbacks"][1]["status"], ("timeout", "late"))

    def test_safety_parameter_guards_preserved(self):
        peer = ScriptedPeer(handler=_auto_ack_handler(0.001), with_inbox_hook=True)
        with self.assertRaises(RefError):
            PacedSupervisor(peer, mode="live")
        with self.assertRaises(RefError):
            PacedSupervisor(peer, mode="preview")
        with self.assertRaises(ValueError):
            PacedSupervisor(peer, max_gap=0.121)
        with self.assertRaises(ValueError):
            PacedSupervisor(peer, max_gap=0.0)
        with self.assertRaises(ValueError):
            PacedSupervisor(peer, feedback_period=0.061, max_gap=0.120)
        with self.assertRaises(ValueError):
            PacedSupervisor(peer, poll_slice=0.0)

    def test_host_connected_records_timing_trace_on_success_and_failure(self):
        """Verify host._connected(..., paced=True) populates record['timing_trace']."""
        import host

        class MockHostPeer(ScriptedPeer):
            def __init__(self, *, cancel_on=None):
                super().__init__(handler=self._handle, with_inbox_hook=True)
                self._cancel_on = cancel_on
                self.closed = False
                self.push_raw({"kind": "ready", "mode": "simulate", "action": "/dummy_ref_sim/fjt"})
                self.push_raw(
                    {
                        "kind": "goal",
                        "plan": {
                            "names": ["J1", "J2", "J3", "J4", "J5", "J6"],
                            "seconds": [0.0, 0.2],
                            "degrees": [
                                [0.0, -75.0, 180.0, 0.0, 0.0, 0.0],
                                [0.5, -75.0, 180.0, 0.0, 0.0, 0.0],
                            ],
                            "path_deg": [2.0] * 6,
                            "goal_deg": [0.25] * 6,
                            "settle_s": 2.0,
                        },
                    }
                )

            def _handle(self, peer, msg):
                if msg.get("kind") == "feedback":
                    idx = msg["index"]
                    if self._cancel_on is not None and idx == self._cancel_on:
                        peer.push_after(0.002, {"kind": "cancel", "index": idx})
                    else:
                        peer.push_after(0.002, {"kind": "next", "index": idx})
                elif msg.get("kind") == "result":
                    status_code = 5 if msg.get("status") == "cancel" else 4
                    peer.push_raw({"kind": "verified", "status": status_code})

            def close(self):
                self.closed = True
                return 0

        def fake_run(unit, plan, acknowledge, *, before_step=None):
            frame = FakeFrame()
            acknowledge(0, 0.0, frame, frame.q)
            for step in range(1, 5):
                if before_step is not None:
                    before_step()
                unit.rtt_ms = 0.8 + 0.1 * step
                unit.sent += 1
                acknowledge(step, step * 0.02, frame, frame.q)
                time.sleep(0.020)
            return dict(
                commands=4,
                final_deg=frame.q,
                peak_error_deg=0.01,
                max_gap_ms=20.5,
                max_rtt_ms=1.2,
                watchdog_ms=200,
                stream_idle=True,
            )

        # 1. Success path
        unit_ok = FakeUnit(rtt_ms=0.9)
        peer_ok = MockHostPeer()
        with mock.patch.object(host, "Peer", return_value=peer_ok), \
             mock.patch.object(host, "run", side_effect=fake_run), \
             mock.patch.object(host.Plan, "from_dict", side_effect=lambda d: d):
            rec_ok = host._connected("simulate", "success", None, None, unit_ok, local=True, paced=True)

        self.assertEqual(rec_ok["status"], "ok")
        self.assertTrue(rec_ok["test_passed"])
        self.assertIn("timing_trace", rec_ok)
        self.assertEqual(len(rec_ok["timing_trace"]["steps"]), 4)
        self.assertIsNone(rec_ok["timing_trace"]["terminal_error"])
        self.assertGreaterEqual(len(rec_ok["timing_trace"]["feedbacks"]), 2)
        self.assertIsNone(peer_ok._on_inbox)

        # 2. Failure/cancel path still has diagnosable timing_trace
        unit_cancel = FakeUnit(rtt_ms=1.1)
        peer_cancel = MockHostPeer(cancel_on=1)
        with mock.patch.object(host, "Peer", return_value=peer_cancel), \
             mock.patch.object(host, "run", side_effect=fake_run), \
             mock.patch.object(host.Plan, "from_dict", side_effect=lambda d: d):
            rec_cancel = host._connected("simulate", "cancel", None, None, unit_cancel, local=True, paced=True)

        self.assertEqual(rec_cancel["status"], "cancel")
        self.assertTrue(rec_cancel["test_passed"])
        self.assertIn("timing_trace", rec_cancel)
        self.assertEqual(rec_cancel["timing_trace"]["terminal_error"]["type"], "Cancelled")
        self.assertTrue(rec_cancel["timing_trace"]["feedbacks"])

    def test_host_peer_read_invokes_inbox_callback_on_msg_and_eof(self):
        """Verify host.Peer._read wakes inbox callback on real message and EOF without altering recv."""
        import host

        peer = object.__new__(host.Peer)
        peer.proc = types.SimpleNamespace(
            stdout=io.BytesIO(b'{"kind":"next","index":0}\n')
        )
        peer.inbox = queue.Queue(4)
        peer._on_inbox = None

        wakes = []
        peer.set_inbox_callback(lambda: wakes.append(time.perf_counter()))
        host.Peer._read(peer)

        self.assertEqual(len(wakes), 2)  # 1 for JSON message + 1 for EOF None
        self.assertEqual(peer.recv(0.1), {"kind": "next", "index": 0})
        with self.assertRaises(EOFError):
            peer.recv(0.1)


if __name__ == "__main__":
    unittest.main()
