"""Offline test suite & repeatable metrics runner for simulation-only --paced mode.

Uses a local in-memory fake ROS peer and the real C++ firmware twin (``twin.Model``)
plus ``dummy_driver.ref_motion.run`` — zero ROS2, SSH, USB, network, or hardware.

Usage (from ros2_ws/native_ref):
    python -m unittest -v test_paced_offline.py
    python test_paced_offline.py --bench
"""
import json
import math
from pathlib import Path
import queue
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
DRIVER_SRC = HERE.parent / "src" / "dummy_driver"
if str(DRIVER_SRC) not in sys.path:
    sys.path.insert(0, str(DRIVER_SRC))

from dummy_driver.checks import NAMES, REST, Frame, delta_deg, within
from dummy_driver.ref_motion import MAX_GAP, Cancelled, Plan, run
from dummy_driver.ref_native import RefError
import host
from paced import PacedSupervisor
from twin import Model


def cosine_plan(duration_s=1.0, amplitude_deg=1.0):
    """Same smooth J1 cosine trajectory used by ref_action --demo success/cancel/stall."""
    steps = 20
    times = [duration_s * i / steps for i in range(steps + 1)]
    degrees = [
        [0.5 * amplitude_deg * (1.0 - math.cos(math.pi * i / steps)), *REST[1:]]
        for i in range(steps + 1)
    ]
    return Plan.from_dict(
        dict(
            names=list(NAMES),
            seconds=times,
            degrees=degrees,
            path_deg=[2.0] * 6,
            goal_deg=[0.25] * 6,
            settle_s=2.0,
        )
    )


def moveit_plan():
    raw = json.loads((HERE / "native_motion.json").read_text(encoding="utf8"))
    return Plan.from_dict(raw)


class FakeFeedbackPeer:
    """In-memory fake ROS feedback peer for direct PacedSupervisor + ref_motion.run tests."""

    def __init__(
        self,
        *,
        rtt_s=0.0,
        initial_rtt_s=0.002,
        handler=None,
        fail_send_on_index=None,
        send_error=None,
        disconnect_on_index=None,
        drop_ack_on_index=None,
    ):
        self.rtt_s = rtt_s
        self.initial_rtt_s = initial_rtt_s
        self.handler = handler
        self.fail_send_on_index = fail_send_on_index
        self.send_error = send_error or BrokenPipeError("simulated pipe break")
        self.disconnect_on_index = disconnect_on_index
        self.drop_ack_on_index = drop_ack_on_index

        self.received = []
        self.inbox = queue.Queue()
        self._lock = threading.Lock()
        self._timers = []
        self._closed = False

    def _schedule(self, delay_s, item):
        if delay_s <= 0.0:
            self.inbox.put(item)
            return

        def deliver():
            if not self._closed:
                self.inbox.put(item)

        t = threading.Timer(delay_s, deliver)
        t.daemon = True
        with self._lock:
            if not self._closed:
                self._timers.append(t)
                t.start()

    def send(self, **message):
        self.received.append(message)
        if message.get("kind") != "feedback":
            return
        idx = message["index"]
        if self.fail_send_on_index is not None and idx == self.fail_send_on_index:
            raise self.send_error
        if self.disconnect_on_index is not None and idx == self.disconnect_on_index:
            self._schedule(0.002, None)
            return
        if self.drop_ack_on_index is not None and idx == self.drop_ack_on_index:
            return
        if self.handler is not None:
            replies = self.handler(message)
            if replies is None:
                return
            if isinstance(replies, tuple) and len(replies) == 2 and isinstance(replies[0], (int, float)):
                replies = [replies]
            for delay_s, item in replies:
                self._schedule(delay_s, item)
            return
        delay_s = self.initial_rtt_s if idx == 0 else self.rtt_s
        self._schedule(delay_s, {"kind": "next", "index": idx})

    def recv(self, seconds):
        try:
            item = self.inbox.get(timeout=seconds)
        except queue.Empty:
            raise TimeoutError("ROS 进程没有按时确认") from None
        if item is None:
            raise EOFError("ROS 通道已断开或响应无效")
        return item

    def close(self):
        with self._lock:
            self._closed = True
            timers = list(self._timers)
        for t in timers:
            t.cancel()
        for t in timers:
            if t.is_alive():
                t.join(timeout=0.5)


class FakeHostPeer:
    """Drop-in offline replacement for host.Peer speaking the full ref_action protocol."""

    def __init__(self, mode, demo, local=False, *, rtt_s=0.035):
        if demo and mode != "simulate":
            raise ValueError("不能在实机调用测试客户端")
        self.mode = mode
        self.demo = demo
        self.local = local
        self.rtt_s = rtt_s
        self.latencies = []
        self.inbox = queue.Queue(2)
        self._to_ros = queue.Queue()
        self._closed = threading.Event()
        self._rc = 0
        self.proc = None
        self.feedback_indices = []
        self._thread = threading.Thread(target=self._ros_loop, name="fake-ros-peer", daemon=True)
        self._thread.start()

    def _put_host(self, msg):
        while not self._closed.is_set():
            try:
                self.inbox.put(msg, timeout=0.05)
                return
            except queue.Full:
                continue

    def _ros_loop(self):
        try:
            plan = moveit_plan() if self.demo == "moveit" else cosine_plan()
            self._put_host(
                {
                    "kind": "ready",
                    "mode": self.mode,
                    "action": "/dummy_ref_sim/follow_joint_trajectory",
                }
            )
            self._put_host({"kind": "goal", "plan": plan.as_dict()})

            expected = 0
            cancel_requested = False
            feedback_count = 0
            max_err = 0.0
            result_msg = None

            while not self._closed.is_set():
                try:
                    msg = self._to_ros.get(timeout=0.05)
                except queue.Empty:
                    continue
                if msg is None:
                    self._rc = 1
                    return
                if msg.get("kind") == "result":
                    result_msg = msg
                    break
                if msg.get("kind") != "feedback" or msg.get("index") != expected:
                    self._rc = 2
                    return
                self.feedback_indices.append(expected)
                err = delta_deg(msg["target"], msg["actual"])
                if err > max_err:
                    max_err = err
                if expected > 0 and self.rtt_s > 0.0:
                    time.sleep(self.rtt_s)
                if self.demo == "cancel" and expected >= 5:
                    cancel_requested = True
                if not cancel_requested:
                    feedback_count += 1
                if self.demo == "stall" and expected == 5:
                    time.sleep(0.175)
                self._put_host(
                    {
                        "kind": "cancel" if cancel_requested else "next",
                        "index": expected,
                    }
                )
                expected += 1

            if result_msg is None:
                self._rc = 3
                return

            state = result_msg.get("status")
            if state == "ok" and expected > 1 and self.mode != "preview":
                ros_status = 5 if cancel_requested else 4
                code = -1 if cancel_requested else 0
            elif state == "cancel" and cancel_requested:
                ros_status = 5
                code = 0
            else:
                ros_status = 6
                code = -4
            if self.demo:
                self._put_host(
                    {
                        "kind": "verified",
                        "status": ros_status,
                        "code": code,
                        "detail": result_msg.get("detail", ""),
                        "feedback": feedback_count,
                        "max_error_deg": round(max_err, 5),
                    }
                )
        finally:
            try:
                self.inbox.put(None, timeout=0.2)
            except queue.Full:
                pass

    def recv(self, seconds):
        try:
            obj = self.inbox.get(timeout=seconds)
        except queue.Empty:
            raise TimeoutError("ROS 进程没有按时确认") from None
        if obj is None:
            raise EOFError("ROS 通道已断开或响应无效")
        return obj

    def send(self, **message):
        self._to_ros.put(message)

    def ack(self, index, elapsed, frame, target):
        start = time.perf_counter()
        self.send(kind="feedback", index=index, elapsed=elapsed, actual=frame.q, target=target)
        answer = self.recv(MAX_GAP if index else 0.8)
        if index:
            self.latencies.append((time.perf_counter() - start) * 1000.0)
        if answer == dict(kind="cancel", index=index):
            raise Cancelled()
        if answer != dict(kind="next", index=index):
            raise RefError("ROS 确认顺序不符")

    def close(self):
        self._to_ros.put(None)
        self._thread.join(timeout=3.0)
        self._closed.set()
        if self._thread.is_alive():
            raise RuntimeError("假 ROS 线程未正常退出")
        return self._rc


def _dummy_frame(seq=1):
    return Frame(tick=1000 * (seq + 1), seq=seq, flags=0x7E03, state=1, fault=0, age_ms=2, q=REST)


class PacedOfflineTests(unittest.TestCase):
    def test_mode_and_threshold_guards(self):
        peer = FakeFeedbackPeer()
        try:
            with self.assertRaises(RefError):
                PacedSupervisor(peer, mode="live")
            with self.assertRaises(RefError):
                PacedSupervisor(peer, mode="preview")
            with self.assertRaises(ValueError):
                PacedSupervisor(peer, mode="simulate", max_gap=0.121)
            with self.assertRaises(ValueError):
                PacedSupervisor(peer, mode="simulate", max_gap=0.0)
            with self.assertRaises(ValueError):
                PacedSupervisor(peer, mode="simulate", feedback_period=0.061)
            with self.assertRaises(ValueError):
                PacedSupervisor(peer, mode="simulate", feedback_period=-0.001)

            plan = cosine_plan()
            with self.assertRaises(RefError):
                host.supervise("live", None, reviewed=plan, paced=True)
            with tempfile.TemporaryDirectory() as tmp:
                with self.assertRaises(RefError):
                    host.supervise("preview", None, preview_file=Path(tmp) / "out.json", paced=True)

            # CLI argparse rejects --paced outside --simulate
            for argv in (
                ["host.py", "--inspect", "--paced"],
                ["host.py", "--preview", "out.json", "--paced"],
                ["host.py", "--execute-reviewed", "plan.json", "--paced"],
            ):
                with mock.patch.object(sys, "argv", argv):
                    with self.assertRaises(SystemExit) as cm:
                        host.main()
                    self.assertEqual(cm.exception.code, 2)
        finally:
            peer.close()

    def test_initial_ack_required_before_start(self):
        plan = cosine_plan()
        cases = [
            ("timeout", dict(drop_ack_on_index=0), TimeoutError),
            ("cancel", dict(handler=lambda m: (0.002, {"kind": "cancel", "index": 0})), Cancelled),
            ("wrong_index", dict(handler=lambda m: (0.002, {"kind": "next", "index": 1})), RefError),
            ("disconnect", dict(disconnect_on_index=0), EOFError),
        ]
        for label, peer_kwargs, expected_exc in cases:
            with self.subTest(case=label):
                model = Model(realtime=True)
                peer = FakeFeedbackPeer(**peer_kwargs)
                try:
                    unit = model.device()
                    with PacedSupervisor(peer, mode="simulate", initial_timeout=0.08) as sup:
                        with self.assertRaises(expected_exc):
                            run(unit, plan, sup.ack)
                    self.assertEqual(unit.sent, 0)
                    self.assertFalse(unit.attempted)
                    self.assertFalse(sup.worker_alive)
                finally:
                    peer.close()
                    model.close()

    def test_success_low_jitter_under_ssh_rtt(self):
        plan = cosine_plan()
        model = Model(realtime=True)
        peer = FakeFeedbackPeer(rtt_s=0.055)
        try:
            unit = model.device()
            with PacedSupervisor(peer, mode="simulate", feedback_period=0.040) as sup:
                metrics = run(unit, plan, sup.ack)
                sup.finalize()
                sup_metrics = sup.metrics()
            self.assertFalse(sup.worker_alive)
            self.assertTrue(unit.stop_confirmed)
            self.assertTrue(metrics["stream_idle"])
            self.assertGreaterEqual(metrics["commands"], 40)
            self.assertLess(metrics["max_gap_ms"], 120.0)
            self.assertLess(sup_metrics["step_gap_median_ms"], 30.0)
            self.assertLess(sup_metrics["feedbacks_sent"], metrics["commands"])
            self.assertGreater(sup_metrics["coalesced_steps"], 0)
            self.assertEqual(sup_metrics["feedbacks_sent"], sup_metrics["feedbacks_acked"])
            self.assertLess(sup_metrics["max_ack_silence_ms"], 120.0)
            self.assertEqual(sup_metrics["last_acked_step"], metrics["commands"])
            indices = [m["index"] for m in peer.received]
            self.assertEqual(indices, list(range(len(indices))))
        finally:
            peer.close()
            model.close()

    def test_moveit_trajectory_paced(self):
        plan = moveit_plan()
        model = Model(realtime=True)
        peer = FakeFeedbackPeer(rtt_s=0.045)
        try:
            unit = model.device()
            with PacedSupervisor(peer, mode="simulate", feedback_period=0.040) as sup:
                metrics = run(unit, plan, sup.ack)
                sup.finalize()
                sup_metrics = sup.metrics()
            self.assertFalse(sup.worker_alive)
            self.assertTrue(unit.stop_confirmed)
            self.assertTrue(metrics["stream_idle"])
            self.assertTrue(within(plan.positions[-1], metrics["final_deg"], plan.goal))
            self.assertGreaterEqual(metrics["commands"], 30)
            self.assertLess(sup_metrics["step_gap_median_ms"], 30.0)
            self.assertLess(sup_metrics["feedbacks_sent"], metrics["commands"])
            self.assertEqual(sup_metrics["feedbacks_sent"], sup_metrics["feedbacks_acked"])
            self.assertEqual(sup_metrics["last_acked_step"], metrics["commands"])
        finally:
            peer.close()
            model.close()

    def test_cancel_mid_trajectory(self):
        plan = cosine_plan()
        model = Model(realtime=True)

        def on_fb(msg):
            idx = msg["index"]
            kind = "cancel" if idx >= 5 else "next"
            return (0.002 if idx == 0 else 0.025, {"kind": kind, "index": idx})

        peer = FakeFeedbackPeer(handler=on_fb)
        try:
            unit = model.device()
            with PacedSupervisor(peer, mode="simulate", feedback_period=0.040) as sup:
                with self.assertRaises(Cancelled):
                    run(unit, plan, sup.ack)
                sup_metrics = sup.metrics()
            self.assertFalse(sup.worker_alive)
            self.assertTrue(unit.stop_confirmed)
            self.assertGreater(unit.sent, 0)
            self.assertLess(unit.sent, 35)
            self.assertEqual(sup_metrics["feedbacks_acked"], 5)
        finally:
            peer.close()
            model.close()

    def test_cancel_on_last_frame_not_missed(self):
        # Variant 1: Coalesced final frame flushed by finalize() gets cancel -> must NOT fake ok.
        def cancel_on_idx2(msg):
            idx = msg["index"]
            kind = "cancel" if idx == 2 else "next"
            return (0.002, {"kind": kind, "index": idx})

        peer1 = FakeFeedbackPeer(handler=cancel_on_idx2)
        try:
            with PacedSupervisor(peer1, mode="simulate", feedback_period=0.050) as sup:
                sup.ack(0, 0.0, _dummy_frame(0), REST)
                sup.ack(1, 0.02, _dummy_frame(1), REST)
                time.sleep(0.015)  # index=1 acked, still inside 50ms feedback_period
                sup.ack(2, 0.04, _dummy_frame(2), REST)  # coalesced/unsent until finalize()
                with self.assertRaises(Cancelled):
                    sup.finalize()
            self.assertFalse(sup.worker_alive)
            self.assertEqual([m["index"] for m in peer1.received], [0, 1, 2])
        finally:
            peer1.close()

        # Variant 2: Final frame still in-flight when finalize() starts -> cancel caught.
        def slow_cancel_on_idx1(msg):
            idx = msg["index"]
            if idx == 0:
                return (0.002, {"kind": "next", "index": 0})
            return (0.040, {"kind": "cancel", "index": idx})

        peer2 = FakeFeedbackPeer(handler=slow_cancel_on_idx1)
        try:
            with PacedSupervisor(peer2, mode="simulate", feedback_period=0.040) as sup:
                sup.ack(0, 0.0, _dummy_frame(0), REST)
                sup.ack(1, 0.02, _dummy_frame(1), REST)
                with self.assertRaises(Cancelled):
                    sup.finalize()
            self.assertFalse(sup.worker_alive)
        finally:
            peer2.close()

        # Variant 3: Real C++ Model trajectory where cancel arrives at target time.
        plan = cosine_plan(duration_s=0.6, amplitude_deg=0.5)
        model = Model(realtime=True)

        def cancel_at_end(msg):
            idx = msg["index"]
            if idx == 0:
                return (0.002, {"kind": "next", "index": 0})
            kind = "cancel" if msg["elapsed"] >= plan.times[-1] else "next"
            return (0.015, {"kind": kind, "index": idx})

        peer3 = FakeFeedbackPeer(handler=cancel_at_end)
        try:
            unit = model.device()
            with PacedSupervisor(peer3, mode="simulate", feedback_period=0.040) as sup:
                with self.assertRaises(Cancelled):
                    run(unit, plan, sup.ack)
                    sup.finalize()
            self.assertFalse(sup.worker_alive)
            self.assertTrue(unit.stop_confirmed)
        finally:
            peer3.close()
            model.close()

    def test_stall_175ms_on_feedback_5_safe_stop(self):
        plan = cosine_plan()
        model = Model(realtime=True)

        def stall_on_5(msg):
            idx = msg["index"]
            delay = 0.175 if idx == 5 else (0.002 if idx == 0 else 0.010)
            return (delay, {"kind": "next", "index": idx})

        peer = FakeFeedbackPeer(handler=stall_on_5)
        try:
            unit = model.device()
            with PacedSupervisor(peer, mode="simulate", feedback_period=0.040) as sup:
                with self.assertRaises(TimeoutError):
                    run(unit, plan, sup.ack)
                sup_metrics = sup.metrics()
            self.assertFalse(sup.worker_alive)
            self.assertTrue(unit.stop_confirmed)
            self.assertEqual(sup_metrics["feedbacks_sent"], 6)
            self.assertEqual(sup_metrics["feedbacks_acked"], 5)
            self.assertGreaterEqual(unit.sent, max(5, sup_metrics["last_sent_step"]))
            self.assertLessEqual(unit.sent - sup_metrics["last_sent_step"], 7)
            self.assertLess(unit.sent, 40)
            # Confirm late ACK #5 arrives eventually and was never accepted into feedbacks_acked.
            if sup.discarded_late_ack is None:
                late = peer.recv(0.5)
                self.assertEqual(late, {"kind": "next", "index": 5})
            else:
                self.assertEqual(sup.discarded_late_ack, 5)
        finally:
            peer.close()
            model.close()

    def test_out_of_order_replay_and_duplicate_acks_rejected(self):
        plan = cosine_plan()
        cases = [
            (
                "wrong_index_replay",
                lambda m: (0.005, {"kind": "next", "index": 1 if m["index"] == 2 else m["index"]}),
            ),
            (
                "duplicate_unsolicited_ack",
                lambda m: (
                    [(0.005, {"kind": "next", "index": 2}), (0.012, {"kind": "next", "index": 2})]
                    if m["index"] == 2
                    else (0.005, {"kind": "next", "index": m["index"]})
                ),
            ),
            (
                "unknown_kind",
                lambda m: (0.005, {"kind": "heartbeat", "index": 2})
                if m["index"] == 2
                else (0.005, {"kind": "next", "index": m["index"]}),
            ),
        ]
        for label, handler in cases:
            with self.subTest(case=label):
                model = Model(realtime=True)
                peer = FakeFeedbackPeer(handler=handler)
                try:
                    unit = model.device()
                    with PacedSupervisor(peer, mode="simulate", feedback_period=0.040) as sup:
                        with self.assertRaises(RefError):
                            run(unit, plan, sup.ack)
                    self.assertFalse(sup.worker_alive)
                    self.assertTrue(unit.stop_confirmed)
                finally:
                    peer.close()
                    model.close()

    def test_disconnect_and_send_exception_not_swallowed(self):
        plan = cosine_plan()

        # Disconnect (EOF) mid-motion
        model1 = Model(realtime=True)
        peer1 = FakeFeedbackPeer(rtt_s=0.005, disconnect_on_index=2)
        try:
            unit1 = model1.device()
            with PacedSupervisor(peer1, mode="simulate", feedback_period=0.040) as sup:
                with self.assertRaises(EOFError):
                    run(unit1, plan, sup.ack)
            self.assertFalse(sup.worker_alive)
            self.assertTrue(unit1.stop_confirmed)
        finally:
            peer1.close()
            model1.close()

        # Send exception inside worker thread must propagate, never be swallowed
        model2 = Model(realtime=True)
        peer2 = FakeFeedbackPeer(
            rtt_s=0.005,
            fail_send_on_index=2,
            send_error=BrokenPipeError("injected write fault"),
        )
        try:
            unit2 = model2.device()
            with PacedSupervisor(peer2, mode="simulate", feedback_period=0.040) as sup:
                with self.assertRaises(BrokenPipeError):
                    run(unit2, plan, sup.ack)
            self.assertFalse(sup.worker_alive)
            self.assertTrue(unit2.stop_confirmed)
        finally:
            peer2.close()
            model2.close()

    def test_host_supervise_integration_all_demos_and_default_mode(self):
        # Verify paced=True across all 4 demos with simulated cross-system RTT
        for demo, rtt_s in (("success", 0.045), ("moveit", 0.045), ("cancel", 0.025), ("stall", 0.010)):
            with self.subTest(mode="paced", demo=demo):
                factory = lambda mode, d, local=False, _r=rtt_s: FakeHostPeer(mode, d, local, rtt_s=_r)
                with mock.patch.object(host, "Peer", side_effect=factory):
                    rec = host.supervise("simulate", demo, local=True, paced=True)
                self.assertTrue(rec["test_passed"], msg=json.dumps(rec, ensure_ascii=False))
                self.assertTrue(rec["paced"])
                self.assertTrue(rec["stopped_and_confirmed"])
                if demo in ("success", "moveit"):
                    self.assertEqual(rec["status"], "ok")
                    self.assertLess(rec["step_gap_median_ms"], 30.0)
                    self.assertLess(rec["feedbacks_sent"], rec["commands"])
                elif demo == "cancel":
                    self.assertEqual(rec["status"], "cancel")
                    self.assertLess(rec["transmitted"], 35)
                elif demo == "stall":
                    self.assertEqual(rec["status"], "fault")
                    self.assertEqual(rec["discarded_late_ack"], 5)
                    self.assertEqual(rec["feedbacks_sent"], 6)
                    self.assertEqual(rec["feedbacks_acked"], 5)

        # Verify default synchronous mode (paced=False) remains completely intact
        for demo in ("success", "stall"):
            with self.subTest(mode="default", demo=demo):
                factory = lambda mode, d, local=False: FakeHostPeer(mode, d, local, rtt_s=0.005)
                with mock.patch.object(host, "Peer", side_effect=factory):
                    rec = host.supervise("simulate", demo, local=True, paced=False)
                self.assertTrue(rec["test_passed"], msg=json.dumps(rec, ensure_ascii=False))
                self.assertNotIn("paced", rec)
                if demo == "stall":
                    self.assertEqual(rec["transmitted"], 5)
                    self.assertEqual(rec["discarded_late_ack"], 5)


def run_benchmark():
    """Run repeatable offline metrics comparison across success/moveit/cancel/stall."""
    scenarios = [
        ("sync_success_45ms_rtt", False, "success", 0.045),
        ("paced_success_45ms_rtt", True, "success", 0.045),
        ("paced_moveit_45ms_rtt", True, "moveit", 0.045),
        ("paced_cancel_25ms_rtt", True, "cancel", 0.025),
        ("paced_stall_10ms_rtt", True, "stall", 0.010),
    ]
    results = {}
    for name, paced, demo, rtt_s in scenarios:
        factory = lambda mode, d, local=False, _r=rtt_s: FakeHostPeer(mode, d, local, rtt_s=_r)
        with mock.patch.object(host, "Peer", side_effect=factory):
            rec = host.supervise("simulate", demo, local=True, paced=paced)
        results[name] = {
            "status": rec.get("status"),
            "test_passed": rec.get("test_passed"),
            "commands": rec.get("transmitted"),
            "max_gap_ms": rec.get("max_gap_ms"),
            "step_gap_median_ms": rec.get("step_gap_median_ms"),
            "step_gap_p95_ms": rec.get("step_gap_p95_ms"),
            "feedbacks_sent": rec.get("feedbacks_sent"),
            "feedbacks_acked": rec.get("feedbacks_acked"),
            "coalesced_steps": rec.get("coalesced_steps"),
            "ros_feedback": rec.get("ros_result", {}).get("feedback"),
            "ack_median_ms": rec.get("ack_median_ms"),
            "ack_max_ms": rec.get("ack_max_ms"),
            "max_ack_silence_ms": rec.get("max_ack_silence_ms"),
            "discarded_late_ack": rec.get("discarded_late_ack"),
            "stopped_and_confirmed": rec.get("stopped_and_confirmed"),
        }
    print(json.dumps(results, ensure_ascii=False, indent=2))
    if not all(v["test_passed"] for v in results.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    if "--bench" in sys.argv:
        run_benchmark()
    else:
        unittest.main()
