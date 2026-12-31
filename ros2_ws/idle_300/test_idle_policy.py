"""Offline mock-only unit tests for idle_policy."""

from __future__ import annotations

from dataclasses import dataclass
import unittest
from typing import Any, Callable, Dict, List, Optional

from idle_policy import (
    CancelledError,
    IdleTimer,
    RollbackError,
    SafetyCheckError,
    StateValidationError,
    switch,
)


@dataclass
class FakeFrame:
    flags: int = 0


@dataclass
class FakeSnapshot:
    frame: FakeFrame
    state: int = 0
    fault: int = 0


class FakeRef:
    def __init__(
        self,
        power: int = 0,
        flags: int = 0,
        state: int = 0,
        fault: int = 0,
        idle_ok: bool = True,
    ) -> None:
        self._power = power
        self.flags = flags
        self.state = state
        self.fault = fault
        self.idle_ok = idle_ok
        self.events: List[str] = []
        self.on_set_standby: Optional[Callable[[bool], None]] = None
        self.on_power: Optional[Callable[[], int]] = None
        self.on_snapshot: Optional[Callable[[], FakeSnapshot]] = None
        self.on_idle_check: Optional[Callable[[], Any]] = None

    def power(self) -> int:
        self.events.append("ref.power")
        if self.on_power is not None:
            return self.on_power()
        return self._power

    def snapshot(self) -> FakeSnapshot:
        self.events.append("ref.snapshot")
        if self.on_snapshot is not None:
            return self.on_snapshot()
        return FakeSnapshot(frame=FakeFrame(flags=self.flags), state=self.state, fault=self.fault)

    def idle_check(self) -> bool:
        self.events.append("ref.idle_check")
        if self.on_idle_check is not None:
            return self.on_idle_check()
        return self.idle_ok

    def set_standby(self, asleep: bool) -> None:
        self.events.append(f"ref.set_standby({asleep})")
        if self.on_set_standby is not None:
            self.on_set_standby(asleep)
            return
        self._power = 1 if asleep else 0


class FakeBoards:
    def __init__(self, top_low: bool = False, wrist_low: bool = False) -> None:
        self.state: Dict[str, bool] = {"top": top_low, "wrist": wrist_low}
        self.events: List[str] = []
        self.on_read: Optional[Callable[[str, str], Dict[str, Any]]] = None

    def read(self, which: str, op: str = "status") -> Dict[str, Any]:
        self.events.append(f"boards.read({which},{op})")
        if self.on_read is not None:
            return self.on_read(which, op)
        if op == "sleep":
            self.state[which] = True
        elif op == "wake":
            self.state[which] = False
        elif op != "status":
            raise ValueError(f"Unknown op: {op}")
        return {"low": self.state[which], "which": which}


class TestIdleTimer(unittest.TestCase):
    def test_first_tick_resets_and_fires_once_at_300s(self) -> None:
        timer = IdleTimer()
        self.assertEqual(timer.remaining(0.0), 300.0)
        self.assertFalse(timer.tick(100.0, busy=False))
        self.assertEqual(timer.remaining(100.0), 300.0)

        t = 100.0
        for _ in range(29):
            t += 10.0
            self.assertFalse(timer.tick(t, busy=False))
        self.assertEqual(timer.remaining(t), 10.0)

        t += 10.0
        self.assertTrue(timer.tick(t, busy=False))
        self.assertEqual(timer.remaining(t), 0.0)

        # Does not fire again until reset or busy
        self.assertFalse(timer.tick(t + 5.0, busy=False))
        self.assertFalse(timer.tick(t + 100.0, busy=False))

    def test_gap_over_12s_resets_but_exact_12s_does_not(self) -> None:
        timer = IdleTimer()
        self.assertFalse(timer.tick(0.0, busy=False))
        self.assertFalse(timer.tick(12.0, busy=False))
        self.assertEqual(timer.remaining(12.0), 288.0)

        # Gap of 12.1s resets timer
        self.assertFalse(timer.tick(24.1, busy=False))
        self.assertEqual(timer.remaining(24.1), 300.0)

    def test_backwards_timestamp_resets(self) -> None:
        timer = IdleTimer()
        self.assertFalse(timer.tick(50.0, busy=False))
        self.assertFalse(timer.tick(60.0, busy=False))
        self.assertEqual(timer.remaining(60.0), 290.0)

        self.assertFalse(timer.tick(59.0, busy=False))
        self.assertEqual(timer.remaining(59.0), 300.0)

    def test_busy_and_reset_rearm_after_fired(self) -> None:
        timer = IdleTimer()
        timer.reset(0.0)
        for step in range(1, 31):
            fired = timer.tick(step * 10.0, busy=False)
            self.assertEqual(fired, step == 30)

        # Busy rearms
        self.assertFalse(timer.tick(305.0, busy=True))
        self.assertEqual(timer.remaining(305.0), 300.0)
        for step in range(1, 31):
            fired = timer.tick(305.0 + step * 10.0, busy=False)
            self.assertEqual(fired, step == 30)

        # Explicit reset rearms
        timer.reset(700.0)
        self.assertEqual(timer.remaining(700.0), 300.0)


class TestSwitchSleep(unittest.TestCase):
    def test_sleep_order_and_readback(self) -> None:
        log: List[str] = []
        ref = FakeRef(power=0)
        boards = FakeBoards(top_low=False, wrist_low=False)

        orig_standby = ref.set_standby

        def track_standby(asleep: bool) -> None:
            log.append(f"main:{asleep}")
            orig_standby(asleep)

        ref.set_standby = track_standby

        def track_board(which: str, op: str) -> Dict[str, Any]:
            if op != "status":
                log.append(f"{which}:{op}")
            if op == "sleep":
                boards.state[which] = True
            elif op == "wake":
                boards.state[which] = False
            return {"low": boards.state[which]}

        boards.on_read = track_board

        res = switch(ref, boards, asleep=True)
        self.assertEqual(res["main"], 1)
        self.assertTrue(res["top"]["low"])
        self.assertTrue(res["wrist"]["low"])
        self.assertEqual(log, ["main:True", "top:sleep", "wrist:sleep"])

    def test_sleep_idempotent_when_already_asleep(self) -> None:
        ref = FakeRef(power=1)
        boards = FakeBoards(top_low=True, wrist_low=True)
        res = switch(ref, boards, asleep=True)
        self.assertEqual(res["main"], 1)
        self.assertTrue(res["top"]["low"])
        self.assertTrue(res["wrist"]["low"])
        self.assertNotIn("ref.set_standby(True)", ref.events)
        self.assertNotIn("boards.read(top,sleep)", boards.events)

    def test_sleep_rejects_mixed_state(self) -> None:
        ref = FakeRef(power=0)
        boards = FakeBoards(top_low=True, wrist_low=False)
        with self.assertRaises(StateValidationError):
            switch(ref, boards, asleep=True)
        self.assertNotIn("ref.set_standby(True)", ref.events)

    def test_sleep_rejects_nonzero_flags_low9_state_or_fault(self) -> None:
        # High bit above bit 8 is allowed
        ref_ok = FakeRef(power=0, flags=1 << 9)
        boards_ok = FakeBoards(top_low=False, wrist_low=False)
        res = switch(ref_ok, boards_ok, asleep=True)
        self.assertEqual(res["main"], 1)

        # Low 9 bits non-zero rejected
        with self.assertRaises(SafetyCheckError):
            switch(FakeRef(power=0, flags=1 << 8), FakeBoards(), asleep=True)
        with self.assertRaises(SafetyCheckError):
            switch(FakeRef(power=0, state=1), FakeBoards(), asleep=True)
        with self.assertRaises(SafetyCheckError):
            switch(FakeRef(power=0, fault=2), FakeBoards(), asleep=True)
        with self.assertRaises(SafetyCheckError):
            switch(FakeRef(power=0, idle_ok=False), FakeBoards(), asleep=True)

    def test_sleep_rejects_invalid_power_value(self) -> None:
        ref = FakeRef(power=2)
        boards = FakeBoards()
        with self.assertRaises(StateValidationError):
            switch(ref, boards, asleep=True)

    def test_sleep_rollback_only_touched_in_reverse_order_check_before_wake(self) -> None:
        actions: List[str] = []
        ref = FakeRef(power=0)
        boards = FakeBoards(top_low=False, wrist_low=False)

        def on_standby(asleep: bool) -> None:
            actions.append(f"main.set_standby({asleep})")
            ref._power = 1 if asleep else 0

        ref.on_set_standby = on_standby

        def on_board(which: str, op: str) -> Dict[str, Any]:
            actions.append(f"{which}.{op}")
            if which == "wrist" and op == "sleep":
                raise RuntimeError("wrist comms error")
            if op == "sleep":
                boards.state[which] = True
            elif op == "wake":
                boards.state[which] = False
            return {"low": boards.state[which]}

        boards.on_read = on_board

        with self.assertRaisesRegex(RuntimeError, "wrist comms error"):
            switch(ref, boards, asleep=True)

        # wrist was touched when it failed: checked status (still False) -> no wake
        # top was touched and asleep: checked status (True) -> wake
        # main was touched and asleep: checked power (1) -> set_standby(False)
        self.assertEqual(
            actions,
            [
                "top.status",
                "wrist.status",
                "main.set_standby(True)",
                "top.sleep",
                "wrist.sleep",
                # Rollback: wrist -> top -> main
                "wrist.status",
                "top.status",
                "top.wake",
                "main.set_standby(False)",
            ],
        )
        self.assertEqual(ref._power, 0)
        self.assertFalse(boards.state["top"])
        self.assertFalse(boards.state["wrist"])

    def test_sleep_rollback_partial_failure_not_masked(self) -> None:
        ref = FakeRef(power=0)
        boards = FakeBoards(top_low=False, wrist_low=False)

        def on_board(which: str, op: str) -> Dict[str, Any]:
            if which == "wrist" and op == "sleep":
                raise RuntimeError("wrist sleep failed")
            if which == "top" and op == "wake":
                raise RuntimeError("top wake rollback failed")
            if op == "sleep":
                boards.state[which] = True
            elif op == "wake":
                boards.state[which] = False
            return {"low": boards.state[which]}

        boards.on_read = on_board

        with self.assertRaises(RollbackError) as ctx:
            switch(ref, boards, asleep=True)

        err = ctx.exception
        self.assertIn("wrist sleep failed", str(err))
        self.assertIn("top wake rollback failed", str(err))
        self.assertEqual(len(err.rollback_errors), 1)
        self.assertEqual(err.rollback_errors[0][0], "top")
        # Main was still rolled back even though top rollback failed
        self.assertEqual(ref._power, 0)

    def test_sleep_cancelled_midway_triggers_rollback(self) -> None:
        ref = FakeRef(power=0)
        boards = FakeBoards(top_low=False, wrist_low=False)
        calls = {"count": 0}

        def cancelled() -> bool:
            calls["count"] += 1
            # Cancel right before top sleep (3rd check: initial, before main, before top)
            return calls["count"] >= 3

        with self.assertRaises(CancelledError):
            switch(ref, boards, asleep=True, cancelled=cancelled)

        # Main was rolled back; top and wrist were never touched
        self.assertEqual(ref._power, 0)
        self.assertNotIn("boards.read(top,sleep)", boards.events)
        self.assertNotIn("boards.read(wrist,sleep)", boards.events)


class TestSwitchWake(unittest.TestCase):
    def test_wake_allows_mixed_and_orders_wrist_top_main(self) -> None:
        log: List[str] = []
        ref = FakeRef(power=1)
        boards = FakeBoards(top_low=True, wrist_low=True)

        def on_standby(asleep: bool) -> None:
            log.append(f"main:{asleep}")
            ref._power = 1 if asleep else 0

        ref.on_set_standby = on_standby

        def on_board(which: str, op: str) -> Dict[str, Any]:
            if op != "status":
                log.append(f"{which}:{op}")
            if op == "wake":
                boards.state[which] = False
            return {"low": boards.state[which]}

        boards.on_read = on_board

        res = switch(ref, boards, asleep=False)
        self.assertEqual(res["main"], 0)
        self.assertFalse(res["top"]["low"])
        self.assertFalse(res["wrist"]["low"])
        self.assertEqual(log, ["wrist:wake", "top:wake", "main:False"])

    def test_wake_mixed_only_wakes_sleeping_devices(self) -> None:
        ref = FakeRef(power=1)
        boards = FakeBoards(top_low=False, wrist_low=True)
        res = switch(ref, boards, asleep=False)
        self.assertEqual(res["main"], 0)
        self.assertFalse(res["top"]["low"])
        self.assertFalse(res["wrist"]["low"])
        self.assertIn("boards.read(wrist,wake)", boards.events)
        self.assertNotIn("boards.read(top,wake)", boards.events)
        self.assertIn("ref.set_standby(False)", ref.events)

    def test_wake_idempotent_when_already_awake(self) -> None:
        ref = FakeRef(power=0)
        boards = FakeBoards(top_low=False, wrist_low=False)
        res = switch(ref, boards, asleep=False)
        self.assertEqual(res["main"], 0)
        self.assertNotIn("ref.set_standby(False)", ref.events)
        self.assertNotIn("boards.read(wrist,wake)", boards.events)
        self.assertNotIn("boards.read(top,wake)", boards.events)

    def test_wake_failure_not_misreported(self) -> None:
        ref = FakeRef(power=1)
        boards = FakeBoards(top_low=True, wrist_low=True)

        def on_board(which: str, op: str) -> Dict[str, Any]:
            if which == "top" and op == "wake":
                # Board reports still in low power
                return {"low": True}
            if op == "wake":
                boards.state[which] = False
            return {"low": boards.state[which]}

        boards.on_read = on_board

        with self.assertRaises(StateValidationError):
            switch(ref, boards, asleep=False)


if __name__ == "__main__":
    unittest.main()
