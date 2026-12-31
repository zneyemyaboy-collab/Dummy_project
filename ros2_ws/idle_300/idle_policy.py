"""Pure-Python 3-device idle sleep/wake coordinator and 300s idle timer."""

from __future__ import annotations

from typing import Any, Callable, Dict, List, Optional, Tuple


class IdlePolicyError(RuntimeError):
    """Base exception for idle policy operations."""


class CancelledError(IdlePolicyError):
    """Raised when a switch operation is cancelled."""


class SafetyCheckError(IdlePolicyError):
    """Raised when device safety/idle preconditions are not satisfied."""


class StateValidationError(IdlePolicyError):
    """Raised when device state is invalid, mixed (for sleep), or unconfirmed."""


class RollbackError(IdlePolicyError):
    """Raised when rollback after a failed sleep attempt encounters failures."""

    def __init__(
        self,
        original_error: Exception,
        rollback_errors: List[Tuple[str, Exception]],
    ) -> None:
        self.original_error = original_error
        self.rollback_errors = list(rollback_errors)
        rb_summary = "; ".join(f"{dev}: {err!r}" for dev, err in self.rollback_errors)
        message = (
            f"Sleep failed with {original_error!r}; "
            f"rollback partially/fully failed: {rb_summary}"
        )
        super().__init__(message)


class IdleTimer:
    """Tracks continuous idle duration and fires once after timeout seconds.

    Resets on:
    - First tick
    - Timestamp going backwards (now < last_now)
    - Gap between consecutive checks > max_gap (default 12.0s)
    - busy=True

    Once fired, it will not fire again until reset(now) or tick(now, busy=True).
    """

    def __init__(self, timeout: float = 300.0, max_gap: float = 12.0) -> None:
        if timeout <= 0:
            raise ValueError("timeout must be positive")
        if max_gap <= 0:
            raise ValueError("max_gap must be positive")
        self.timeout = float(timeout)
        self.max_gap = float(max_gap)
        self._start: Optional[float] = None
        self._last_now: Optional[float] = None
        self._fired: bool = False

    def reset(self, now: float) -> None:
        now_f = float(now)
        self._start = now_f
        self._last_now = now_f
        self._fired = False

    def remaining(self, now: float) -> float:
        now_f = float(now)
        if self._start is None or self._last_now is None:
            return self.timeout
        if self._fired:
            return 0.0
        if now_f < self._last_now or (now_f - self._last_now) > self.max_gap:
            return self.timeout
        elapsed = now_f - self._start
        if elapsed < 0.0:
            return self.timeout
        rem = self.timeout - elapsed
        return rem if rem > 0.0 else 0.0

    def tick(self, now: float, busy: bool) -> bool:
        now_f = float(now)
        if busy:
            self.reset(now_f)
            return False

        if self._fired:
            self._last_now = now_f
            return False

        if (
            self._start is None
            or self._last_now is None
            or now_f < self._last_now
            or (now_f - self._last_now) > self.max_gap
        ):
            self.reset(now_f)
            return False

        self._last_now = now_f
        if (now_f - self._start) >= self.timeout:
            self._fired = True
            return True
        return False


def _get_field(obj: Any, name: str) -> Tuple[bool, Any]:
    if isinstance(obj, dict):
        if name in obj:
            return True, obj[name]
        return False, None
    if hasattr(obj, name):
        return True, getattr(obj, name)
    return False, None


def _check_cancelled(cancelled: Callable[[], bool]) -> None:
    if cancelled():
        raise CancelledError("Operation cancelled")


def _check_snapshot(ref: Any) -> None:
    snap = ref.snapshot()
    has_frame, frame = _get_field(snap, "frame")
    source_for_flags = frame if (has_frame and frame is not None) else snap

    has_flags, flags = _get_field(source_for_flags, "flags")
    has_state, state = _get_field(snap, "state")
    if not has_state and has_frame and frame is not None:
        has_state, state = _get_field(frame, "state")
    has_fault, fault = _get_field(snap, "fault")
    if not has_fault and has_frame and frame is not None:
        has_fault, fault = _get_field(frame, "fault")

    if not (has_flags and has_state and has_fault):
        raise SafetyCheckError("Snapshot missing required fields (flags, state, fault)")
    if (
        type(flags) is not int
        or type(state) is not int
        or type(fault) is not int
    ):
        raise SafetyCheckError("Snapshot fields flags, state, fault must be int")

    if (flags & 0x1FF) != 0 or state != 0 or fault != 0:
        raise SafetyCheckError(
            f"Device not disabled/idle/fault-free: "
            f"flags_low9=0x{flags & 0x1FF:x}, state={state}, fault={fault}"
        )


def _check_idle(ref: Any) -> None:
    res = ref.idle_check()
    if res is False:
        raise SafetyCheckError("Main controller idle_check failed")


def _read_main_power(ref: Any) -> int:
    power = ref.power()
    if type(power) is not int or power not in (0, 1):
        raise StateValidationError(f"Invalid main power state: {power!r}")
    return power


_COLD_TOP_AUTH = "cold_top_readonly"
_TOP_NORMAL_CPU_HZ = 1600000000
_TOP_NORMAL_KPU_HZ = 800000000


def _valid_cold_top_clocks(clocks: Any) -> bool:
    return (
        isinstance(clocks, tuple)
        and len(clocks) == 2
        and all(
            isinstance(d, tuple) and len(d) == 3 and type(d[2]) is int
            for d in clocks
        )
        and clocks[0][2] == _TOP_NORMAL_CPU_HZ
        and clocks[1][2] == _TOP_NORMAL_KPU_HZ
    )


def _is_cold_top_readonly(res: Dict[str, Any]) -> bool:
    return res.get("cold_top_readonly") is True


def _validate_board_state(which: str, op: str, res: Dict[str, Any]) -> None:
    if "cold_top_readonly" in res and type(res["cold_top_readonly"]) is not bool:
        raise StateValidationError(
            f"Invalid cold_top_readonly flag for {which!r} op={op!r}: {res!r}"
        )
    cold_flag = res.get("cold_top_readonly") is True
    cold_auth = res.get("auth") == _COLD_TOP_AUTH
    if cold_flag or cold_auth:
        if (
            which != "top"
            or op != "status"
            or not cold_flag
            or res["low"] is not False
            or "camera_closed" not in res
            or res["camera_closed"] is not None
            or not cold_auth
            or res.get("board") != "top"
            or res.get("op") != "status"
            or res.get("camera_only") is not False
            or type(res.get("cpu_hz")) is not int or res["cpu_hz"] != _TOP_NORMAL_CPU_HZ
            or type(res.get("kpu_hz")) is not int or res["kpu_hz"] != _TOP_NORMAL_KPU_HZ
            or not _valid_cold_top_clocks(res.get("clocks"))
        ):
            raise StateValidationError(
                f"Invalid cold_top_readonly state for {which!r} op={op!r}: {res!r}"
            )
        return
    if "camera_closed" in res and res["camera_closed"] is not True:
        raise StateValidationError(
            f"Board {which!r} op={op!r} camera not closed: {res!r}"
        )


def _read_board(boards: Any, which: str, op: str = "status") -> Dict[str, Any]:
    res = boards.read(which, op=op)
    if not isinstance(res, dict) or "low" not in res or type(res["low"]) is not bool:
        raise StateValidationError(
            f"Invalid board response for {which!r} op={op!r}: {res!r}"
        )
    _validate_board_state(which, op, res)
    return res


def _rollback_sleep(
    ref: Any,
    boards: Any,
    touched: List[str],
    original_error: Exception,
) -> None:
    rollback_errors: List[Tuple[str, Exception]] = []

    for dev in reversed(touched):
        try:
            if dev in ("wrist", "top"):
                status = _read_board(boards, dev, op="status")
                if status["low"] is True:
                    woke = _read_board(boards, dev, op="wake")
                    if woke["low"] is not False:
                        raise StateValidationError(
                            f"Rollback wake for {dev!r} left low={woke['low']!r}"
                        )
            elif dev == "main":
                power = _read_main_power(ref)
                if power == 1:
                    ref.set_standby(False)
                    after = _read_main_power(ref)
                    if after != 0:
                        raise StateValidationError(
                            f"Rollback wake for 'main' left power={after!r}"
                        )
        except Exception as rb_exc:  # noqa: BLE001
            rollback_errors.append((dev, rb_exc))

    if rollback_errors:
        raise RollbackError(original_error, rollback_errors) from original_error


def switch(
    ref: Any,
    boards: Any,
    asleep: bool,
    cancelled: Callable[[], bool] = lambda: False,
) -> Dict[str, Any]:
    """Coordinate sleep/wake transition across main, top, and wrist devices.

    ref and boards must be held by the caller (e.g. via context managers).
    Returns {'main': int(0|1), 'top': dict, 'wrist': dict}.
    """
    if type(asleep) is not bool:
        raise ValueError("asleep must be a bool")

    _check_cancelled(cancelled)
    _check_snapshot(ref)

    main_state = _read_main_power(ref)
    top_state = _read_board(boards, "top", op="status")
    wrist_state = _read_board(boards, "wrist", op="status")

    if asleep:
        if _is_cold_top_readonly(top_state):
            raise StateValidationError(
                f"Refusing sleep while top is in cold_top_readonly state: {top_state!r}"
            )
        all_asleep = (
            main_state == 1
            and top_state["low"] is True
            and wrist_state["low"] is True
        )
        if all_asleep:
            return {"main": main_state, "top": top_state, "wrist": wrist_state}

        all_awake = (
            main_state == 0
            and top_state["low"] is False
            and wrist_state["low"] is False
        )
        if not all_awake:
            raise StateValidationError(
                f"Refusing sleep from mixed state: "
                f"main={main_state}, top.low={top_state['low']}, wrist.low={wrist_state['low']}"
            )

        _check_idle(ref)

        touched: List[str] = []
        try:
            # Step 1: main sleep
            _check_cancelled(cancelled)
            _check_snapshot(ref)
            _check_idle(ref)
            touched.append("main")
            ref.set_standby(True)

            # Step 2: top sleep
            _check_cancelled(cancelled)
            _check_snapshot(ref)
            touched.append("top")
            top_res = _read_board(boards, "top", op="sleep")
            if top_res["low"] is not True:
                raise StateValidationError(
                    f"top failed to enter sleep: {top_res!r}"
                )

            # Step 3: wrist sleep
            _check_cancelled(cancelled)
            _check_snapshot(ref)
            touched.append("wrist")
            wrist_res = _read_board(boards, "wrist", op="sleep")
            if wrist_res["low"] is not True:
                raise StateValidationError(
                    f"wrist failed to enter sleep: {wrist_res!r}"
                )

            # Final readback confirmation
            main_after = _read_main_power(ref)
            top_after = _read_board(boards, "top", op="status")
            wrist_after = _read_board(boards, "wrist", op="status")
            if not (
                main_after == 1
                and top_after["low"] is True
                and not _is_cold_top_readonly(top_after)
                and wrist_after["low"] is True
            ):
                raise StateValidationError(
                    f"Sleep readback confirmation failed: "
                    f"main={main_after}, top={top_after!r}, wrist={wrist_after!r}"
                )

            return {"main": main_after, "top": top_after, "wrist": wrist_after}
        except Exception as exc:
            if touched:
                _rollback_sleep(ref, boards, touched, exc)
            raise

    # Wake path (asleep=False): allows mixed initial state, idempotent
    all_awake = (
        main_state == 0
        and top_state["low"] is False
        and wrist_state["low"] is False
    )
    if all_awake:
        return {"main": main_state, "top": top_state, "wrist": wrist_state}

    # Step 1: wrist wake
    if wrist_state["low"] is True:
        _check_cancelled(cancelled)
        _check_snapshot(ref)
        wrist_res = _read_board(boards, "wrist", op="wake")
        if wrist_res["low"] is not False:
            raise StateValidationError(f"wrist failed to wake: {wrist_res!r}")

    # Step 2: top wake
    if top_state["low"] is True:
        _check_cancelled(cancelled)
        _check_snapshot(ref)
        top_res = _read_board(boards, "top", op="wake")
        if top_res["low"] is not False:
            raise StateValidationError(f"top failed to wake: {top_res!r}")

    # Step 3: main wake
    if main_state == 1:
        _check_cancelled(cancelled)
        _check_snapshot(ref)
        ref.set_standby(False)

    # Final readback confirmation
    main_after = _read_main_power(ref)
    top_after = _read_board(boards, "top", op="status")
    wrist_after = _read_board(boards, "wrist", op="status")
    if not (
        main_after == 0
        and top_after["low"] is False
        and wrist_after["low"] is False
    ):
        raise StateValidationError(
            f"Wake readback confirmation failed: "
            f"main={main_after}, top={top_after!r}, wrist={wrist_after!r}"
        )

    return {"main": main_after, "top": top_after, "wrist": wrist_after}
