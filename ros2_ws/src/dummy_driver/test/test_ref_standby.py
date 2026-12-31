"""Offline mock tests for REF standby power-switching session."""
import struct
import unittest

from dummy_driver.ref_native import (
    CRC,
    Device,
    RefError,
    StandbyGate,
    usb_device,
)


def encode_frame(tick, seq=0, flags=0, state=0, fault=0, age_ms=50, q=(0.0, -75.0, 180.0, 0.0, 0.0, 0.0)):
    data = bytearray(struct.pack("<IHH", tick, seq, flags))
    for angle in q:
        data.extend(round(angle * 10000).to_bytes(3, "little", signed=True))
    data.extend(bytes((age_ms, 0, state, fault)))
    return bytes(data)


class FakeRef:
    def __init__(self, *, power=0, rgb=b"\x00\xff\x00\x00", frames=None, write_reply=None, poll_seq=None, rgb_sticky=False):
        self.power_state = power
        self.rgb = rgb
        self.rgb_sticky = rgb_sticky
        self._pending_rgb = None
        self._auto_tick = 1_000_000
        self.frames = list(frames) if frames is not None else None
        self.write_reply = write_reply
        self.poll_seq = list(poll_seq or [])
        self.log = []

    def __call__(self, packet):
        seq, field, size = struct.unpack_from("<HHH", packet)
        ep = field & 0x7FFF
        payload = packet[6:-2]
        assert field & 0x8000
        assert packet[-2:] == struct.pack("<H", CRC if ep else 1)
        self.log.append((ep, payload, size))

        if ep == 351 and not payload:
            if self.poll_seq:
                val = self.poll_seq.pop(0)
            else:
                val = self.power_state
            body = bytes([val])
        elif ep == 351 and payload:
            if self.write_reply is not None:
                val = self.write_reply
            else:
                self.power_state = payload[0]
                val = self.power_state
            body = bytes([val])
        elif ep == 352 and not payload:
            body = self.rgb
        elif ep == 306 and len(payload) == 1 and size == 0:
            self._pending_rgb = payload[0]
            body = b""
        elif ep == 305 and not payload and size == 0:
            if self._pending_rgb is not None and not self.rgb_sticky:
                self.rgb = bytes((self.rgb[0], self.rgb[1], self._pending_rgb, self.rgb[3]))
            body = b""
        elif ep == 343 and not payload:
            if self.frames is not None:
                body = self.frames.pop(0) if len(self.frames) > 1 else self.frames[0]
            else:
                body = encode_frame(self._auto_tick, age_ms=80)
                self._auto_tick += 50_000
        else:
            raise AssertionError(f"Unexpected ep={ep} payload={payload!r} size={size}")

        assert len(body) == size
        return struct.pack("<H", seq | 0x8000) + body


class FakeClock:
    def __init__(self, step=0.0):
        self.t = 0.0
        self.step = step

    def now(self):
        return self.t

    def sleep(self, dt):
        self.t += self.step if self.step else dt


def make_device(fake, *, standby=True, writable=False, transition=None, verified=True, clock=None):
    clk = clock or FakeClock()
    dev = Device(
        fake,
        writable=writable,
        transition=transition,
        standby=standby,
        clock=clk.now,
        sleep=clk.sleep,
    )
    dev.verified = verified
    return dev


class TestStandbyPermissions(unittest.TestCase):
    def test_mutual_exclusion(self):
        fake = FakeRef()
        with self.assertRaises(RefError):
            Device(fake, writable=True, standby=True)
        with self.assertRaises(RefError):
            Device(fake, transition=True, standby=True)
        with self.assertRaises(RefError):
            Device(fake, transition=False, standby=True)
        with self.assertRaises(ValueError):
            Device(fake, standby=1)
        with self.assertRaises(RefError):
            with usb_device(writable=True, standby=True):
                pass
        with self.assertRaises(RefError):
            with usb_device(transition=True, standby=True):
                pass
        with self.assertRaises(ValueError):
            with usb_device(standby=1):
                pass

    def test_non_standby_sessions_cannot_use_352_or_write_351_or_rgb(self):
        for kwargs in (
            dict(standby=False),
            dict(standby=False, writable=True),
            dict(standby=False, transition=True),
        ):
            dev = make_device(FakeRef(), **kwargs)
            with self.assertRaises(RefError):
                dev._rpc(352, size=4)
            dev = make_device(FakeRef(), **kwargs)
            with self.assertRaises(RefError):
                dev._rpc(351, b"\x01", size=1)
            dev = make_device(FakeRef(), **kwargs)
            with self.assertRaises(RefError):
                dev._rpc(306, b"\x00", size=0)
            dev = make_device(FakeRef(), **kwargs)
            with self.assertRaises(RefError):
                dev._rpc(305, b"", size=0)

    def test_standby_session_cannot_write_other_endpoints(self):
        for ep, payload, size in (
            (304, b"\x01", 0),
            (304, b"\x00", 0),
            (303, b"", 0),
            (306, b"\x01", 0),
            (306, b"", 0),
            (306, b"\x00\x00", 0),
            (306, b"\x00", 1),
            (305, b"", 0),
            (305, b"\x00", 0),
            (305, b"", 1),
            (336, b"", 0),
            (340, b"", 1),
            (341, b"", 0),
            (352, b"\x00", 4),
            (352, b"", 2),
            (351, b"\x02", 1),
            (351, b"\x01", 0),
        ):
            dev = make_device(FakeRef(), standby=True)
            with self.assertRaises(RefError):
                dev._rpc(ep, payload, size)

    def test_standby_gate_order_and_count(self):
        gate = StandbyGate()
        gate.check(352, b"", 4)
        gate.check(306, b"\x00", 0)
        # 306 must be immediately followed by 305
        with self.assertRaises(RefError):
            gate.check(352, b"", 4)
        with self.assertRaises(RefError):
            gate.check(351, b"\x01", 1)
        with self.assertRaises(RefError):
            gate.check(306, b"\x00", 0)
        gate.check(305, b"", 0)
        # RGB off can only happen once
        with self.assertRaises(RefError):
            gate.check(306, b"\x00", 0)
        with self.assertRaises(RefError):
            gate.check(305, b"", 0)
        gate.check(352, b"", 4)
        gate.check(351, b"\x01", 1)
        with self.assertRaises(RefError):
            gate.check(351, b"\x01", 1)
        gate.check(351, b"\x00", 1)
        with self.assertRaises(RefError):
            gate.check(351, b"\x00", 1)

        # Cannot touch RGB after writing 351 (sleep or wake)
        sleep_first = StandbyGate()
        sleep_first.check(351, b"\x01", 1)
        with self.assertRaises(RefError):
            sleep_first.check(306, b"\x00", 0)

        wake_only = StandbyGate()
        wake_only.check(351, b"\x00", 1)
        with self.assertRaises(RefError):
            wake_only.check(351, b"\x01", 1)
        with self.assertRaises(RefError):
            wake_only.check(306, b"\x00", 0)

        # Device._rpc also blocks read endpoints between 306 and 305
        dev = make_device(FakeRef(), standby=True)
        dev._rpc(306, b"\x00", size=0)
        with self.assertRaises(RefError):
            dev._rpc(343, size=30)


class TestIdleCheck(unittest.TestCase):
    def test_idle_check_ok_with_stale_can_age(self):
        fake = FakeRef(
            power=0,
            rgb=b"\x10\x20\x00\x00",
            frames=[
                encode_frame(100_000, age_ms=200, q=(0.0, -75.0, 180.0, 0.0, 0.0, 0.0)),
                encode_frame(120_000, age_ms=220, q=(0.05, -75.0, 180.0, 0.0, 0.0, 0.0)),
            ],
        )
        dev = make_device(fake)
        frame = dev.idle_check()
        self.assertEqual(frame.tick, 120_000)

    def test_idle_check_ok_with_rgb_on_readonly(self):
        fake = FakeRef(
            power=0,
            rgb=b"\x10\x20\x01\x00",
            frames=[
                encode_frame(100_000, age_ms=200),
                encode_frame(120_000, age_ms=220),
            ],
        )
        dev = make_device(fake)
        frame = dev.idle_check()
        self.assertEqual(frame.tick, 120_000)
        self.assertFalse(any(ep in (305, 306) or (ep == 351 and payload) for ep, payload, _ in fake.log))

    def test_idle_check_rejects_bad_power_or_rgb(self):
        with self.assertRaises(RefError):
            make_device(FakeRef(power=1)).idle_check()
        with self.assertRaises(RefError):
            make_device(FakeRef(rgb=b"\x00\x00\x02\x00")).idle_check()
        with self.assertRaises(RefError):
            make_device(FakeRef(rgb=b"\x00\x00\x00\x01")).idle_check()

    def test_idle_check_rejects_active_flags_fault_tick_or_motion(self):
        cases = [
            [encode_frame(100, flags=1), encode_frame(200, flags=1)],
            [encode_frame(100, flags=2), encode_frame(200, flags=2)],
            [encode_frame(100, flags=0x100), encode_frame(200, flags=0x100)],
            [encode_frame(100, state=1), encode_frame(200, state=1)],
            [encode_frame(100, fault=1), encode_frame(200, fault=0)],
            [encode_frame(100), encode_frame(100)],
            [encode_frame(100), encode_frame(100 + 1_000_000)],
            [
                encode_frame(100, q=(0.0, -75.0, 180.0, 0.0, 0.0, 0.0)),
                encode_frame(200, q=(0.15, -75.0, 180.0, 0.0, 0.0, 0.0)),
            ],
        ]
        for frames in cases:
            with self.assertRaises(RefError):
                make_device(FakeRef(frames=frames)).idle_check()


class TestSetStandby(unittest.TestCase):
    def test_session_and_bool_guards(self):
        with self.assertRaises(RefError):
            make_device(FakeRef(), standby=False).set_standby(True)
        with self.assertRaises(RefError):
            make_device(FakeRef(), verified=False).set_standby(True)
        dev = make_device(FakeRef())
        dev.broken = True
        with self.assertRaises(RefError):
            dev.set_standby(True)
        dev = make_device(FakeRef())
        for bad in (0, 1, None, "true"):
            with self.assertRaises(ValueError):
                dev.set_standby(bad)

    def test_idempotent_no_write(self):
        fake = FakeRef(power=1)
        dev = make_device(fake)
        self.assertEqual(dev.set_standby(True), 1)
        self.assertFalse(any(ep == 351 and payload for ep, payload, _ in fake.log))

        fake2 = FakeRef(power=0)
        dev2 = make_device(fake2)
        self.assertEqual(dev2.set_standby(False), 0)
        self.assertFalse(any(ep == 351 and payload for ep, payload, _ in fake2.log))

    def test_sleep_then_rollback_wake(self):
        fake = FakeRef(power=0)
        dev = make_device(fake)
        self.assertEqual(dev.set_standby(True), 1)
        self.assertEqual(dev.set_standby(False), 0)
        writes = [payload for ep, payload, _ in fake.log if ep == 351 and payload]
        self.assertEqual(writes, [b"\x01", b"\x00"])

    def test_wake_requires_asleep(self):
        fake = FakeRef(power=2)
        dev = make_device(fake)
        with self.assertRaises(RefError):
            dev.set_standby(False)

    def test_pending_poll_then_confirm(self):
        # power() for initial check -> 0, idle_check power() -> 0,
        # write 351 returns 2, poll -> 2, poll -> 1, confirm -> 1
        fake = FakeRef(power=0, write_reply=2, poll_seq=[0, 0, 2, 1, 1])
        dev = make_device(fake, clock=FakeClock(step=0.1))
        self.assertEqual(dev.set_standby(True), 1)
        writes = [payload for ep, payload, _ in fake.log if ep == 351 and payload]
        self.assertEqual(writes, [b"\x01"])

    def test_pending_timeout_no_resend(self):
        fake = FakeRef(power=0, write_reply=2, poll_seq=[0, 0] + [2] * 50)
        dev = make_device(fake, clock=FakeClock(step=0.2))
        with self.assertRaises(RefError):
            dev.set_standby(True)
        writes = [payload for ep, payload, _ in fake.log if ep == 351 and payload]
        self.assertEqual(writes, [b"\x01"])

    def test_firmware_reject_and_readback_mismatch(self):
        fake = FakeRef(power=0, write_reply=0)
        with self.assertRaises(RefError):
            make_device(fake).set_standby(True)

        fake2 = FakeRef(power=0, write_reply=1, poll_seq=[0, 0, 0])
        with self.assertRaises(RefError):
            make_device(fake2).set_standby(True)

    def test_sleep_turns_off_rgb_rechecks_and_wake_does_not_relight(self):
        fake = FakeRef(power=0, rgb=b"\x10\x20\x01\x00")
        dev = make_device(fake)
        self.assertEqual(dev.set_standby(True), 1)
        self.assertEqual(fake.rgb[2], 0)

        writes = [(ep, payload, size) for ep, payload, size in fake.log
                  if ep in (305, 306) or (ep == 351 and payload)]
        self.assertEqual(writes, [
            (306, b"\x00", 0),
            (305, b"", 0),
            (351, b"\x01", 1),
        ])
        idx_306 = fake.log.index((306, b"\x00", 0))
        idx_305 = fake.log.index((305, b"", 0))
        idx_351 = fake.log.index((351, b"\x01", 1))
        self.assertEqual(idx_305, idx_306 + 1)
        # Re-check disabled/idle before 306 (4 snapshots total: 2 in idle_check + 2 before 306)
        snaps_before_306 = [e for e in fake.log[:idx_306] if e[0] == 343]
        self.assertEqual(len(snaps_before_306), 4)
        # Read 352 and re-check disabled/idle after 305 and before 351
        between = [e[0] for e in fake.log[idx_305 + 1:idx_351]]
        self.assertIn(352, between)
        self.assertEqual(between.count(343), 2)

        # Wake writes only 351 and does not turn RGB back on
        self.assertEqual(dev.set_standby(False), 0)
        all_writes = [(ep, payload, size) for ep, payload, size in fake.log
                      if ep in (305, 306) or (ep == 351 and payload)]
        self.assertEqual(all_writes, [
            (306, b"\x00", 0),
            (305, b"", 0),
            (351, b"\x01", 1),
            (351, b"\x00", 1),
        ])

    def test_sleep_aborts_if_rgb_stays_on(self):
        fake = FakeRef(power=0, rgb=b"\x10\x20\x01\x00", rgb_sticky=True)
        dev = make_device(fake)
        with self.assertRaises(RefError):
            dev.set_standby(True)
        self.assertFalse(any(ep == 351 and payload for ep, payload, _ in fake.log))

    def test_sleep_aborts_if_not_idle_before_or_after_rgb_off(self):
        # Becomes enabled during pre-RGB-off recheck
        frames_before = [
            encode_frame(100_000),
            encode_frame(150_000),
            encode_frame(200_000, flags=1),
            encode_frame(250_000, flags=1),
        ]
        fake1 = FakeRef(power=0, rgb=b"\x00\x00\x01\x00", frames=frames_before)
        with self.assertRaises(RefError):
            make_device(fake1).set_standby(True)
        self.assertFalse(any(ep in (305, 306) or (ep == 351 and payload) for ep, payload, _ in fake1.log))

        # Becomes enabled during post-RGB-off recheck
        frames_after = [
            encode_frame(100_000),
            encode_frame(150_000),
            encode_frame(200_000),
            encode_frame(250_000),
            encode_frame(300_000, flags=1),
            encode_frame(350_000, flags=1),
        ]
        fake2 = FakeRef(power=0, rgb=b"\x00\x00\x01\x00", frames=frames_after)
        with self.assertRaises(RefError):
            make_device(fake2).set_standby(True)
        self.assertFalse(any(ep == 351 and payload for ep, payload, _ in fake2.log))


if __name__ == "__main__":
    unittest.main()
