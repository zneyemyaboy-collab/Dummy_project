"""direct_boards.py 的离线单元测试（全 mock，不访问串口、设备或网络）。"""
from __future__ import annotations

from contextlib import contextmanager
from types import SimpleNamespace
import sys
import unittest
from unittest.mock import patch


from tools.imitation import direct_boards as db
from canmv import standby_power as sp
class FakeDomain:
    def __init__(self, levels, profile=1, governor=0):
        self._levels = list(levels)
        self._profile = profile
        self._governor = governor

    def list_profiles(self):
        return list(self._levels)

    def get_profile(self):
        return self._profile

    def set_profile(self, idx):
        self._profile = idx

    def get_governor(self):
        return self._governor

    def set_governor(self, gov):
        self._governor = gov

    def get_freq(self):
        return self._levels[self._profile][0]


class FakePM:
    PM_GOVERNOR_MANUAL = 1

    def __init__(self):
        self.cpu = FakeDomain([(400_000_000,), (1_600_000_000,)], profile=1, governor=0)
        self.kpu = FakeDomain([(200_000_000,), (800_000_000,)], profile=1, governor=0)


class FakeSerial:
    def __init__(self, *, in_waiting=0, fail_on_open=False):
        self.dtr = True
        self.rts = True
        self.port = None
        self.opened = False
        self.closed = False
        self.in_waiting = in_waiting
        self.fail_on_open = fail_on_open
        self.dtr_rts_before_open = None

    def open(self):
        self.dtr_rts_before_open = (self.dtr, self.rts)
        if self.fail_on_open:
            raise OSError("open failed")
        self.opened = True

    def close(self):
        self.closed = True


def _make_hw():
    return SimpleNamespace(
        cam_wrist_ctrl="COM10",
        cam_wrist_repl="COM11",
        cam_top_ctrl="COM12",
        cam_top_otg="COM13",
    )


def _make_ports():
    vid, pid = db.CAM_TOP_OTG_VID_PID
    return [
        SimpleNamespace(device="COM10", vid=0x1A86, pid=0x55D4),
        SimpleNamespace(device="COM11", vid=0x1A86, pid=0x55D4),
        SimpleNamespace(device="COM12", vid=0x1A86, pid=0x55D4),
        SimpleNamespace(device="COM13", vid=vid, pid=pid),
    ]


class TestBoardCodeExecution(unittest.TestCase):
    def _run_board_code(self, wrist, mode, *, globals_extra=None, modules_extra=None,
                        sdcard_names=None, power_mod=None, pm_obj=None):
        pm_obj = pm_obj or FakePM()
        if power_mod is None:
            power_mod = SimpleNamespace(_profiles=None)
            power_mod.set_low_power = self._make_set_low_power(power_mod, pm_obj)

        mpp_mod = SimpleNamespace(pm=pm_obj)
        injected = {
            "mpp": mpp_mod,
            "standby_power": power_mod,
        }
        if modules_extra:
            injected.update(modules_extra)

        ns = {}
        if globals_extra:
            ns.update(globals_extra)

        orig_modules = {}
        for k, v in injected.items():
            orig_modules[k] = sys.modules.get(k)
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v

        try:
            with patch("os.listdir", return_value=list(sdcard_names or [])):
                exec(db._CODE, ns)
                return ns["_direct_board_clock"](wrist, mode)
        finally:
            for k, old in orig_modules.items():
                if old is None:
                    sys.modules.pop(k, None)
                else:
                    sys.modules[k] = old

    @staticmethod
    def _make_set_low_power(power_mod, pm_obj):
        def _set_low_power(asleep, camera_closed):
            if type(asleep) is not bool or camera_closed is not True:
                raise RuntimeError("expected closed camera")
            if asleep:
                if power_mod._profiles is not None:
                    raise RuntimeError("power transition already active")
                power_mod._profiles = sp.ClockProfiles(pm_obj)
                return power_mod._profiles.enter(camera_closed)
            if power_mod._profiles is None:
                raise RuntimeError("no saved clock profiles")
            power_mod._profiles.restore()
            power_mod._profiles = None
            return True
        return _set_low_power

    @staticmethod
    def _locked_dc(motion=False, maint=False):
        ctl = SimpleNamespace(
            state="DISCONNECTED",
            authorization_status=lambda refresh: {
                "motion_armed": motion,
                "maintenance_armed": maint,
            },
        )
        return SimpleNamespace(get_controller=lambda: ctl)

    def test_code_is_pure_ascii_and_no_forbidden_calls(self):
        db._CODE.encode("ascii")
        for forbidden in ("dc.robot", "read_state", "dummy_stream", "READY",
                          "_hud_release", "machine.reset", "WLAN", "socket"):
            self.assertNotIn(forbidden, db._CODE.replace("NOT_READY ", ""))

    def test_top_status_sleep_wake_roundtrip(self):
        pm_obj = FakePM()
        power_mod = SimpleNamespace(_profiles=None)
        power_mod.set_low_power = self._make_set_low_power(power_mod, pm_obj)

        res = self._run_board_code(False, "status", globals_extra={"_LP_TOP_CLOSED": True},
                                   power_mod=power_mod, pm_obj=pm_obj)
        self.assertTrue(res.startswith("("))
        self.assertIn("False, None)", res)

        res = self._run_board_code(False, "sleep", globals_extra={"_LP_TOP_CLOSED": True},
                                   power_mod=power_mod, pm_obj=pm_obj)
        self.assertIn("True, None)", res)
        self.assertEqual(pm_obj.cpu.get_freq(), 400_000_000)
        self.assertEqual(pm_obj.kpu.get_freq(), 200_000_000)

        res = self._run_board_code(False, "wake", globals_extra={"_LP_TOP_CLOSED": True},
                                   power_mod=power_mod, pm_obj=pm_obj)
        self.assertIn("False, None)", res)
        self.assertEqual(pm_obj.cpu.get_freq(), 1_600_000_000)
        self.assertEqual(pm_obj.kpu.get_freq(), 800_000_000)

    def test_wrist_does_not_require_ready_but_requires_both_locks_false(self):
        pm_obj = FakePM()
        power_mod = SimpleNamespace(_profiles=None)
        power_mod.set_low_power = self._make_set_low_power(power_mod, pm_obj)

        res = self._run_board_code(
            True, "status",
            modules_extra={"dummy_controller": self._locked_dc(False, False)},
            power_mod=power_mod, pm_obj=pm_obj,
        )
        self.assertTrue(res.startswith("("))
        self.assertIn("(False, False))", res)

        for motion, maint in ((True, False), (False, True), (True, True)):
            res = self._run_board_code(
                True, "status",
                modules_extra={"dummy_controller": self._locked_dc(motion, maint)},
                power_mod=power_mod, pm_obj=pm_obj,
            )
            self.assertTrue(res.startswith("NOT_READY"))

        res = self._run_board_code(
            True, "status",
            modules_extra={"dummy_controller": None},
            power_mod=power_mod, pm_obj=pm_obj,
        )
        self.assertTrue(res.startswith("NOT_READY"))

    def test_top_requires_lp_top_closed(self):
        for val in (None, False, 1):
            res = self._run_board_code(False, "status", globals_extra={"_LP_TOP_CLOSED": val})
            self.assertTrue(res.startswith("NOT_READY"))

    def test_busy_gates_rejected_without_stopping_tasks(self):
        hud_released = []
        cases = [
            ({"_LP_TOP_CLOSED": True, "_CW_STATE": {"alive": True}}, None, None),
            ({"_LP_TOP_CLOSED": True, "_HUD": {"s": None, "lent": False},
              "_hud_release": lambda: hud_released.append(True)}, None, None),
            ({"_LP_TOP_CLOSED": True, "_vs_lcd_on": True}, None, None),
            ({"_LP_TOP_CLOSED": True}, {
                "vision_service": SimpleNamespace(
                    get_service=lambda: SimpleNamespace(
                        status=lambda refresh: {"state": "RUNNING", "thread_running": True}
                    )
                )
            }, None),
            ({"_LP_TOP_CLOSED": True}, {
                "vision_main": SimpleNamespace(camera_lent=lambda: True)
            }, None),
            ({"_LP_TOP_CLOSED": True}, None, ["offline_motion_test.enable"]),
            ({"_LP_TOP_CLOSED": True}, None, ["offline_motion_test.running"]),
            ({"_LP_TOP_CLOSED": True}, {
                "calibration_capture": SimpleNamespace(_session=SimpleNamespace(state="RUNNING"))
            }, None),
            ({"_LP_TOP_CLOSED": True}, {
                "nn_dataset_capture": SimpleNamespace(_session=SimpleNamespace(state="CAPTURING"))
            }, None),
        ]
        for g_extra, m_extra, sdcard in cases:
            res = self._run_board_code(False, "status", globals_extra=g_extra,
                                       modules_extra=m_extra, sdcard_names=sdcard)
            self.assertTrue(res.startswith("NOT_READY"), f"expected NOT_READY, got {res}")
        self.assertEqual(hud_released, [])

    def test_unconfirmed_low_power_allows_manual_wake(self):
        pm_obj = FakePM()
        power_mod = SimpleNamespace(_profiles=None)
        power_mod.set_low_power = self._make_set_low_power(power_mod, pm_obj)

        # Enter low power, then drift CPU profile so confirmed() becomes False.
        self._run_board_code(False, "sleep", globals_extra={"_LP_TOP_CLOSED": True},
                             power_mod=power_mod, pm_obj=pm_obj)
        pm_obj.cpu.set_profile(1)

        res_status = self._run_board_code(False, "status", globals_extra={"_LP_TOP_CLOSED": True},
                                          power_mod=power_mod, pm_obj=pm_obj)
        self.assertEqual(res_status, "UNCONFIRMED")

        res_wake = self._run_board_code(False, "wake", globals_extra={"_LP_TOP_CLOSED": True},
                                        power_mod=power_mod, pm_obj=pm_obj)
        self.assertTrue(res_wake.startswith("("))
        self.assertIsNone(power_mod._profiles)


class TestBoardsContextAndRead(unittest.TestCase):
    def test_exclusive_open_dtr_rts_and_release(self):
        created = []

        def fake_serial_factory(**kwargs):
            s = FakeSerial()
            created.append(s)
            return s

        @contextmanager
        def fake_borrowed(port, owner):
            yield SimpleNamespace(port=port, owner=owner)

        def fake_call(repl, source, expr):
            if "True" in expr:
                return repr((((1, 0, 1_600_000_000), (1, 0, 800_000_000)), False, (False, False)))
            return repr((((0, 1, 400_000_000), (0, 1, 200_000_000)), True, None))

        with patch.object(db.list_ports, "comports", return_value=_make_ports()), \
             patch.object(db, "detect_hardware_ports", return_value=_make_hw()), \
             patch.object(db.serial, "Serial", side_effect=fake_serial_factory), \
             patch.object(db.time, "sleep") as mock_sleep, \
             patch.object(db.ws, "_borrowed", side_effect=fake_borrowed), \
             patch.object(db.ws, "_call", side_effect=fake_call):
            with db.Boards() as boards:
                self.assertEqual(len(created), 2)
                for s in created:
                    self.assertTrue(s.opened)
                    self.assertFalse(s.closed)
                    self.assertEqual(s.dtr_rts_before_open, (False, False))
                self.assertEqual(mock_sleep.call_count, 2)
                mock_sleep.assert_called_with(0.22)

                w_res = boards.read("wrist", "status")
                self.assertEqual(w_res["low"], False)
                self.assertEqual(w_res["cpu_hz"], 1_600_000_000)
                self.assertEqual(w_res["kpu_hz"], 800_000_000)

                t_res = boards.read("top", "sleep")
                self.assertEqual(t_res["low"], True)
                self.assertEqual(t_res["cpu_hz"], 400_000_000)
                self.assertEqual(t_res["kpu_hz"], 200_000_000)

            for s in created:
                self.assertTrue(s.closed)

            with self.assertRaises(RuntimeError):
                boards.read("top")

    def test_second_open_failure_releases_first_port(self):
        first = FakeSerial()
        second = FakeSerial(fail_on_open=True)
        with patch.object(db.list_ports, "comports", return_value=_make_ports()), \
             patch.object(db, "detect_hardware_ports", return_value=_make_hw()), \
             patch.object(db.serial, "Serial", side_effect=[first, second]), \
             patch.object(db.time, "sleep"):
            with self.assertRaises(OSError):
                with db.Boards():
                    pass
        self.assertTrue(first.closed)
        self.assertTrue(second.closed)

    def test_active_stream_aborts_and_releases_ports(self):
        first = FakeSerial()
        second = FakeSerial(in_waiting=5)
        with patch.object(db.list_ports, "comports", return_value=_make_ports()), \
             patch.object(db, "detect_hardware_ports", return_value=_make_hw()), \
             patch.object(db.serial, "Serial", side_effect=[first, second]), \
             patch.object(db.time, "sleep"):
            with self.assertRaises(RuntimeError):
                with db.Boards():
                    pass
        self.assertTrue(first.closed)
        self.assertTrue(second.closed)

    def test_duplicate_otg_rejected(self):
        vid, pid = db.CAM_TOP_OTG_VID_PID
        ports = _make_ports() + [SimpleNamespace(device="COM14", vid=vid, pid=pid)]
        with patch.object(db.list_ports, "comports", return_value=ports), \
             patch.object(db, "detect_hardware_ports", return_value=_make_hw()):
            with self.assertRaises(RuntimeError):
                with db.Boards():
                    pass

    def test_invalid_args_and_exception_cleanup(self):
        s1, s2 = FakeSerial(), FakeSerial()
        with patch.object(db.list_ports, "comports", return_value=_make_ports()), \
             patch.object(db, "detect_hardware_ports", return_value=_make_hw()), \
             patch.object(db.serial, "Serial", side_effect=[s1, s2]), \
             patch.object(db.time, "sleep"):
            with self.assertRaises(ValueError):
                with db.Boards() as boards:
                    boards.read("invalid", "status")
        self.assertTrue(s1.closed)
        self.assertTrue(s2.closed)


if __name__ == "__main__":
    unittest.main()
