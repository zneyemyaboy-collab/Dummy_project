"""Offline unit tests for --wrist-transport usb in live_feed.py and live_bridge.py."""

from __future__ import annotations

import base64
from dataclasses import dataclass
import io
import json
from pathlib import Path
from types import ModuleType, SimpleNamespace
import unittest
from unittest import mock
from typing import Any

import live_feed


def _import_live_bridge() -> Any:
    try:
        import live_bridge
        return live_bridge
    except ModuleNotFoundError as exc:
        if exc.name != "watch_ref":
            raise
        fake_watch_ref = ModuleType("watch_ref")
        fake_watch_ref.ENV = "export ROS_DOMAIN_ID=0;"  # type: ignore[attr-defined]
        fake_watch_ref.SSH = ["ssh", "vm"]  # type: ignore[attr-defined]
        with mock.patch.dict(live_feed.sys.modules, {"watch_ref": fake_watch_ref}):
            import live_bridge
            return live_bridge


VALID_WIFI_PORTS = {
    "cam_wrist_repl": "COM11",
    "cam_wrist_ctrl": "COM12",
    "cam_top_ctrl": "COM13",
    "cam_top_otg": "COM14",
}


def _make_dual_ports(
    *,
    cam_top_otg: Any = "COM14",
    cam_wrist_otg: Any = "COM15",
    cam_top_ctrl: Any = "COM13",
    cam_wrist_ctrl: Any = "COM12",
    cam_wrist_repl: Any = "COM11",
) -> SimpleNamespace:
    return SimpleNamespace(
        cam_top_otg=cam_top_otg,
        cam_wrist_otg=cam_wrist_otg,
        cam_top_ctrl=cam_top_ctrl,
        cam_wrist_ctrl=cam_wrist_ctrl,
        cam_wrist_repl=cam_wrist_repl,
    )


class FakeClock:
    def __init__(self, start_ns: int = 5_000_000_000) -> None:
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
        self.reconnects = 0
        self.coalesced = 1
        self.invalid_packets = 0
        self.expired = 0

    def latest(self) -> FakeFrame | None:
        if not self._frames:
            return None
        if self._idx < len(self._frames):
            item = self._frames[self._idx]
            self._idx += 1
            return item
        return self._frames[-1]


class FakeDualUsbHubNoKwargStop:
    """Simulates a DualUsbHub whose stop() takes no keyword arguments."""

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
        self.stopped = 0

    def start(self) -> None:
        self.started += 1
        if self._start_error is not None:
            raise self._start_error

    def stop(self) -> None:
        self.stopped += 1
        if self._stop_error is not None:
            raise self._stop_error


class FakeDualUsbHubWithKwargStop(FakeDualUsbHubNoKwargStop):
    """Simulates a DualUsbHub whose stop() accepts stop_wrist_board."""

    def __init__(
        self,
        top_frames: list[FakeFrame | None],
        wrist_frames: list[FakeFrame | None],
        *,
        start_error: Exception | None = None,
        stop_error: Exception | None = None,
    ) -> None:
        super().__init__(
            top_frames,
            wrist_frames,
            start_error=start_error,
            stop_error=stop_error,
        )
        self.stop_calls: list[bool] = []

    def stop(self, *, stop_wrist_board: bool = False) -> None:
        self.stop_calls.append(stop_wrist_board)
        super().stop()


class FakeArmDevice:
    def __init__(
        self,
        snapshots: list[FakeSnapshot],
        *,
        power_val: int = 0,
        rtt_ms: float = 0.7,
        auto_advance_tick: bool = True,
    ) -> None:
        self._snapshots = list(snapshots)
        self._idx = 0
        self._call_num = 0
        self._power_val = power_val
        self.rtt_ms = rtt_ms
        self._auto_advance_tick = auto_advance_tick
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


def _make_seq_frames(name: str, count: int, base_ns: int) -> list[FakeFrame]:
    return [
        FakeFrame(
            name=name,
            seq=i + 1,
            jpeg=f"\xff\xd8{name}-{i + 1}".encode("latin1"),
            received_ns=base_ns + i * 33_000_000,
            sent_ns=base_ns + i * 33_000_000 - 1_000_000,
        )
        for i in range(count)
    ]


class LiveUsbTests(unittest.TestCase):
    def test_cli_choices_defaults_and_help_messages(self) -> None:
        feed_parser = live_feed.build_parser()
        self.assertEqual(feed_parser.parse_args([]).wrist_transport, "udp")
        self.assertEqual(feed_parser.parse_args(["--wrist-transport", "usb"]).wrist_transport, "usb")
        with self.assertRaises(SystemExit):
            feed_parser.parse_args(["--wrist-transport", "serial"])

        feed_help = feed_parser.format_help().lower()
        self.assertIn("usb", feed_help)
        self.assertIn("wifi", feed_help)
        self.assertIn("disallowed", feed_help)

        live_bridge = _import_live_bridge()
        bridge_parser = live_bridge.build_parser()
        self.assertEqual(bridge_parser.parse_args([]).wrist_transport, "udp")
        self.assertEqual(bridge_parser.parse_args(["--wrist-transport", "usb"]).wrist_transport, "usb")
        with self.assertRaises(SystemExit):
            bridge_parser.parse_args(["--wrist-transport", "serial"])

        bridge_help = bridge_parser.format_help().lower()
        self.assertIn("usb", bridge_help)
        self.assertIn("wifi", bridge_help)
        self.assertIn("disallowed", bridge_help)

    def test_dry_run_usb_never_calls_detect_dual_ports_or_hardware(self) -> None:
        called = False

        def fail_call() -> Any:
            nonlocal called
            called = True
            raise AssertionError("dry-run must not touch serial/hardware")

        deps = live_feed.HardwareDeps(fail_call, fail_call, fail_call)
        out, err = io.StringIO(), io.StringIO()
        rc = live_feed.main(["--wrist-transport", "usb"], deps=deps, stdout=out, stderr=err)
        self.assertEqual(rc, 0)
        self.assertFalse(called)
        self.assertEqual(out.getvalue(), "")
        summary = json.loads(err.getvalue().strip())
        self.assertTrue(summary["dry_run"])
        self.assertEqual(summary["error"], "none")

        # Also verify deps=None dry-run never calls _load_real_deps or detect_dual_ports
        out2, err2 = io.StringIO(), io.StringIO()
        with mock.patch.object(
            live_feed,
            "_load_real_deps",
            side_effect=AssertionError("must not load real deps in dry-run"),
        ):
            rc2 = live_feed.main(["--wrist-transport", "usb"], stdout=out2, stderr=err2)
        self.assertEqual(rc2, 0)
        self.assertEqual(out2.getvalue(), "")
        self.assertTrue(json.loads(err2.getvalue().strip())["dry_run"])

        # Bridge dry-run must not invoke run_bridge
        live_bridge = _import_live_bridge()
        with mock.patch.object(
            live_bridge,
            "run_bridge",
            side_effect=AssertionError("must not run bridge in dry-run"),
        ):
            self.assertEqual(live_bridge.main(["--wrist-transport", "usb"]), 0)

    def test_usb_disallows_wrist_quality_everywhere(self) -> None:
        called = False

        def fail_call() -> Any:
            nonlocal called
            called = True
            raise AssertionError("must not touch hardware when wrist_quality is passed with usb")

        deps = live_feed.HardwareDeps(fail_call, fail_call, fail_call)

        # live_feed.main rejects both --live and dry-run with usb + wrist_quality
        for argv in (
            ["--live", "--wrist-transport", "usb", "--wrist-quality", "25"],
            ["--live", "--wrist-transport", "usb", "--wrist-quality", "45"],
            ["--wrist-transport", "usb", "--wrist-quality", "25"],
        ):
            err = io.StringIO()
            rc = live_feed.main(argv, deps=deps, stdout=io.StringIO(), stderr=err)
            self.assertEqual(rc, 1)
            self.assertFalse(called)
            self.assertEqual(json.loads(err.getvalue().strip())["error"], "invalid_args")

        # live_feed.run_live_feed rejects usb + wrist_quality
        err_run = io.StringIO()
        stats = live_feed.run_live_feed(
            seconds=0.1,
            wrist_transport="usb",
            wrist_quality=30,
            deps=deps,
            stdout=io.StringIO(),
            stderr=err_run,
        )
        self.assertEqual(stats.error, "invalid_args")
        self.assertFalse(called)

        # live_feed._load_real_deps rejects usb + wrist_quality before any imports
        with mock.patch.object(
            live_feed,
            "ensure_project_paths",
            side_effect=AssertionError("must reject invalid args before importing"),
        ):
            with self.assertRaises(ValueError):
                live_feed._load_real_deps(wrist_skip=1, wrist_transport="usb", wrist_quality=25)

        # live_bridge.main and live_bridge.run_bridge reject usb + wrist_quality
        live_bridge = _import_live_bridge()
        with mock.patch.object(
            live_bridge,
            "run_bridge",
            side_effect=AssertionError("must not run bridge"),
        ):
            self.assertEqual(
                live_bridge.main(["--wrist-transport", "usb", "--wrist-quality", "25"]),
                1,
            )

        with mock.patch.object(
            live_bridge,
            "preflight_remote_node",
            side_effect=AssertionError("must not preflight"),
        ):
            self.assertEqual(
                live_bridge.run_bridge(
                    seconds=5,
                    observe_stationary_enabled=False,
                    wrist_transport="usb",
                    wrist_quality=25,
                ),
                1,
            )

    def test_load_real_deps_usb_lazy_imports_and_no_wifi_fallback(self) -> None:
        hub_calls: list[dict[str, Any]] = []
        detect_calls = 0

        class StubDualUsbHub:
            def __init__(self, **kwargs: Any) -> None:
                hub_calls.append(kwargs)

        def fake_detect_dual_ports() -> SimpleNamespace:
            nonlocal detect_calls
            detect_calls += 1
            return _make_dual_ports()

        def fake_usb_device() -> Any:
            return None

        mod_ref_native = ModuleType("dummy_driver.ref_native")
        mod_ref_native.usb_device = fake_usb_device  # type: ignore[attr-defined]
        mod_dummy_driver = ModuleType("dummy_driver")
        mod_dummy_driver.ref_native = mod_ref_native  # type: ignore[attr-defined]

        mod_dual_usb = ModuleType("tools.imitation.dual_usb")
        mod_dual_usb.DualUsbHub = StubDualUsbHub  # type: ignore[attr-defined]
        mod_usb_roles = ModuleType("tools.imitation.usb_roles")
        mod_usb_roles.detect_dual_ports = fake_detect_dual_ports  # type: ignore[attr-defined]
        mod_imitation = ModuleType("tools.imitation")
        mod_imitation.dual_usb = mod_dual_usb  # type: ignore[attr-defined]
        mod_imitation.usb_roles = mod_usb_roles  # type: ignore[attr-defined]
        mod_tools = ModuleType("tools")
        mod_tools.imitation = mod_imitation  # type: ignore[attr-defined]

        # Intentionally omit tools.imitation.cameras and tools.imitation.config to verify
        # usb mode only lazily imports dual_usb and usb_roles without touching WiFi modules.
        fake_modules: dict[str, Any] = {
            "dummy_driver": mod_dummy_driver,
            "dummy_driver.ref_native": mod_ref_native,
            "tools": mod_tools,
            "tools.imitation": mod_imitation,
            "tools.imitation.dual_usb": mod_dual_usb,
            "tools.imitation.usb_roles": mod_usb_roles,
            "tools.imitation.cameras": None,
            "tools.imitation.config": None,
        }

        with (
            mock.patch.object(live_feed, "ensure_project_paths", return_value=(Path("."), Path("."))),
            mock.patch.dict(live_feed.sys.modules, fake_modules),
        ):
            deps_usb = live_feed._load_real_deps(wrist_skip=2, wrist_transport="usb")
            # detect_dual_ports must NOT have been called during _load_real_deps
            self.assertEqual(detect_calls, 0)
            self.assertIs(deps_usb.detect_ports, fake_detect_dual_ports)
            self.assertIs(deps_usb.open_usb_device, fake_usb_device)

            deps_usb.create_hub()
            live_feed._invoke_create_hub(deps_usb.create_hub, wrist_skip=3, wrist_transport="usb")

        self.assertEqual(len(hub_calls), 2)
        self.assertEqual(set(hub_calls[0].keys()), {"wrist_skip", "log"})
        self.assertEqual(hub_calls[0]["wrist_skip"], 2)
        self.assertTrue(callable(hub_calls[0]["log"]))
        self.assertEqual(set(hub_calls[1].keys()), {"wrist_skip", "log"})
        self.assertEqual(hub_calls[1]["wrist_skip"], 3)
        self.assertTrue(callable(hub_calls[1]["log"]))

        # When dual_usb cannot be imported in usb mode, must fail with driver_import_failed
        # and NEVER fall back to DualCameraHub / WiFi.
        wifi_hub_called = False

        class FailWifiHub:
            def __init__(self, **kwargs: Any) -> None:
                nonlocal wifi_hub_called
                wifi_hub_called = True
                raise AssertionError("usb mode must never fall back to WiFi DualCameraHub")

        mod_cameras = ModuleType("tools.imitation.cameras")
        mod_cameras.DualCameraHub = FailWifiHub  # type: ignore[attr-defined]
        mod_config = ModuleType("tools.imitation.config")
        mod_config.detect_hardware_ports = lambda: VALID_WIFI_PORTS  # type: ignore[attr-defined]
        mod_imitation_fail = ModuleType("tools.imitation")
        mod_imitation_fail.cameras = mod_cameras  # type: ignore[attr-defined]
        mod_imitation_fail.config = mod_config  # type: ignore[attr-defined]
        mod_tools_fail = ModuleType("tools")
        mod_tools_fail.imitation = mod_imitation_fail  # type: ignore[attr-defined]

        missing_usb_mods: dict[str, Any] = {
            "dummy_driver": mod_dummy_driver,
            "dummy_driver.ref_native": mod_ref_native,
            "tools": mod_tools_fail,
            "tools.imitation": mod_imitation_fail,
            "tools.imitation.cameras": mod_cameras,
            "tools.imitation.config": mod_config,
            "tools.imitation.dual_usb": None,
            "tools.imitation.usb_roles": None,
        }
        with (
            mock.patch.object(live_feed, "ensure_project_paths", return_value=(Path("."), Path("."))),
            mock.patch.dict(live_feed.sys.modules, missing_usb_mods),
            # This test simulates a missing camera driver after the hardware preflight.
            mock.patch.dict(live_feed.sys.modules, {
                "idle_300.cdc_health": SimpleNamespace(probe_cdc_ports=lambda: SimpleNamespace(ok=True)),
            }),
        ):
            err = io.StringIO()
            stats = live_feed.run_live_feed(
                seconds=0.1,
                wrist_transport="usb",
                deps=None,
                stdout=io.StringIO(),
                stderr=err,
            )
        self.assertEqual(stats.error, "driver_import_failed")
        self.assertFalse(wifi_hub_called)

        # Verify udp/tcp modes do NOT lazily import dual_usb or usb_roles
        wifi_calls: list[dict[str, Any]] = []

        class StubWifiHub:
            def __init__(self, **kwargs: Any) -> None:
                wifi_calls.append(kwargs)

        mod_cameras.DualCameraHub = StubWifiHub  # type: ignore[attr-defined]
        with (
            mock.patch.object(live_feed, "ensure_project_paths", return_value=(Path("."), Path("."))),
            mock.patch.dict(live_feed.sys.modules, missing_usb_mods),
        ):
            deps_udp = live_feed._load_real_deps(wrist_skip=1, wrist_transport="udp")
            deps_udp.create_hub()
            deps_tcp = live_feed._load_real_deps(wrist_skip=1, wrist_transport="tcp")
            deps_tcp.create_hub()
        self.assertEqual(len(wifi_calls), 2)
        self.assertIs(wifi_calls[0]["wrist_udp"], True)
        self.assertEqual(wifi_calls[0]["wrist_quality"], 25)
        self.assertNotIn("wrist_udp", wifi_calls[1])

    def test_usb_port_validation_otg_pair_and_original_ports(self) -> None:
        # Valid 5-port attribute object passes USB validation
        valid_obj = _make_dual_ports()
        self.assertTrue(live_feed.validate_hardware_ports(valid_obj, wrist_transport="usb"))

        # Valid 5-port object with .device wrappers also passes
        wrapped_obj = _make_dual_ports(
            cam_top_otg=SimpleNamespace(device="COM14"),
            cam_wrist_otg=SimpleNamespace(device="COM15"),
        )
        self.assertTrue(live_feed.validate_hardware_ports(wrapped_obj, wrist_transport="usb"))

        # Original 4-port dict still passes udp/tcp, but fails usb
        self.assertTrue(live_feed.validate_hardware_ports(VALID_WIFI_PORTS))
        self.assertTrue(live_feed.validate_hardware_ports(VALID_WIFI_PORTS, wrist_transport="tcp"))
        self.assertFalse(live_feed.validate_hardware_ports(VALID_WIFI_PORTS, wrist_transport="usb"))

        bad_usb_cases = [
            _make_dual_ports(cam_wrist_otg=None),
            _make_dual_ports(cam_wrist_otg=""),
            _make_dual_ports(cam_wrist_otg="   "),
            _make_dual_ports(cam_top_otg=None),
            _make_dual_ports(cam_top_otg=""),
            _make_dual_ports(cam_top_otg="COM14", cam_wrist_otg="COM14"),
            _make_dual_ports(cam_top_otg="COM14", cam_wrist_otg=" com14 "),
            _make_dual_ports(cam_wrist_otg="COM13"),  # duplicates cam_top_ctrl
            _make_dual_ports(cam_wrist_otg=["COM15", "COM16"]),
            _make_dual_ports(cam_wrist_otg=[]),
            _make_dual_ports(cam_wrist_otg=True),
            _make_dual_ports(cam_top_ctrl=None),
            _make_dual_ports(cam_wrist_ctrl=""),
            _make_dual_ports(cam_wrist_repl=None),
            _make_dual_ports(cam_wrist_ctrl="COM11"),  # duplicates cam_wrist_repl
        ]
        for bad_ports in bad_usb_cases:
            self.assertFalse(live_feed.validate_hardware_ports(bad_ports, wrist_transport="usb"))
            arm = FakeArmDevice([FakeSnapshot()])
            hub = FakeDualUsbHubNoKwargStop([], [])
            deps = live_feed.HardwareDeps(lambda: bad_ports, lambda: hub, lambda: arm)
            err = io.StringIO()
            stats = live_feed.run_live_feed(
                seconds=0.1,
                wrist_transport="usb",
                deps=deps,
                stdout=io.StringIO(),
                stderr=err,
            )
            self.assertEqual(stats.error, "port_check_failed")
            self.assertEqual(arm.entered, 0)
            self.assertEqual(hub.started, 0)

    def test_usb_live_capture_schema_diagnostics_and_cleanup(self) -> None:
        for hub_cls in (FakeDualUsbHubNoKwargStop, FakeDualUsbHubWithKwargStop):
            clk = FakeClock(start_ns=5_000_000_000)
            top_frames = _make_seq_frames("top", 4, 9_000_000_000)
            wrist_frames = _make_seq_frames("wrist", 3, 9_010_000_000)
            hub = hub_cls(top_frames, wrist_frames)
            arm = FakeArmDevice([FakeSnapshot()])
            seen: list[tuple[int, str]] = []

            def _make_hub(
                wrist_skip: int = 1,
                wrist_transport: str = "udp",
                _hub: Any = hub,
            ) -> Any:
                seen.append((wrist_skip, wrist_transport))
                return _hub

            out, err = io.StringIO(), io.StringIO()
            rc = live_feed.main(
                ["--live", "--seconds", "0.2", "--wrist-transport", "usb", "--wrist-skip", "2"],
                deps=live_feed.HardwareDeps(_make_dual_ports, _make_hub, lambda: arm),
                stdout=out,
                stderr=err,
                clock_ns=clk.clock_ns,
                sleep_fn=clk.sleep,
            )
            self.assertEqual(rc, 0)
            self.assertEqual(seen, [(2, "usb")])
            self.assertEqual(hub.started, 1)
            self.assertEqual(hub.stopped, 1)
            if isinstance(hub, FakeDualUsbHubWithKwargStop):
                self.assertEqual(hub.stop_calls, [True])
            self.assertEqual(arm.entered, 1)
            self.assertEqual(arm.exited, 1)
            self.assertTrue(set(arm.calls) <= {"power", "snapshot"})

            records = [json.loads(line) for line in out.getvalue().splitlines()]
            top_recs = [r for r in records if r["name"] == "cam_top"]
            wrist_recs = [r for r in records if r["name"] == "cam_wrist"]
            joint_recs = [r for r in records if r["name"] == "joints"]
            self.assertEqual([r["seq"] for r in top_recs], [1, 2, 3, 4])
            self.assertEqual([r["seq"] for r in wrist_recs], [1, 2, 3])
            self.assertEqual(base64.b64decode(wrist_recs[0]["jpeg_b64"]), b"\xff\xd8wrist-1")
            self.assertGreaterEqual(len(joint_recs), 5)

            summary = json.loads(err.getvalue().strip())
            self.assertEqual(summary["status"], "ok")
            self.assertEqual(summary["diagnostics"]["wrist_transport"], "usb")
            self.assertIsNone(summary["diagnostics"]["wrist_quality"])
            self.assertEqual(summary["diagnostics"]["wrist_skip"], 2)

    def test_usb_preserves_arm_safety_protections(self) -> None:
        # Precheck rejections: hub must never start
        precheck_cases = [
            ("arm_not_awake", FakeArmDevice([FakeSnapshot()], power_val=1), False),
            ("arm_enabled_rejected", FakeArmDevice([FakeSnapshot(flags=0x7E01)]), False),
            ("arm_not_settled", FakeArmDevice([FakeSnapshot(flags=0x7C01)]), True),
            (
                "arm_unstable",
                FakeArmDevice(
                    [
                        FakeSnapshot(q=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)),
                        FakeSnapshot(q=(0.15, 0.0, 0.0, 0.0, 0.0, 0.0)),
                    ]
                ),
                False,
            ),
            ("arm_fault", FakeArmDevice([FakeSnapshot(fault=1)]), False),
            ("arm_not_idle", FakeArmDevice([FakeSnapshot(state=2)]), False),
            ("arm_active", FakeArmDevice([FakeSnapshot(flags=0x0004)]), False),
        ]
        for expected_err, arm, obs_enabled in precheck_cases:
            clk = FakeClock()
            hub = FakeDualUsbHubNoKwargStop([], [])
            stats = live_feed.run_live_feed(
                seconds=0.2,
                observe_stationary_enabled=obs_enabled,
                wrist_transport="usb",
                deps=live_feed.HardwareDeps(_make_dual_ports, lambda: hub, lambda: arm),
                stdout=io.StringIO(),
                stderr=io.StringIO(),
                clock_ns=clk.clock_ns,
                sleep_fn=clk.sleep,
            )
            self.assertEqual(stats.error, expected_err)
            self.assertEqual(hub.started, 0)
            self.assertEqual(arm.exited, 1)

        # Runtime rejections: hub must be stopped and arm closed
        runtime_cases = [
            (
                "arm_motion_detected",
                [FakeSnapshot()] * 5 + [FakeSnapshot(q=(0.3, 10.0, -20.0, 5.0, 0.0, 15.0))],
            ),
            (
                "arm_enable_changed",
                [FakeSnapshot()] * 5 + [FakeSnapshot(flags=0x7E01)],
            ),
            (
                "arm_fault",
                [FakeSnapshot()] * 5 + [FakeSnapshot(fault=3)],
            ),
            (
                "arm_stale_feedback",
                [FakeSnapshot(age_ms=1)] * 4 + [FakeSnapshot(age_ms=30)],
            ),
        ]
        for expected_err, snaps in runtime_cases:
            clk = FakeClock()
            arm = FakeArmDevice(snaps)
            hub = FakeDualUsbHubNoKwargStop(
                _make_seq_frames("top", 120, 5_000_000_000),
                _make_seq_frames("wrist", 120, 5_000_000_000),
            )
            stats = live_feed.run_live_feed(
                seconds=1.5,
                wrist_transport="usb",
                deps=live_feed.HardwareDeps(_make_dual_ports, lambda: hub, lambda: arm),
                stdout=io.StringIO(),
                stderr=io.StringIO(),
                clock_ns=clk.clock_ns,
                sleep_fn=clk.sleep,
            )
            self.assertEqual(stats.error, expected_err)
            self.assertEqual(hub.started, 1)
            self.assertEqual(hub.stopped, 1)
            self.assertEqual(arm.exited, 1)

    def test_usb_hub_start_failure_aborts_without_wifi_fallback(self) -> None:
        clk = FakeClock()
        hub = FakeDualUsbHubNoKwargStop([], [], start_error=RuntimeError("otg open failed"))
        arm = FakeArmDevice([FakeSnapshot()])
        create_calls = 0

        def _create() -> FakeDualUsbHubNoKwargStop:
            nonlocal create_calls
            create_calls += 1
            return hub

        stats = live_feed.run_live_feed(
            seconds=0.2,
            wrist_transport="usb",
            deps=live_feed.HardwareDeps(_make_dual_ports, _create, lambda: arm),
            stdout=io.StringIO(),
            stderr=io.StringIO(),
            clock_ns=clk.clock_ns,
            sleep_fn=clk.sleep,
        )
        self.assertEqual(stats.error, "camera_start_failed")
        self.assertEqual(create_calls, 1)
        self.assertEqual(hub.started, 1)
        self.assertEqual(hub.stopped, 1)
        self.assertEqual(arm.exited, 1)

    def test_live_bridge_usb_forwarding_and_udp_tcp_compatibility(self) -> None:
        live_bridge = _import_live_bridge()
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
            rc_usb = live_bridge.run_bridge(
                seconds=5,
                observe_stationary_enabled=False,
                wrist_skip=2,
                wrist_transport="usb",
            )
            rc_udp = live_bridge.run_bridge(
                seconds=5,
                observe_stationary_enabled=False,
            )
            rc_tcp = live_bridge.run_bridge(
                seconds=5,
                observe_stationary_enabled=False,
                wrist_transport="tcp",
            )

        self.assertEqual(rc_usb, 0)
        self.assertEqual(rc_udp, 0)
        self.assertEqual(rc_tcp, 0)

        feed_cmds = [cmd for cmd in spawned_cmds if str(live_bridge.LIVE_FEED_PATH) in cmd]
        self.assertEqual(len(feed_cmds), 3)

        usb_cmd, udp_cmd, tcp_cmd = feed_cmds
        self.assertEqual(usb_cmd[usb_cmd.index("--wrist-transport") + 1], "usb")
        self.assertEqual(usb_cmd[usb_cmd.index("--wrist-skip") + 1], "2")
        self.assertNotIn("--wrist-quality", usb_cmd)

        self.assertEqual(udp_cmd[udp_cmd.index("--wrist-transport") + 1], "udp")
        self.assertEqual(udp_cmd[udp_cmd.index("--wrist-quality") + 1], "25")

        self.assertEqual(tcp_cmd[tcp_cmd.index("--wrist-transport") + 1], "tcp")
        self.assertNotIn("--wrist-quality", tcp_cmd)


if __name__ == "__main__":
    unittest.main()
