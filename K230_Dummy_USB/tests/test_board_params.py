"""跟踪参数压缩下发与板上缓存（10-24：观察位到进入跟踪前约 4 s 等待，其中下发 24 KB 参数占 2.7 s）离线测试。"""
import io
import pathlib
import sys
import types
import unittest
import zlib
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from tools.grasp import auto_grasp as ag  # noqa: E402
from tools.servo import servo_modes as sm  # noqa: E402
from tools.servo import track_servo as ts  # noqa: E402


def _params():
    settings = sm.TrackSettings.for_mode(sm.MODE_GRASP)
    return ts.track_params(list(ag.DEFAULT_BOARD_OBSERVATION_POSES[0]), ts.sim_reference_box(
        list(ag.DEFAULT_BOARD_OBSERVATION_POSES[0]), ts.reference_offset()), profile=ts.sim_profile(),
        **{k: v for k, v in settings.board_overrides(sm.MODE_GRASP).items() if k != "plane_mm"})


class _FakeDeflate(types.ModuleType):
    """电脑端替身：MicroPython deflate.DeflateIO(stream, ZLIB).read() = zlib 解压。"""
    ZLIB = 1

    def __init__(self):
        super().__init__("deflate")

    class DeflateIO:
        def __init__(self, stream, fmt):
            self.data = zlib.decompress(stream.read())

        def read(self):
            return self.data


class PackTests(unittest.TestCase):
    def test_packed_params_unpack_to_the_compacted_values_and_are_small(self):
        p = _params()
        expr = ts.pack_args(p)
        self.assertLess(len(expr), len(repr(p)) * .45)
        ns = ts.board_namespace()
        with mock.patch.dict(sys.modules, {"deflate": _FakeDeflate()}):
            value = eval(expr, ns)
        self.assertEqual(value, ts._compact(p))
        self.assertAlmostEqual(value["mount"]["r"][3][1][2], p["mount"]["r"][3][1][2], places=6)

    def test_compact_keeps_seven_significant_digits(self):
        self.assertEqual(ts._compact({"a": [123.456789123, (1e-9 * 3.14159265,)], "b": True, "c": 5}),
                         {"a": [123.4568, (3.141593e-09,)], "b": True, "c": 5})

    def test_call_uses_the_board_cache_and_sends_params_once(self):
        p = _params()
        calls = []

        def fake_board_call(port, call, timeout_s, on_event=None, params=None):
            calls.append((call, params))
            return {"status": "done"}

        with mock.patch.object(ts, "_board_call", fake_board_call):
            ts.call_packed(None, "_tk_run", p, "BLUE", 8.0, timeout_s=10)
            ts.call_packed(None, "_tk_run", dict(p), "BLUE", 8.0, timeout_s=10)
        (call1, params1), (call2, params2) = calls
        self.assertEqual(call1, "_tk_run(_TK_PV, 'BLUE', 8.0)")
        self.assertEqual(params1[0], params2[0])                     # 同一组参数同一个摘要 → 板上命中缓存
        self.assertTrue(params1[1].startswith("_tk_unpack(b'"))
        other = dict(p, q0=[v + 1.0 for v in p["q0"]])
        with mock.patch.object(ts, "_board_call", fake_board_call):
            ts.call_packed(None, "_tk_run", other, "BLUE", 8.0, timeout_s=10)
        self.assertNotEqual(calls[-1][1][0], params1[0])

    def test_board_call_sends_params_only_when_the_cache_misses(self):
        sent = []

        class FakeRepl:
            cached = None

            def __init__(self, port):
                pass

            def enter(self):
                pass

            def exit(self):
                pass

            def exec(self, code):
                sent.append(code)
                if code.startswith("print('V='"):
                    return "V=%r" % ts.board_source()[1]
                if code.startswith("print('K='"):
                    return "K=%r" % FakeRepl.cached
                if code.startswith("_TK_PV"):
                    FakeRepl.cached = code.split("_TK_PK = ")[1].strip().strip("'")
                    return ""
                if code.startswith("print('AP='"):
                    return "AP={'status': 'done'}"
                return ""

        fake = types.SimpleNamespace(RawRepl=FakeRepl)
        with mock.patch.dict(sys.modules, {"tools.nn.fast_upload": fake}):
            for _ in range(2):
                self.assertEqual(ts._board_call(None, "len(_TK_PV)", 5, params=("k1", "_tk_unpack(b'x')", {})),
                                 {"status": "done"})
        self.assertEqual(sum(1 for code in sent if code.startswith("_TK_PV")), 1)


class HoldKeepsVisionTests(unittest.TestCase):
    def test_hold_mode_borrows_the_running_camera(self):
        source = (ROOT / "tools" / "servo" / "servo_modes.py").read_text(encoding="utf-8")
        self.assertIn("prepare_hot_deploy(port, stop_vision=False)", source)


if __name__ == "__main__":
    unittest.main()
