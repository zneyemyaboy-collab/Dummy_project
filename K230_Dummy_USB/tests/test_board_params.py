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
        self.assertEqual(call1, "_tk_run(_TK_PC[%r], 'BLUE', 8.0)" % params1[0])
        self.assertEqual(params1[0], params2[0])                     # 同一组参数同一个摘要 → 板上命中缓存
        self.assertTrue(params1[1].startswith("_tk_unpack(b'"))
        other = dict(p, q0=[v + 1.0 for v in p["q0"]])
        with mock.patch.object(ts, "_board_call", fake_board_call):
            ts.call_packed(None, "_tk_run", other, "BLUE", 8.0, timeout_s=10)
        self.assertNotEqual(calls[-1][1][0], params1[0])

    def test_board_call_sends_params_only_when_the_cache_misses(self):
        repl = _BoardRepl()
        fake = types.SimpleNamespace(RawRepl=lambda port: repl)
        with mock.patch.dict(sys.modules, {"tools.nn.fast_upload": fake}):
            for key in ("k1", "k1", "k2", "k1"):          # 两组参数来回切换：每组只下发一次
                self.assertEqual(ts._board_call(None, "len(_TK_PC)", 5, params=(key, "_tk_unpack(b'x')", {})),
                                 {"status": "done"})
        self.assertEqual(repl.stored, ["k1", "k2"])
        self.assertEqual(repl.pasted, 1)
        # 每次调用：暂停视觉、查版本和缓存、调用，共 3 次往返（缓存命中时）
        self.assertEqual(len(repl.sent), 2 * 3 + 2 * 4 + 1)

    def test_new_code_clears_the_param_cache(self):
        repl = _BoardRepl()
        fake = types.SimpleNamespace(RawRepl=lambda port: repl)
        with mock.patch.dict(sys.modules, {"tools.nn.fast_upload": fake}):
            ts._board_call(None, "1", 5, params=("k1", "_tk_unpack(b'x')", {}))
            repl.tag = "old"                               # 板上换成了别的版本（例如另一台电脑粘过）
            ts._board_call(None, "1", 5, params=("k1", "_tk_unpack(b'x')", {}))
        self.assertEqual((repl.pasted, repl.stored), (2, ["k1", "k1"]))

    def test_prewarm_pastes_once_without_touching_vision(self):
        repl = _BoardRepl()
        fake = types.SimpleNamespace(RawRepl=lambda port: repl)
        with mock.patch.dict(sys.modules, {"tools.nn.fast_upload": fake}):
            self.assertEqual(ts.prewarm(None), "packed")
            self.assertEqual(ts.prewarm(None), "cached")
        self.assertEqual(repl.pasted, 1)
        self.assertFalse(any("lend_camera" in code for code in repl.sent))
        self.assertEqual(repl.exits, 2)

    def test_prewarm_does_not_fall_back_to_the_slow_plain_paste(self):
        repl = _BoardRepl()
        original = repl.exec

        def corrupt(code):
            if code.startswith("import deflate"):
                raise RuntimeError("SyntaxError: invalid syntax")
            return original(code)
        repl.exec = corrupt
        fake = types.SimpleNamespace(RawRepl=lambda port: repl)
        with mock.patch.dict(sys.modules, {"tools.nn.fast_upload": fake}):
            with self.assertRaises(RuntimeError):
                ts.prewarm(None)
        self.assertEqual((repl.pasted, repl.exits), (0, 1))

    def test_board_calls_use_the_short_repl_settle(self):
        repl = _BoardRepl()
        fake = types.SimpleNamespace(RawRepl=lambda port: repl)
        with mock.patch.dict(sys.modules, {"tools.nn.fast_upload": fake}):
            ts._board_call(None, "1", 5)
        self.assertEqual(repl.settle_s, ts.BOARD_SETTLE_S)
        from tools.nn.fast_upload import RawRepl
        self.assertEqual(RawRepl.settle_s, 0.2)                    # 上传模型等其他用途不变

    def test_paste_prefers_the_builtin_base64_decoder(self):
        repl = _BoardRepl()
        ts.paste_source(repl, "x = 1\n", "t")
        code = repl.sent[-1]
        self.assertLess(code.index("import ubinascii as _dba"), code.index("import binascii as _dba"))
        self.assertIn("_TK_PC = {}", code)


class _BoardRepl:
    """RawRepl 替身：记下板上的代码版本和参数缓存。"""

    def __init__(self):
        self.sent, self.stored, self.pasted, self.exits = [], [], 0, 0
        self.tag, self.cache = None, set()

    def enter(self):
        pass

    def exit(self):
        self.exits += 1

    def exec(self, code):
        self.sent.append(code)
        if code.startswith("print('V='"):
            key = code.split(" + repr(")[2].split(" in globals()")[0]
            return "V=%r K=%r" % (self.tag, eval(key) in self.cache)
        if "_TK_SRC_TAG = " in code:
            self.pasted += 1
            self.tag, self.cache = code.rsplit("_TK_SRC_TAG = ", 1)[1].strip().strip("'"), set()
            return ""
        if code.startswith("_TK_PC = globals()"):
            key = code.split("_TK_PC[")[1].split("]")[0].strip("'")
            self.stored.append(key)
            self.cache.add(key)
            return ""
        if code.startswith("print('AP='"):
            return "AP={'status': 'done'}"
        return ""


class HoldKeepsVisionTests(unittest.TestCase):
    def test_hold_mode_borrows_the_running_camera(self):
        source = (ROOT / "tools" / "servo" / "servo_modes.py").read_text(encoding="utf-8")
        self.assertIn("prepare_hot_deploy(port, stop_vision=False)", source)


if __name__ == "__main__":
    unittest.main()
