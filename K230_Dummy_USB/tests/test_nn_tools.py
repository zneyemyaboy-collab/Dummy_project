"""NPU 检测：板端解码与混合量化方案（离线，不访问硬件）。"""

import ast
import importlib.util
import pathlib
import sys
import types
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from tools.nn import compile_kmodel, mixed_quant_scheme  # noqa: E402

PROBE = ROOT / "canmv" / "nn_detect_probe.py"


def load_probe():
    """用电脑端 numpy 冒充 ulab 导入板端探针，只测纯计算部分。"""
    ulab = types.ModuleType("ulab")
    ulab.numpy = np
    spec = importlib.util.spec_from_file_location("nn_detect_probe_under_test", PROBE)
    module = importlib.util.module_from_spec(spec)
    with mock.patch.dict(sys.modules, {"ulab": ulab}):
        spec.loader.exec_module(module)
    return module, ulab


def fake_output(seed=0, n=2184, hits=12):
    rng = np.random.default_rng(seed)
    out = np.zeros((1, 8, n), np.float32)
    out[0, 0] = rng.uniform(0, 416, n)
    out[0, 1] = rng.uniform(0, 256, n)
    out[0, 2:4] = rng.uniform(10, 60, (2, n))
    out[0, 4:] = rng.uniform(0, 0.2, (4, n))
    picked = rng.choice(n, hits, replace=False)
    out[0, 4 + rng.integers(0, 4, hits), picked] = rng.uniform(0.3, 0.99, hits)
    return out


class ProbeDecodeTests(unittest.TestCase):
    def setUp(self):
        self.probe, self.ulab = load_probe()
        self.patch = mock.patch.dict(sys.modules, {"ulab": self.ulab})
        self.patch.start()

    def tearDown(self):
        self.patch.stop()

    def test_vector_decode_matches_reference_loop(self):
        for seed in range(5):
            out = fake_output(seed)
            for conf in (0.25, 0.1):
                self.assertEqual(self.probe.decode(out, conf), self.probe.decode_reference(out, conf))

    def test_vector_decode_matches_pc_decoder(self):
        out = fake_output(7)
        board = self.probe.decode(out)
        pc = compile_kmodel.decode(out)
        self.assertEqual([(self.probe.CLASSES.index(c), s) for c, s, _ in board],
                         [(c, round(s, 3)) for c, s, _ in pc])
        for (_, _, a), (_, _, b) in zip(board, pc):
            np.testing.assert_allclose(a, b, atol=0.06)

    def test_no_candidates_returns_empty(self):
        out = np.zeros((1, 8, 2184), np.float32)
        self.assertEqual(self.probe.decode(out), [])

    def test_pad_geometry_matches_compiler(self):
        self.assertEqual((self.probe.W, self.probe.H), (compile_kmodel.W, compile_kmodel.H))
        self.assertEqual((self.probe.PAD_X, self.probe.PAD_Y),
                         (compile_kmodel.PAD_X, compile_kmodel.PAD_Y))
        self.assertEqual(self.probe.PAD_VALUE, compile_kmodel.PAD_VALUE)


class ProbeSafetyTests(unittest.TestCase):
    def test_probe_imports_no_motion_modules(self):
        tree = ast.parse(PROBE.read_text(encoding="utf-8"))
        names = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                names |= {a.name for a in node.names}
            elif isinstance(node, ast.ImportFrom):
                names.add(node.module)
        forbidden = {n for n in names if n and ("dummy" in n or "gripper" in n or "motion" in n)}
        self.assertEqual(forbidden, set())


class MixedSchemeTests(unittest.TestCase):
    def scheme(self):
        return {"Version": "1.0", "Model": None, "Outputs": [
            {"Name": "model.0.conv.weight", "DataType": "u8", "DataRangeMode": "by_channel",
             "DataRange": [{"Min": -1, "Max": 1}]},
            {"Name": "model.22.cv2.0.0.conv.weight", "DataType": "u8", "DataRangeMode": "by_channel",
             "DataRange": [{"Min": -1, "Max": 1}]},
            {"Name": "/model.22/cv2.0/cv2.0.0/conv/Conv_output_0", "DataType": "u8",
             "DataRangeMode": "by_tensor", "DataRange": [{"Min": -3, "Max": 5}]},
            {"Name": "model.22.cv3.0.0.conv.weight", "DataType": "u8", "DataRangeMode": "by_channel",
             "DataRange": [{"Min": -1, "Max": 1}]},
        ]}

    def test_only_matching_weights_change_by_default(self):
        scheme = self.scheme()
        changed = mixed_quant_scheme.apply(scheme, [r"^model\.22\.cv2\."])
        self.assertEqual(changed, ["model.22.cv2.0.0.conv.weight"])
        self.assertEqual([o["DataType"] for o in scheme["Outputs"]], ["u8", "i16", "u8", "u8"])
        self.assertEqual(scheme["Outputs"][1]["DataRange"], [{"Min": -1, "Max": 1}])

    def test_activations_flag_includes_matching_activations(self):
        scheme = self.scheme()
        changed = mixed_quant_scheme.apply(scheme, [r"model\.22.cv2"], activations=True)
        self.assertEqual(len(changed), 2)
        self.assertEqual(scheme["Outputs"][2]["DataType"], "i16")


if __name__ == "__main__":
    unittest.main()
