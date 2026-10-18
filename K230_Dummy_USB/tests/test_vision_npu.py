"""视觉 NPU 后端（NPU 找框分颜色 + 框内 LAB 精修）的无硬件回归；不是实景识别率验收。"""

import importlib.util
import sys
import types
import unittest
from unittest.mock import patch

import numpy as np

import test_vision_pipeline as fixtures
from test_vision_pipeline import cfg, Blob, Image, VISION_ROOT


def load_npu_module():
    spec = importlib.util.spec_from_file_location("tested_npu_detector", VISION_ROOT / "npu_detector.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


npu_detector = load_npu_module()


def head_output(boxes, n=2184):
    """boxes：[(类别下标, 分数, cx, cy, w, h)]，坐标是 416x256 输入像素。"""
    out = np.zeros((1, 8, n), np.float32)
    out[0, 4:] = 0.01
    for i, (c, score, cx, cy, w, h) in enumerate(boxes):
        out[0, :4, i * 7] = (cx, cy, w, h)
        out[0, 4 + c, i * 7] = score
    return out


class DecodeTests(unittest.TestCase):
    def test_decode_maps_back_to_400x240_and_suppresses_duplicates(self):
        out = head_output([(3, .9, 120, 140, 40, 50), (3, .8, 121, 141, 40, 50), (0, .7, 300, 60, 30, 30)])
        kept = npu_detector.decode(out, np, conf=.35)
        self.assertEqual([(c, round(s, 2)) for c, s, _ in kept], [(3, .9), (0, .7)])
        np.testing.assert_allclose(kept[0][2], [92, 107, 132, 157])

    def test_threshold_and_max_boxes(self):
        boxes = [(1, .5 + i * .01, 30 + i * 30, 100, 20, 20) for i in range(10)]
        kept = npu_detector.decode(head_output(boxes), np, conf=.35, max_boxes=4)
        self.assertEqual(len(kept), 4)
        self.assertEqual(npu_detector.decode(head_output(boxes), np, conf=.9), [])

    def test_detections_clip_to_frame_and_drop_degenerate(self):
        dets = npu_detector.to_detections([(0, .9, [-5., 230., 30.2, 260.]), (1, .8, [10., 10., 11., 50.])])
        self.assertEqual(dets, [{"color": "RED", "score": .9, "x": 0, "y": 230, "w": 31, "h": 10}])


class FakeTensor:
    def __init__(self, array=None):
        self.array = array


class FakeKpu:
    def __init__(self, output):
        self.output, self.loaded, self.inputs = output, None, []

    def load_kmodel(self, path):
        self.loaded = path

    def set_input_tensor(self, index, tensor):
        self.inputs.append(tensor)

    def run(self):
        pass

    def get_output_tensor(self, index):
        return types.SimpleNamespace(to_numpy=lambda: self.output)


class FakeAi2d:
    def __init__(self):
        self.calls = {}

    def set_dtype(self, *args):
        self.calls["dtype"] = args

    def set_pad_param(self, *args):
        self.calls["pad"] = args

    def build(self, src, dst):
        self.calls["build"] = (src, dst)
        return types.SimpleNamespace(run=lambda a, b: self.calls.setdefault("runs", []).append((a, b)))


def fake_nn(output):
    kpu, ai2d = FakeKpu(output), FakeAi2d()
    nn = types.SimpleNamespace(kpu=lambda: kpu, ai2d=lambda: ai2d, from_numpy=FakeTensor,
                               ai2d_format=types.SimpleNamespace(NCHW_FMT=0))
    return nn, kpu, ai2d


class NpuCubeDetectorTests(unittest.TestCase):
    def test_pads_8px_with_114_and_feeds_ai2d_output_to_kpu(self):
        nn, kpu, ai2d = fake_nn(head_output([(2, .8, 208, 128, 40, 40)]))
        detector = npu_detector.NpuCubeDetector(cfg, nn=nn, np=np)
        frame = types.SimpleNamespace(to_numpy_ref=lambda: np.zeros((3, 240, 400), np.uint8))
        dets = detector.detect(frame)
        self.assertEqual(kpu.loaded, cfg.NPU_KMODEL_PATH)
        self.assertEqual(ai2d.calls["pad"], (True, [0, 0, 0, 0, 8, 8, 8, 8], 0, [114, 114, 114]))
        self.assertEqual(ai2d.calls["build"], ([1, 3, 240, 400], [1, 3, 256, 416]))
        self.assertIs(kpu.inputs[-1], detector.tensor)
        self.assertEqual(dets, [{"color": "GREEN", "score": dets[0]["score"], "x": 180, "y": 100,
                                 "w": 40, "h": 40}])

    def test_rejects_other_processing_resolution(self):
        other = types.SimpleNamespace(PROC_W=320, PROC_H=240)
        with self.assertRaises(ValueError):
            npu_detector.NpuCubeDetector(other, nn=object(), np=np)


class FakeNpu:
    def __init__(self, boxes=None, error=None):
        self.boxes, self.error, self.closed = boxes or [], error, False

    def detect(self, frame):
        if self.error:
            raise self.error
        return [dict(box) for box in self.boxes]

    def deinit(self):
        self.closed = True


def npu_box(color="YELLOW", x=88, y=105, w=49, h=59, score=.9):
    return {"color": color, "score": score, "x": x, "y": y, "w": w, "h": h}


class NpuBackendTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        fixtures.IntegrationTests.setUpClass()
        cls.Detector = fixtures.IntegrationTests.Detector

    def detector(self, npu):
        with patch.object(self.Detector, "_init_camera"):
            detector = self.Detector()
        detector.backend, detector.npu = "NPU", npu
        detector.npu_classes = npu_detector.CLASSES
        return detector

    def run_frames(self, detector, image, frames=1, start=0):
        result = []
        for i in range(frames):
            detector._npu_frame = object()
            result = detector.detect(image, (start + i) * 60)
        return result

    def test_lab_scan_limited_to_npu_box_and_colors_without_boxes_skipped(self):
        detector = self.detector(FakeNpu([npu_box()]))
        image = Image()
        out = self.run_frames(detector, image, 6)
        self.assertEqual(out[0]["color"], "YELLOW")
        self.assertEqual(out[0]["stable_state"], "TRACK")
        rois = [scan["roi"] for scan in image.scan_calls[:2]]
        margin = cfg.NPU_ROI_MARGIN
        # 每帧只扫两次：YELLOW 的 NPU 框（外扩）+ SKIN 全画面（不在模型类别里）。
        self.assertEqual(len(image.scan_calls), 12)
        self.assertIn((88 - margin, 105 - margin, 49 + 2 * margin, 59 + 2 * margin), rois)
        self.assertIn(cfg.SKIN_DETECTION_ROI, rois)
        diag = detector.diagnostics()
        self.assertEqual((diag["detector_backend"], diag["npu_boxes"], diag["npu_error"]), ("NPU", 1, None))
        self.assertIn("npu_ms", diag["timings"])

    def test_blob_centered_outside_npu_box_is_ignored(self):
        detector = self.detector(FakeNpu([npu_box(x=200, y=60, w=40, h=40)]))
        image = Image(blobs=[Blob()])          # 连通域在 (88,105) 附近，不在 NPU 框里
        self.assertEqual(self.run_frames(detector, image, 6), [])

    def test_relaxed_threshold_retry_inside_npu_box(self):
        detector = self.detector(FakeNpu([npu_box()]))
        image = Image()
        thresholds = []
        original = image.find_blobs
        base = tuple(detector.color_model.threshold("YELLOW"))

        def find_blobs(values, **kwargs):
            if kwargs["roi"] == cfg.SKIN_DETECTION_ROI:
                return []
            thresholds.append(tuple(values[0]))
            if tuple(values[0]) == base:
                return []                      # 原阈值在框内找不到
            return original(values, **kwargs)
        image.find_blobs = find_blobs
        out = self.run_frames(detector, image, 6)
        self.assertEqual(out[0]["color"], "YELLOW")
        self.assertTrue(out[0].get("npu_relaxed_threshold", True))
        self.assertEqual(thresholds[0], base)
        relaxed = thresholds[1]
        self.assertEqual(relaxed[0], max(0, base[0] - cfg.NPU_RELAX_L))
        self.assertEqual(relaxed[3], min(127, base[3] + cfg.NPU_RELAX_AB))
        self.assertEqual(detector.diagnostics()["npu_relaxed"], 1)

    def _relax_gate_case(self, box):
        detector = self.detector(FakeNpu([box]))
        image = Image()
        thresholds = []
        original = image.find_blobs
        base = tuple(detector.color_model.threshold("YELLOW"))

        def find_blobs(values, **kwargs):
            if kwargs["roi"] == cfg.SKIN_DETECTION_ROI:
                return []
            thresholds.append(tuple(values[0]))
            if tuple(values[0]) == base:
                return []                      # 原阈值在框内找不到
            return original(values, **kwargs)
        image.find_blobs = find_blobs
        return detector, self.run_frames(detector, image, 6), thresholds, base

    def test_low_score_box_is_not_relaxed(self):
        # 10-17 现场：干扰物被报成蓝框，放宽阈值后连出假候选。
        detector, out, thresholds, base = self._relax_gate_case(
            npu_box(score=cfg.NPU_RELAX_MIN_SCORE - .05))
        self.assertEqual(out, [])
        self.assertTrue(all(t == base for t in thresholds))
        diag = detector.diagnostics()
        self.assertEqual((diag["npu_relaxed"], diag["npu_relax_skipped"]), (0, 1))

    def test_elongated_box_is_not_relaxed(self):
        low, high = cfg.NPU_RELAX_ASPECT_RANGE
        for w, h in ((int(60 * high) + 6, 60), (30, int(30 / low) + 6)):
            detector, out, thresholds, base = self._relax_gate_case(npu_box(w=w, h=h))
            self.assertEqual(out, [], (w, h))
            self.assertTrue(all(t == base for t in thresholds))

    def test_confident_cube_box_still_relaxes(self):
        detector, out, thresholds, base = self._relax_gate_case(npu_box(score=.93))
        self.assertEqual(out[0]["color"], "YELLOW")
        self.assertNotEqual(thresholds[1], base)
        self.assertEqual(detector.diagnostics()["npu_relax_skipped"], 0)

    def test_partial_only_hit_is_replaced_by_full_relaxed_candidate(self):
        detector = self.detector(FakeNpu([npu_box()]))
        image = Image()
        original = image.find_blobs
        base = tuple(detector.color_model.threshold("YELLOW"))
        calls = []

        def find_blobs(values, **kwargs):
            if kwargs["roi"] == cfg.SKIN_DETECTION_ROI:
                return []
            calls.append(tuple(values[0]) == base)
            return original(values, **kwargs)
        image.find_blobs = find_blobs
        real = detector._scan_color

        def scan(img, name, threshold, *args):
            found = real(img, name, threshold, *args)
            if tuple(threshold) == base:
                for item in found:
                    item["is_partial"] = True      # 原阈值只连出残缺候选
            return found
        detector._scan_color = scan
        out = self.run_frames(detector, image, 6)
        self.assertEqual(out[0]["color"], "YELLOW")
        self.assertEqual(out[0]["stable_state"], "TRACK")
        self.assertEqual(calls[:2], [True, False])  # 先原阈值，再放宽
        self.assertEqual(detector.diagnostics()["npu_relaxed"], 1)

    def test_relaxed_candidate_still_needs_lab_color_agreement(self):
        detector = self.detector(FakeNpu([npu_box()]))
        image = Image(lab=(40, -7, -5))        # 灰色：NPU 说是黄块，但颜色复核不通过
        self.assertEqual(self.run_frames(detector, image, 8), [])

    def test_existing_track_missing_from_npu_falls_back_to_full_frame_lab(self):
        npu = FakeNpu([npu_box()])
        detector = self.detector(npu)
        image = Image()
        self.run_frames(detector, image, 6)
        npu.boxes = []                          # NPU 这一帧没看到（如被夹爪挡住）
        image.scan_calls.clear()
        out = self.run_frames(detector, image, 1, start=6)
        self.assertEqual(out[0]["color"], "YELLOW")
        self.assertTrue(out[0]["fresh"])
        self.assertIn(cfg.DETECTION_ROI, [scan["roi"] for scan in image.scan_calls])
        self.assertEqual(detector.diagnostics()["npu_lab_fallback"], 1)

    def test_inference_error_falls_back_to_lab_permanently(self):
        npu = FakeNpu(error=RuntimeError("kpu"))
        detector = self.detector(npu)
        image = Image()
        out = self.run_frames(detector, image, 6)
        self.assertEqual(out[0]["color"], "YELLOW")
        diag = detector.diagnostics()
        self.assertEqual(diag["detector_backend"], "LAB")
        self.assertIn("RuntimeError: kpu", diag["npu_error"])
        self.assertTrue(npu.closed)
        self.assertIsNone(detector.npu)

    def test_missing_npu_frame_uses_lab_for_that_frame_only(self):
        detector = self.detector(FakeNpu([]))
        image = Image()
        for i in range(6):
            detector._npu_frame = None         # chn1 没取到帧
            out = detector.detect(image, i * 60)
        self.assertEqual(out[0]["color"], "YELLOW")
        self.assertEqual(detector.backend, "NPU")
        self.assertIsNone(detector.diagnostics()["npu_boxes"])

    def test_model_load_failure_keeps_camera_and_uses_lab(self):
        with patch.object(self.Detector, "_init_camera"):
            detector = self.Detector()
        broken = types.ModuleType("npu_detector")
        broken.CLASSES = npu_detector.CLASSES

        def fail(cfg):
            raise OSError("no kmodel")
        broken.NpuCubeDetector = fail
        detector.backend = "NPU"
        with patch.dict(sys.modules, {"npu_detector": broken}):
            detector._init_npu()
        self.assertEqual(detector.backend, "LAB")
        self.assertIsNone(detector.npu)
        self.assertIn("OSError: no kmodel", detector.npu_error)

    def test_default_backend_is_lab(self):
        self.assertEqual(cfg.DETECTOR_BACKEND, "LAB")
        with patch.object(self.Detector, "_init_camera"):
            detector = self.Detector()
        self.assertIsNone(detector.npu)
        self.assertEqual(detector.diagnostics()["detector_backend"], "LAB")


if __name__ == "__main__":
    unittest.main()
