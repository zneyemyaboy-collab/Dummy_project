"""MarkerDetector：上一帧附近 ROI 检测、首次自检、定期全图与漏检兜底。"""

import importlib.util
from pathlib import Path
import sys
import types


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "canmv"))

FAMILY = 16


def _load_app(monkeypatch):
    vision_root = ROOT.parent / "K230" / "_Color_Blocks"
    monkeypatch.syspath_prepend(str(vision_root))
    fake_image = types.ModuleType("image")
    fake_image.TAG16H5 = FAMILY
    fake_detect = types.ModuleType("color_detect")
    fake_detect.ColorDetector = object
    monkeypatch.setitem(sys.modules, "image", fake_image)
    monkeypatch.setitem(sys.modules, "color_detect", fake_detect)
    spec = importlib.util.spec_from_file_location(
        "tested_cube_pose_app_roi", ROOT / "canmv" / "cube_pose_app.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class _Tag:
    def __init__(self, corners, tag_id=0, family=FAMILY):
        self._corners = tuple(corners)
        self._id = tag_id
        self._family = family

    def id(self):
        return self._id

    def family(self):
        return self._family

    def corners(self):
        return self._corners


def _square(x, y, side=25):
    return ((x, y), (x + side, y), (x + side, y + side), (x, y + side))


class _Frame:
    """模拟 find_apriltags；roi_relative=True 模拟按 ROI 原点返回角点的固件。"""

    def __init__(self, tags, roi_relative=False):
        self.tags = tags
        self.roi_relative = roi_relative
        self.calls = []

    def find_apriltags(self, families, roi=None):
        self.calls.append("FULL" if roi is None else "ROI")
        if roi is None:
            return list(self.tags)
        x0, y0, w, h = roi
        found = []
        for tag in self.tags:
            if all(x0 <= u < x0 + w and y0 <= v < y0 + h for u, v in tag.corners()):
                if self.roi_relative:
                    found.append(_Tag([(u - x0, v - y0) for u, v in tag.corners()],
                                      tag.id(), tag.family()))
                else:
                    found.append(tag)
        return found


def _detector(app, **kwargs):
    options = dict(enabled=True, margin_min_px=24, margin_scale=1.0,
                   full_every_n=15, verify_tol_px=1.0)
    options.update(kwargs)
    return app.MarkerDetector((400, 240), **options)


def test_roi_verifies_once_then_uses_roi_only(monkeypatch):
    app = _load_app(monkeypatch)
    detector = _detector(app)
    tag = _Tag(_square(180, 140))
    frame = _Frame([tag, _Tag(_square(20, 20), tag_id=3)])
    assert detector.detect(frame) is tag and detector.mode == "FULL"
    assert detector.roi == (155, 115, 76, 76)
    frame.calls.clear()
    assert detector.detect(frame) is tag and detector.mode == "ROI"
    assert frame.calls == ["ROI", "FULL"] and detector.verified
    frame.calls.clear()
    assert detector.detect(frame) is tag and frame.calls == ["ROI"]


def test_full_frame_every_n_keeps_duplicate_id_check(monkeypatch):
    app = _load_app(monkeypatch)
    detector = _detector(app, full_every_n=4)
    tag = _Tag(_square(180, 140))
    frame = _Frame([tag])
    modes = []
    for _ in range(9):
        detector.detect(frame)
        modes.append(frame.calls[-1])
    # 第 1 帧全图；第 2 帧 ROI+自检全图；之后每 4 帧至少一次全图。
    assert modes.count("FULL") >= 3
    # 远处出现同 ID 复制件：ROI 内仍唯一，下一次全图必须拒绝。
    frame.tags = [tag, _Tag(_square(20, 20))]
    results = [detector.detect(frame) for _ in range(4)]
    assert None in results
    assert detector.roi is None  # 拒绝后清空 ROI，下一帧全图。


def test_roi_relative_firmware_disables_roi(monkeypatch, capsys):
    app = _load_app(monkeypatch)
    detector = _detector(app)
    tag = _Tag(_square(180, 140))
    frame = _Frame([tag], roi_relative=True)
    detector.detect(frame)
    result = detector.detect(frame)
    assert result is tag  # 退回同帧全图结果，坐标正确
    assert not detector.enabled and detector.roi is None
    assert "POSE_ROI,disabled" in capsys.readouterr().out
    frame.calls.clear()
    detector.detect(frame)
    assert frame.calls == ["FULL"]


def test_tag_leaving_roi_falls_back_to_full_same_frame(monkeypatch):
    app = _load_app(monkeypatch)
    detector = _detector(app)
    first = _Tag(_square(180, 140))
    detector.detect(_Frame([first]))
    detector.detect(_Frame([first]))  # 自检通过
    moved = _Tag(_square(300, 40))
    frame = _Frame([moved])
    assert detector.detect(frame) is moved
    assert detector.mode == "MISS" and frame.calls == ["ROI", "FULL"]
    assert detector.roi[0] <= 300 and detector.roi[1] <= 40


def test_roi_is_clamped_to_image(monkeypatch):
    app = _load_app(monkeypatch)
    detector = _detector(app)
    detector.detect(_Frame([_Tag(_square(380, 220, side=15))]))
    x, y, w, h = detector.roi
    assert x >= 0 and y >= 0 and x + w <= 400 and y + h <= 240


def test_disabled_detector_always_full(monkeypatch):
    app = _load_app(monkeypatch)
    detector = _detector(app, enabled=False)
    frame = _Frame([_Tag(_square(180, 140))])
    for _ in range(3):
        detector.detect(frame)
    assert frame.calls == ["FULL"] * 3 and detector.roi is None
