"""俯视相机标定版本的离线测试，仅使用临时目录和合成图像。"""

import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from workbench.top_camera_store import CalibrationStore


def frame(seq=1, name="cam_top"):
    jpeg = cv2.imencode(".jpg", np.full((480, 640), seq, np.uint8))[1].tobytes()
    return SimpleNamespace(name=name, jpeg=jpeg, seq=seq, board_ms=10 * seq, pc_time=1.5 * seq)


def save(store, kind="plane", accepted=True):
    batches = {"fit": [frame()], "verify": [frame(2)]} if kind == "plane" else {"views": [frame()]}
    return store.save(kind, {"quality": {"accepted": accepted}, "rms_px": 0.2}, batches)


def test_evidence_and_metadata(tmp_path):
    store = CalibrationStore(tmp_path / "cam_top")
    assert not store.versions("plane") and store.active("plane") is None
    version = save(store)
    data = store.load(version)
    assert data["version"] == version and data["kind"] == "plane"
    assert data["camera"] == "cam_top" and data["rms_px"] == 0.2
    assert data["image"] == {"width": 640, "height": 480, "channel": 0, "rotate_180": False}
    assert data["board"] == store.board and len(data["manifest_sha256"]) == 64
    for group, seq in (("fit", 1), ("verify", 2)):
        record, = data["batches"][group]
        raw = (store.root / version / record["path"]).read_bytes()
        assert raw == frame(seq).jpeg and record["sha256"] == hashlib.sha256(raw).hexdigest()
        assert (record["seq"], record["board_ms"], record["pc_time"]) == (seq, 10 * seq, 1.5 * seq)
    assert store.active("plane") is None


def test_independent_pointer_and_rollback(tmp_path):
    store = CalibrationStore(tmp_path)
    old, new, intrinsics = save(store), save(store), save(store, "intrinsics")
    assert store.versions("plane") == [new, old]
    assert store.versions("intrinsics") == [intrinsics]
    store.activate("intrinsics", intrinsics)
    store.activate("plane", new)
    assert store.active("plane")["version"] == new
    store.activate("plane", old)
    for bad in (intrinsics, save(store, accepted=False), save(store, accepted="false")):
        with pytest.raises(ValueError):
            store.activate("plane", bad)
    assert store.versions("plane") == [new, old]
    assert CalibrationStore(tmp_path).active("plane")["version"] == old
    assert store.active("intrinsics")["version"] == intrinsics


@pytest.mark.parametrize("field,value", [
    ("manifest_sha256", "changed"), ("camera", "cam_wrist"),
    ("image", {"width": 320, "height": 240}), ("channel", 2), ("rotate_180", True),
])
def test_stale_or_incompatible_versions_are_excluded(tmp_path, field, value):
    store = CalibrationStore(tmp_path)
    version = save(store)
    data = store.activate("plane", version)
    data[field] = value
    (tmp_path / version / "result.json").write_text(json.dumps(data), encoding="utf-8")
    assert store.versions("plane") == [] and store.active("plane") is None
    with pytest.raises(ValueError):
        store.load(version)


def test_tamper_and_interrupted_publish_leave_pointer_intact(tmp_path, monkeypatch):
    store = CalibrationStore(tmp_path)
    old, new = save(store), save(store)
    store.activate("plane", old)
    before = set(tmp_path.iterdir())
    with monkeypatch.context() as patch:
        def fail(*args):
            raise OSError("写入中断")
        patch.setattr(Path, "replace", fail)
        with pytest.raises(OSError):
            store.activate("plane", new)
        patch.setattr(Path, "write_bytes", fail)
        with pytest.raises(OSError):
            save(store)
    assert set(tmp_path.iterdir()) == before
    (tmp_path / new / "fit_0000.jpg").write_bytes(b"changed")
    with pytest.raises(ValueError):
        store.activate("plane", new)
    assert store.active("plane")["version"] == old


def test_untrusted_paths_and_wrong_input(tmp_path):
    store = CalibrationStore(tmp_path)
    with pytest.raises(ValueError):
        store.load("../other")
    with pytest.raises(ValueError):
        store.active("../other")
    with pytest.raises(ValueError):
        store.save("intrinsics", {}, {"../other": [frame()]})
    with pytest.raises(ValueError):
        store.save("intrinsics", {}, {"views": [frame(name="cam_wrist")]})
    with pytest.raises(ValueError):
        store.save("intrinsics", {"camera": "cam_wrist"}, {"views": [frame()]})
    with pytest.raises(ValueError):
        store.save("plane", {"board": {"rows": 3}}, {"fit": [frame()], "verify": [frame(2)]})
    assert not list(tmp_path.iterdir())
