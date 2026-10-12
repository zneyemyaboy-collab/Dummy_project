"""Vision's same-frame 6D adapter must fail closed across lost observations."""

import importlib.util
from pathlib import Path
import sys
import types


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "canmv"))


def _load_runtime(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT.parent / "K230" / "_Color_Blocks"))
    image = types.ModuleType("image")
    image.TAG16H5 = 16
    color_detect = types.ModuleType("color_detect")
    color_detect.ColorDetector = object
    monkeypatch.setitem(sys.modules, "image", image)
    monkeypatch.setitem(sys.modules, "color_detect", color_detect)
    app_spec = importlib.util.spec_from_file_location(
        "cube_pose_app", ROOT / "canmv" / "cube_pose_app.py")
    app = importlib.util.module_from_spec(app_spec)
    monkeypatch.setitem(sys.modules, "cube_pose_app", app)
    app_spec.loader.exec_module(app)
    runtime_spec = importlib.util.spec_from_file_location(
        "tested_cube_pose_runtime", ROOT / "canmv" / "cube_pose_runtime.py")
    runtime_module = importlib.util.module_from_spec(runtime_spec)
    runtime_spec.loader.exec_module(runtime_module)
    return app, runtime_module


class _Tag:
    def corners(self):
        return ((190, 100), (210, 100), (210, 120), (190, 120))

    def id(self):
        return 0

    def family(self):
        return 16


class _Frame:
    def __init__(self, found=True):
        self.found = found

    def find_apriltags(self, families, roi=None):
        return [_Tag()] if self.found else []


def test_same_frame_pose_exposes_only_fresh_accepted_matrix(monkeypatch):
    app, runtime_module = _load_runtime(monkeypatch)
    result = {
        "T_camera_marker": [[1, 0, 0, 0], [0, 1, 0, 0],
                            [0, 0, 1, 300], [0, 0, 0, 1]],
        "reproj_err_px": 0.1,
        "reproj_err_max_px": 0.2,
        "ambiguity_ratio": 3.0,
    }
    monkeypatch.setattr(app, "_solve_cached",
                        lambda _frame, corners, _cache: ((corners, result), 0, 1))
    runtime = runtime_module.CubePoseRuntime()
    runtime.process(_Frame(), 1, 1000)
    found = runtime.snapshot()
    assert found["valid"] and found["state"] == "FOUND"
    assert found["T_camera_cube"][2][3] == 287.5
    assert found["actuation_enabled"] is False
    found["T_camera_cube"][2][3] = -1
    assert runtime.result.T_camera_cube[2][3] == 287.5

    runtime.process(_Frame(False), 2, 1010)
    held = runtime.snapshot()
    assert held["state"] == "HOLD" and not held["valid"]
    assert held["T_camera_cube"] is None
    for index in range(3, 6):
        runtime.process(_Frame(False), index, 1000 + index * 10)
    lost = runtime.snapshot()
    assert lost["state"] == "LOST" and lost["T_camera_cube"] is None

    result["ambiguity_ratio"] = 1.1
    runtime.process(_Frame(), 6, 1060)
    rejected = runtime.snapshot()
    assert not rejected["valid"] and rejected["T_camera_cube"] is None
    assert rejected["reason"] == "AMBIG"
    runtime.stop()
    assert app.get_latest_pose() is None
