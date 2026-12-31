"""浏览器俯视标定的采集、启用与移位复核。不打开串口。"""

from unittest.mock import patch

import cv2
import numpy as np
import pytest

from tools.calibration.board_model import make_board
from tools.imitation.cameras import CameraFrame
from workbench import top_camera as top
from workbench.top_camera_store import CalibrationStore


@pytest.fixture
def scene(tmp_path, monkeypatch):
    session = top.TopCameraSession(CalibrationStore(tmp_path))
    # 2 px/mm 的标定板，四边留白。时间来自测试时钟，避免真实等待。
    surface = make_board(session.board).generateImage((364, 440))
    def picture(offset=0):
        img = np.full((480, 640), 255, np.uint8)
        img[20:460, 138+offset:502+offset] = surface
        return cv2.imencode(".jpg", img)[1].tobytes()
    still, moved = picture(), picture(20)
    clock = [0.0]
    monkeypatch.setattr(top, "time", type("Clock", (), {"monotonic": lambda: clock[0]}))

    def step(offset=False, dt=.21):
        clock[0] += dt
        n = int(clock[0] * 1000)
        return session.update(CameraFrame("cam_top", moved if offset else still,
                                          clock[0], clock[0], n, n))
    step()
    return session, step


def collect(session, step):
    session.begin()
    for i in range(top.FIT + top.VERIFY):
        version = step(dt=1.1 if i == top.FIT else .21)
    return version


def test_calibration_is_staged_and_revalidated_on_activation(scene):
    s, step = scene
    version = collect(s, step)
    assert s.store.active("plane") is None
    assert s.read_point((320, 240)) is None
    step(True)
    with pytest.raises(ValueError, match="不符"):
        s.activate("plane", version)
    step()
    s.activate("plane", version)
    assert s.read_point((319.5, 239.5)) == pytest.approx((91, 110), abs=.1)
    assert s.read_point((0, 0)) is None
    assert top.TopCameraSession(s.store).active["plane"]["version"] == version
    step(True)
    assert s.drift == pytest.approx(20, abs=.1)
    assert s.read_point((320, 240)) is None
    step()
    assert s.read_point((320, 240)) is not None
    s.update(None)
    assert s.read_point((320, 240)) is None


def test_duplicates_and_interruption_do_not_produce_versions(scene):
    s, step = scene
    s.begin()
    step()
    s.update(s.frame)
    assert len(s.batch) == 1
    with pytest.raises(ValueError, match="中断"):
        s.update(None)
    assert s.batch is None and s.store.versions("plane") == []
    with pytest.raises(ValueError):
        s.begin()


def test_bad_frames_and_stale_camera_never_report_coordinates(scene):
    s, step = scene
    s.activate("plane", collect(s, step))
    valid = s.frame
    step(dt=1.0)
    s.update(valid)
    assert not s.fresh and s.read_point((320, 240)) is None
    step()
    with pytest.raises(ValueError):
        s.update(CameraFrame("cam_top", b"invalid", 0, s.frame.mono_time, 0))
    assert s.read_point((320, 240)) is None


def test_lens_capture_does_not_count_duplicate_views(scene):
    s, step = scene
    s.add_view()
    step()
    with pytest.raises(ValueError, match="角度"):
        s.add_view()
    step(True)
    s.add_view()
    assert len(s.views) == 2
    s.reset_stream()
    assert not s.views


def test_auto_capture_waits_for_stability_and_keeps_unique_poses(scene):
    s, step = scene
    s.toggle_auto()
    with pytest.raises(ValueError, match="暂停"):
        s.begin()
    for offset in (True, False, True, False, True):
        step(offset)
    assert not s.views
    for _ in range(8):
        step()
    assert len(s.views) == 1
    for _ in range(6):
        step(True)
    assert len(s.views) == 2
    assert len(list((s.store.root / "captures").glob("*/*.jpg"))) == 2
    s.toggle_auto()
    assert not s.auto
    s.begin()
    s.reset_stream()
    assert not s.auto and not s.views and s.batch is None


def test_ambiguous_or_missing_otg_never_starts_a_camera():
    device = type("Port", (), dict(vid=0x1209, pid=0xABD1, hwid="", description="", device="COM15"))
    for ports in ([], [device, device]):
        with patch.object(top.list_ports, "comports", return_value=ports), patch.object(top, "CamTopClient") as ctor:
            with pytest.raises(ValueError, match="唯一"):
                top.camera_client()
            ctor.assert_not_called()
