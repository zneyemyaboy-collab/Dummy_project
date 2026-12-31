"""离线测试，只使用临时回环端口和合成图像。"""

from dataclasses import replace
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
from queue import Empty, Queue
import threading
import time

import numpy as np
from PIL import Image
import pytest

from workbench import dual_view as dual


def jpeg(level, size=(640, 480)):
    stream = BytesIO()
    Image.new("L", size, level).save(stream, format="JPEG")
    return stream.getvalue()


A, B, C = jpeg(30), jpeg(100), jpeg(200)
TOP = dual.CameraFrame("cam_top", A, 1000., 9.8, 1)
WRIST = dual.CameraFrame("cam_wrist", B, 999., 9.95, 1)


def test_native_time_uses_monotonic_clock():
    assert dual.validate_pair(TOP, WRIST, now=10) == pytest.approx(150)
    assert dual.validate_pair(replace(TOP, mono_time=9.3),
                              replace(WRIST, mono_time=9.55), now=10) == 250


@pytest.mark.parametrize("candidate, reason", [
    (None, "缺帧"), (WRIST, "名称"), (replace(TOP, mono_time=10.1), "未来"),
    (replace(TOP, mono_time=9.29), "700"), (replace(TOP, mono_time=9.6), "250"),
    (replace(TOP, mono_time=float("nan")), "时间无效"),
    (replace(TOP, jpeg=A[:-2]), "JPEG"), (replace(TOP, jpeg=b"\xff\xd8xyz\xff\xd9"), "JPEG"),
    (replace(TOP, jpeg=jpeg(50, (320, 240))), "尺寸"),
])
def test_invalid_snapshots(candidate, reason):
    with pytest.raises(ValueError, match=reason):
        dual.validate_pair(candidate, WRIST, now=10)


def test_replay_is_explicit_and_never_live(tmp_path, monkeypatch):
    monkeypatch.setattr(dual, "_DATASET", tmp_path)
    root = tmp_path / "episode_0002"
    for name, data in zip(dual.CAMERA_NAMES, (A, B)):
        (root / name).mkdir(parents=True)
        (root / name / "000000.jpg").write_bytes(data)
    np.savez(root / "data.npz", timestamps=[100.], cam_top_age_ms=[70.], cam_wrist_age_ms=[40.])
    top, wrist = dual.replay_pair(2, 0)
    assert top.jpeg == A and wrist.jpeg == B
    assert top.pc_time == pytest.approx(99.93)
    assert wrist.mono_time - top.mono_time == pytest.approx(0.03)
    with pytest.raises(ValueError, match="离线"):
        dual.validate_pair(top, wrist, now=0)
    for episode, index in [(2, -1), (2, 1), (3, 0), ("../", 0)]:
        with pytest.raises(ValueError, match="回放"):
            dual.replay_pair(episode, index)


def until(predicate, timeout=2.5):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.01)
    pytest.fail("未如期收到模拟图像流状态")


@pytest.fixture
def simulator(monkeypatch):
    queues = {name: Queue() for name in dual.CAMERA_NAMES}
    calls = []
    done = threading.Event()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            calls.append((self.command, self.path))
            source = queues[self.path.split("/")[-1]]
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            while not done.is_set():
                try:
                    image = source.get(timeout=0.1)
                except Empty:
                    continue
                if image is None:
                    return
                header = b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(image)
                try:
                    self.wfile.write(header + image + b"\r\n")
                except OSError:
                    return

        def do_POST(self):
            calls.append((self.command, self.path))
            self.send_error(405)

    with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as server:
        assert server.server_port != 8766
        monkeypatch.setattr(dual, "_PORT", server.server_port)
        thread = threading.Thread(target=server.serve_forever, args=(0.02,), daemon=True)
        thread.start()
        source = dual.RecorderSource()
        try:
            yield source, queues, calls
        finally:
            source.stop()
            done.set()
            server.shutdown()
            thread.join(1)
            assert all(method == "GET" and path in ("/mjpg/cam_top", "/mjpg/cam_wrist")
                       for method, path in calls)


def test_continuity_disconnect_and_stop(simulator):
    source, queues, calls = simulator
    source.start()
    source.start()
    until(lambda: len(calls) == 2)
    for q in queues.values():
        q.put(A)
        q.put(A)
    time.sleep(0.07)
    assert source.latest() == (None, None) and source.error
    for q in queues.values():
        q.put(B)
    until(lambda: all(source.latest()))
    top, wrist = source.latest()
    assert not source.error and dual.validate_pair(top, wrist) <= 250
    queues["cam_wrist"].put(None)
    until(lambda: source.latest()[1] is None)
    assert "腕部" in source.error
    queues["cam_top"].put(None)
    until(lambda: source.latest()[0] is None)
    assert source.latest() == (None, None) and "俯视" in source.error
    until(lambda: len(calls) >= 4)
    for q in queues.values():
        q.put(B)
    time.sleep(0.05)
    assert source.latest() == (None, None)
    for q in queues.values():
        q.put(C)
    until(lambda: all(source.latest()))
    assert source.latest()[0].seq > top.seq
    start = time.monotonic()
    source.stop()
    assert time.monotonic() - start < 0.5
    assert source.latest() == (None, None)
    source.start()
    until(lambda: len(calls) >= 6)
    assert source.latest() == (None, None)


def test_frozen_stream_cannot_refresh_time(simulator):
    source, queues, _ = simulator
    source.start()
    for q in queues.values():
        q.put(A)
        q.put(B)
    until(lambda: all(source.latest()))
    for _ in range(9):
        queues["cam_top"].put(B)
        time.sleep(0.09)
    assert source.latest() == (None, None) and "俯视" in source.error


def test_invalid_mjpeg_clears_last_image(simulator):
    source, queues, _ = simulator
    source.start()
    for q in queues.values():
        q.put(A)
        q.put(B)
    until(lambda: all(source.latest()))
    queues["cam_top"].put(b"not JPEG")
    until(lambda: "JPEG" in source.error)
    assert source.latest()[0] is None
