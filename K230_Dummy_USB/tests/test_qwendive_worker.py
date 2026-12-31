"""千跃桥接的离线测试。假麦克风送入内存样本，不启动 Codex 或任何设备。"""

import base64
import importlib.util
import io
import queue
import sys
import threading
import unittest
import wave
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from PIL import Image

from workbench import qwendive_worker as qw


def request():
    data = dict(cmd="analyze", id="test", source="replay", question="方块在哪里？", skew_ms=54.2)
    for key, color in (("top", "red"), ("wrist", "blue")):
        output = io.BytesIO()
        Image.new("RGB", (640, 480), color).save(output, format="JPEG")
        data[key] = base64.b64encode(output.getvalue()).decode("ascii")
    return data


class FakeMic:
    active = False

    def __call__(self, callback, **opts):
        self.callback = callback
        return self

    def __enter__(self):
        self.active = True
        return self

    def __exit__(self, *_):
        self.active = False

    def play(self, samples):
        padded = np.pad(samples, (0, 512 * 22 - len(samples) % 512))
        for frame in padded.reshape(-1, 512):
            self.callback(frame[:, None], 512, None, None)


def transcript(text):
    return SimpleNamespace(text=text, is_non_speech_event=False, voiceprint_pass=True, voiceprint_zone="owner")


class WorkerTests(unittest.TestCase):
    def setUp(self):
        self.events = queue.Queue()
        self.mic = FakeMic()
        self.asr = Mock()
        self.asr.voiceprint.profile_path.exists.return_value = False
        self.asr.voiceprint.is_calibrated = False
        self.asr.transcribe_and_verify.return_value = transcript("你好，小云，分析这一帧。")
        self.vad = Mock()
        self.vad.is_speech_frame.return_value = True
        self.infer = Mock(return_value={"answer": "左图红色。", "actions": [{"act": "click"}],
                                        "more": True, "elapsed": 0.4})
        self.audio = Mock(return_value=(self.asr, self.vad, self.mic))
        self.worker = qw.Worker(self.events.put, infer=self.infer, audio_factory=self.audio)
        self.addCleanup(self.worker.close)

    def listen(self, on):
        self.worker.handle({"cmd": "listen", "enabled": on})
        self.assertEqual(self.events.get(timeout=8), {"event": "mic", "enabled": on})
        self.assertEqual(self.mic.active, on)

    def test_wake_and_voiceprint(self):
        result = transcript("夹爪在哪里")
        self.assertIsNone(qw.voice_event(result, False))
        result.text = "千跃，夹爪在哪里？"
        self.assertEqual(qw.voice_event(result, True), {"event": "question", "text": "夹爪在哪里？"})
        result.voiceprint_zone = "uncertain"
        self.assertIsNone(qw.voice_event(result, True))
        result.voiceprint_pass = False
        self.assertIsNone(qw.voice_event(result, False))
        self.assertEqual(qw.voice_event(transcript("停止。"), False), {"event": "cancel"})

    def test_mic_opt_in_and_release(self):
        self.audio.assert_not_called()
        self.worker.handle({"cmd": "listen", "enabled": "true"})
        self.assertEqual(self.events.get(timeout=1)["event"], "error")
        self.audio.assert_not_called()
        self.listen(True)
        self.mic.play(np.full(16000, 2000, np.int16))
        self.assertEqual(self.events.get(timeout=2), {"event": "question", "text": "分析这一帧"})
        self.listen(False)
        self.asr.voiceprint.stash_candidate.assert_not_called()
        self.asr.voiceprint.confirm_owner_utterance.assert_not_called()
        self.infer.assert_not_called()

    def test_single_question_without_wake_releases_stream(self):
        self.asr.transcribe_and_verify.return_value = transcript("有几个红色方块")
        self.worker.handle({"cmd": "listen", "enabled": True, "meter": True, "once": True})
        self.assertEqual(self.events.get(timeout=2), {"event": "mic", "enabled": True})
        self.mic.play(np.full(16000, 2000, np.int16))
        event = self.events.get(timeout=2)
        while event["event"] == "level":
            event = self.events.get(timeout=2)
        self.assertEqual(event, {"event": "question", "text": "有几个红色方块"})
        self.assertEqual(self.events.get(timeout=2), {"event": "mic", "enabled": False})
        self.assertFalse(self.mic.active)
        self.infer.assert_not_called()

    def test_disable_during_model_load_never_opens_stream(self):
        loading = threading.Event()
        stream = Mock()

        def slow_load():
            loading.set()
            self.worker.stop.wait(2)
            return self.asr, self.vad, stream

        self.audio.side_effect = slow_load
        self.worker.handle({"cmd": "listen", "enabled": True})
        self.assertTrue(loading.wait(2))
        self.listen(False)
        stream.assert_not_called()
        self.assertFalse(self.worker.mic.is_alive())
        self.assertTrue(self.events.empty())

    def test_shutdown_releases_mic(self):
        self.listen(True)
        self.worker.close()
        self.assertFalse(self.mic.active)
        self.assertEqual(self.events.get(timeout=1), {"event": "mic", "enabled": False})

    def test_answer_is_text_only_and_has_both_views(self):
        self.worker.handle(request())
        self.assertEqual(self.events.get(timeout=2),
                         {"event": "answer", "id": "test", "answer": "左图红色。", "elapsed": 0.4})
        image, prompt, _ = self.infer.call_args.args
        self.assertFalse(self.infer.call_args.kwargs["allow"])
        self.assertGreater(image.getpixel((10, 10))[0], 240)
        self.assertGreater(image.getpixel((1000, 10))[2], 240)
        for phrase in ("离线回放", "54 毫秒", "方块在哪里？"):
            self.assertIn(phrase, prompt)
        self.audio.assert_not_called()

    def test_bad_input_never_calls_infer(self):
        for field, bad in (("top", "??"), ("wrist", ""), ("source", "desktop"), ("question", "")):
            self.worker.handle({**request(), field: bad})
            event = self.events.get(timeout=2)
            self.assertEqual((event["event"], event["id"]), ("error", "test"))
        self.infer.assert_not_called()

    def test_cancel_blocks_late_result(self):
        started, stopped = threading.Event(), threading.Event()

        def blocking(_image, _prompt, token, *, allow):
            started.set()
            if token.wait(2):
                stopped.set()
            return {"answer": "已过期"}

        self.infer.side_effect = blocking
        self.worker.handle(request())
        self.assertTrue(started.wait(2))
        self.worker.handle({"cmd": "cancel"})
        self.assertTrue(stopped.wait(2))
        self.infer.side_effect = None
        self.worker.handle({**request(), "id": "next"})
        self.assertEqual(self.events.get(timeout=2)["id"], "next")

    @unittest.skipUnless(importlib.util.find_spec("sherpa_onnx") and
                         (qw.ROOT / "check/utterance2.wav").exists() and
                         not (Path.home() / ".qwendive/owner_voiceprint.npy").exists(),
                         "使用千跃虚拟环境和配套语音样本，仅在未登记声纹时运行")
    def test_local_models_recognize_recorded_question_and_cancel(self):
        # 不导入真正的 sounddevice，直接将旧测试 WAV 按 512 个采样点分块送给同一回调。
        with patch.dict(sys.modules, sounddevice=SimpleNamespace(InputStream=self.mic)):
            self.audio.return_value = qw.load_audio()
        self.listen(True)
        for number, expected in ((2, {"event": "question", "text": "分析这一帧"}), (4, {"event": "cancel"})):
            with wave.open(str(qw.ROOT / f"check/utterance{number}.wav")) as wav:
                samples = np.frombuffer(wav.readframes(wav.getnframes()), np.int16)
            self.mic.play(samples)
            self.assertEqual(self.events.get(timeout=8), expected)
        self.listen(False)
        self.infer.assert_not_called()
