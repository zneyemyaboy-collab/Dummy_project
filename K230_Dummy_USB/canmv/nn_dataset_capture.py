"""NPU 检测模型训练数据采集（K230 板端）；导入模块不会启动任何硬件。

只用相机：不导入 Dummy 控制器，不初始化 PCA9685，不发送任何机械臂、夹爪、RGB
或授权命令。机械臂走位与关节角记录由电脑端 ``tools/nn/collect_dataset.py`` 负责。

通道安排与将来的 NPU 推理一致（2026-10-16 第 0 步实测三路同开 30 FPS）：
* chn0：YUV 原始画面送 LCD，供现场摆放时观察（可关闭）；
* chn1：RGB888 400x240 —— 训练图像。推理时同一通道改为 RGBP888，像素相同、
  只是排布不同；尺寸与 chn2 相同，抓取用的内参/手眼标定可直接用于自动标注；
* chn2：RGB565 400x240 —— 现有颜色识别所用通道；``reference=True`` 时同帧另存
  一张，用来核对 chn1 与 chn2 的几何是否一致。

图像存到 ``/sdcard/nn_dataset/<session>/``，用 SD 读卡器拷回电脑（串口约 0.8 KB/s，
不适合传整批图像）。
"""

import gc
import os
import time


DATASET_ROOT = "/sdcard/nn_dataset"
WIDTH = 400
HEIGHT = 240
STOPPED = "STOPPED"
READY = "READY"
FAULT = "FAULT"


def _ticks_ms():
    if hasattr(time, "ticks_ms"):
        return time.ticks_ms()
    return int(time.time() * 1000)


def _ticks_diff(a, b):
    if hasattr(time, "ticks_diff"):
        return time.ticks_diff(a, b)
    return a - b


def _sleep_ms(ms):
    if hasattr(time, "sleep_ms"):
        time.sleep_ms(ms)
    else:
        time.sleep(ms / 1000.0)


def safe_name(name, limit=40):
    """会话/帧名只允许 ASCII 字母数字、下划线和连字符（CanMV 的 str 没有 isalnum）。"""
    if not isinstance(name, str) or not 0 < len(name) <= limit:
        raise ValueError("名称必须是 1～%d 字符的字符串" % limit)
    for char in name:
        if not ("0" <= char <= "9" or "A" <= char <= "Z" or "a" <= char <= "z" or
                char in "_-"):
            raise ValueError("名称只能包含字母、数字、下划线和连字符：%r" % name)
    return name


def _write_jpeg(frame, path, quality):
    """先在内存里压成 JPEG 再写文件。

    2026-10-16 实测：本固件 ``Image.save`` 不支持 RGB888（"current format not support save
    function"），但 ``compress`` 可把 RGB888 直接压成 JPEG（400x240 约 58 KB、32 ms），保留
    完整色深；用 memoryview 写文件，不像 JPEG 图的 ``save`` 那样往 REPL 打印额外一行。
    """
    jpeg = frame.compress(quality=int(quality))
    with open(path, "wb") as stream:
        written = stream.write(memoryview(jpeg))
    size = jpeg.size()
    jpeg = None
    if written != size:
        raise OSError("JPEG 写入不完整：%s %d/%d" % (path, written, size))
    return size


def _ensure_directory(path):
    try:
        os.stat(path)
    except OSError:
        os.mkdir(path)


class DatasetCaptureSession:
    def __init__(self, root=DATASET_ROOT, config_module=None):
        self.root = root
        self.config = config_module
        self.sensor = None
        self._display = False
        self._media = False
        self.state = STOPPED
        self.session = None
        self.last_error = None
        self.captures = 0

    def start(self, session, lcd=True, warmup_frames=30):
        if self.state == READY:
            return False
        session = safe_name(session)
        try:
            if self.config is None:
                import config
                self.config = config
            from media.sensor import Sensor, CAM_CHN_ID_1, CAM_CHN_ID_2
            from media.display import Display
            from media.media import MediaManager
            self._channels = (CAM_CHN_ID_1, CAM_CHN_ID_2)
            self._Display, self._MediaManager = Display, MediaManager
            sensor = self.sensor = Sensor()
            sensor.reset()
            if self.config.ROTATE_180:
                sensor.set_hmirror(True)
                sensor.set_vflip(True)
            if lcd and self.config.LCD_ENABLED:
                sensor.set_framesize(width=self.config.LCD_W, height=self.config.LCD_H)
                sensor.set_pixformat(Sensor.YUV420SP)
                Display.bind_layer(**sensor.bind_info(), layer=Display.LAYER_VIDEO1)
                self._display = True
                Display.init(Display.ST7701, width=self.config.LCD_W,
                             height=self.config.LCD_H, to_ide=True, osd_num=4)
            sensor.set_framesize(width=WIDTH, height=HEIGHT, chn=CAM_CHN_ID_1)
            sensor.set_pixformat(Sensor.RGB888, chn=CAM_CHN_ID_1)
            sensor.set_framesize(width=WIDTH, height=HEIGHT, chn=CAM_CHN_ID_2)
            sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_2)
            self._media = True
            MediaManager.init()
            sensor.run()
            sensor.auto_exposure(self.config.AUTO_EXPOSURE)
            for _ in range(int(warmup_frames)):
                sensor.snapshot(chn=CAM_CHN_ID_1, timeout=1500)
                sensor.snapshot(chn=CAM_CHN_ID_2, timeout=1500)
            _ensure_directory(self.root)
            _ensure_directory(self.root + "/" + session)
            self.session = session
            self.state = READY
            self.last_error = None
            return True
        except BaseException as error:
            self.last_error = "%s: %s" % (type(error).__name__, error)
            self.stop(keep_fault=True)
            self.state = FAULT
            return False

    def capture(self, name, count=2, interval_ms=250, quality=95, reference=False):
        """连续保存 count 帧（每帧都是新帧）；返回 [{"path", "ticks_ms", ...}]。"""
        if self.state != READY:
            raise RuntimeError("采集相机未就绪：%s" % self.state)
        name = safe_name(name, 60)
        count = int(count)
        if not 1 <= count <= 10:
            raise ValueError("count 必须是 1～10")
        if not 70 <= int(quality) <= 100:
            raise ValueError("quality 必须是 70～100")
        chn1, chn2 = self._channels
        folder = self.root + "/" + self.session
        existing = set(os.listdir(folder))
        results = []
        for index in range(count):
            if index:
                _sleep_ms(int(interval_ms))
            stem = "%s_%02d" % (name, index)
            if stem + ".jpg" in existing:
                raise RuntimeError("文件已存在，拒绝覆盖：%s/%s.jpg" % (folder, stem))
            image = self.sensor.snapshot(chn=chn1, timeout=1500)
            ticks = _ticks_ms()
            if image is None:
                raise RuntimeError("chn1 取帧超时")
            path = folder + "/" + stem + ".jpg"
            item = {"path": path, "ticks_ms": ticks, "bytes": _write_jpeg(image, path, quality)}
            image = None
            if reference:
                ref = self.sensor.snapshot(chn=chn2, timeout=1500)
                item["reference_lag_ms"] = _ticks_diff(_ticks_ms(), ticks)
                ref_path = folder + "/" + stem + "_chn2.jpg"
                _write_jpeg(ref, ref_path, quality)
                item["reference"] = ref_path
                ref = None
            results.append(item)
            self.captures += 1
            gc.collect()
        return results

    def status(self):
        free_mb = None
        try:
            stat = os.statvfs("/sdcard")
            free_mb = stat[0] * stat[3] // 1048576
        except Exception:
            pass
        return {"state": self.state, "session": self.session, "captures": self.captures,
                "last_error": self.last_error, "sdcard_free_mb": free_mb,
                "robot_actuation_enabled": False}

    def stop(self, keep_fault=False):
        if self.sensor is not None:
            try:
                self.sensor.stop()
            except Exception:
                pass
            self.sensor = None
        if self._display:
            try:
                self._Display.deinit()
            except Exception:
                pass
            self._display = False
        if self._media:
            try:
                self._MediaManager.deinit()
            except Exception:
                pass
            self._media = False
        if not keep_fault:
            self.state = STOPPED
        gc.collect()
        return True


_session = None


def get_session():
    global _session
    if _session is None:
        _session = DatasetCaptureSession()
    return _session


def start(session, lcd=True, warmup_frames=30):
    return get_session().start(session, lcd, warmup_frames)


def capture(name, count=2, interval_ms=250, quality=95, reference=False):
    return get_session().capture(name, count, interval_ms, quality, reference)


def status():
    return get_session().status()


def stop():
    return get_session().stop()
