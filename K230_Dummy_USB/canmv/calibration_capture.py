"""K230 相机标定帧采集器；导入模块不会启动任何硬件。

该模块只使用与正式视觉相同的 400x240 相机通道。它不导入 Dummy 控制器，
不初始化 PCA9685，也不发送任何机械臂或夹爪命令。
"""

import gc
import os
import time

try:
    import ujson as json
except ImportError:
    import json


DEFAULT_CAPTURE_DIR = "/sdcard/calibration_frames"
STOPPED = "STOPPED"
STARTING = "STARTING"
READY = "READY"
FAULT = "FAULT"


def _ticks_ms():
    if hasattr(time, "ticks_ms"):
        return time.ticks_ms()
    return int(time.time() * 1000)


def _safe_label(label):
    if label is None or label == "":
        return "frame"
    if not isinstance(label, str) or len(label) > 24:
        raise ValueError("label 必须是最多 24 字符的字符串")
    # CanMV/MicroPython 的精简 str 类型没有 isalnum()。采集标签本来就只需
    # ASCII 文件名，因此用字符范围判断，同时保持 CPython 离线测试兼容。
    for char in label:
        is_ascii_alnum = (
            "0" <= char <= "9" or
            "A" <= char <= "Z" or
            "a" <= char <= "z"
        )
        if not (is_ascii_alnum or char in "_-"):
            raise ValueError("label 只能包含字母、数字、下划线和连字符")
    return label


def _ensure_directory(path):
    try:
        os.stat(path)
    except OSError:
        os.mkdir(path)


class CalibrationCaptureSession:
    """显式启动、逐帧保存并显式释放的标定相机会话。"""

    def __init__(self, capture_dir=DEFAULT_CAPTURE_DIR,
                 detector_factory=None, config_module=None):
        self.capture_dir = capture_dir
        self.detector_factory = detector_factory
        self.config = config_module
        self.detector = None
        self.state = STOPPED
        self.last_error = None
        self.captures = 0
        self.started_ms = None

    def _load_dependencies(self):
        if self.config is None:
            import config
            self.config = config
        if self.detector_factory is None:
            from color_detect import ColorDetector
            self.detector_factory = ColorDetector

    def _metadata(self):
        return {
            "schema_version": 1,
            "width": int(self.config.PROC_W),
            "height": int(self.config.PROC_H),
            "rotate_180": bool(self.config.ROTATE_180),
            "channel": 2,
            "pixel_format": "RGB565",
            "auto_exposure": bool(self.config.AUTO_EXPOSURE),
            "capture_uptime_ms": _ticks_ms(),
        }

    def start(self, warmup_frames=None):
        if self.state == READY:
            print("[CALIB][WARN] 标定相机已经启动")
            return False
        self.state = STARTING
        self.last_error = None
        try:
            self._load_dependencies()
            if warmup_frames is None:
                warmup_frames = int(self.config.WARMUP_FRAMES)
            if (not isinstance(warmup_frames, int) or
                    warmup_frames < 0 or warmup_frames > 300):
                raise ValueError("warmup_frames 必须是 0～300 的整数")
            if (int(self.config.PROC_W) != 400 or
                    int(self.config.PROC_H) != 240 or
                    not bool(self.config.ROTATE_180)):
                raise RuntimeError(
                    "当前标定基线要求 400x240 且 ROTATE_180=True")

            # 标定不需要 LCD/OSD。临时关闭显示只影响构造过程，识别通道的
            # 分辨率、RGB565 格式、翻转和曝光配置仍与正式视觉一致。
            previous_lcd = bool(self.config.LCD_ENABLED)
            self.config.LCD_ENABLED = False
            try:
                self.detector = self.detector_factory()
            finally:
                self.config.LCD_ENABLED = previous_lcd
            self.detector.warmup(warmup_frames)
            _ensure_directory(self.capture_dir)
            self.started_ms = _ticks_ms()
            self.state = READY
            print("[CALIB][OK] 标定相机就绪 400x240 旋转180度 夹爪/机械臂未启用")
            return True
        except BaseException as error:
            self.last_error = "%s: %s" % (type(error).__name__, str(error))
            self.state = FAULT
            self.stop(keep_fault=True)
            print("[CALIB][ERROR] 启动失败：%s" % self.last_error)
            return False

    def _next_path(self, label):
        label = _safe_label(label)
        existing = set(os.listdir(self.capture_dir))
        for index in range(1, 10000):
            name = "%s_%04d.jpg" % (label, index)
            if name not in existing:
                return self.capture_dir + "/" + name
        raise RuntimeError("标定帧编号已用尽")

    def capture(self, label=None, quality=95):
        if self.state != READY or self.detector is None:
            raise RuntimeError("标定相机未就绪，请先调用 start()")
        if (not isinstance(quality, int) or
                quality < 70 or quality > 100):
            raise ValueError("quality 必须是 70～100 的整数")
        path = self._next_path(label)
        image_frame = self.detector.snapshot()
        try:
            try:
                image_frame.save(path, quality=quality)
            except TypeError:
                image_frame.save(path)
        finally:
            image_frame = None
        metadata_path = path.rsplit(".", 1)[0] + ".json"
        with open(metadata_path, "w") as stream:
            stream.write(json.dumps(self._metadata()))
        self.captures += 1
        gc.collect()
        print("[CALIB][OK] 已保存标定帧：%s" % path)
        return path

    def status(self):
        result = {
            "state": self.state,
            "captures": self.captures,
            "capture_dir": self.capture_dir,
            "started_ms": self.started_ms,
            "last_error": self.last_error,
            "robot_actuation_enabled": False,
            "gripper_enabled": False,
        }
        print("[CALIB][INFO] 状态=%s 已采集=%d 目录=%s 动作=关闭" %
              (self.state, self.captures, self.capture_dir))
        if self.last_error:
            print("[CALIB][ERROR] 最近错误=%s" % self.last_error)
        return result

    def stop(self, keep_fault=False):
        if self.detector is not None:
            try:
                self.detector.deinit()
            except Exception:
                pass
            self.detector = None
        if not keep_fault:
            self.state = STOPPED
        gc.collect()
        print("[CALIB][INFO] 标定相机已停止，资源已释放")
        return True


_session = None


def get_session():
    global _session
    if _session is None:
        _session = CalibrationCaptureSession()
    return _session


def start(warmup_frames=None):
    return get_session().start(warmup_frames)


def capture(label=None, quality=95):
    return get_session().capture(label, quality)


def status():
    return get_session().status()


def stop():
    return get_session().stop()

