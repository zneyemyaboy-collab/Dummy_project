"""Non-blocking lifecycle service for the manually started vision program.

Importing this module never starts the camera.  The service owns only the
vision worker lifecycle; vision-to-robot actuation remains disabled.
"""

import time

from status_logger import ticks_diff, ticks_ms


STOPPED = "STOPPED"
STARTING = "STARTING"
RUNNING = "RUNNING"
STOPPING = "STOPPING"
FAULT = "FAULT"


def _sleep_ms(delay_ms):
    if hasattr(time, "sleep_ms"):
        time.sleep_ms(delay_ms)
    else:
        time.sleep(delay_ms / 1000.0)


class _PrintLogger:
    def info(self, module, message):
        print("[%s][INFO] %s" % (module, message))

    def warn(self, module, message):
        print("[%s][WARN] %s" % (module, message))

    def error(self, module, message):
        print("[%s][ERROR] %s" % (module, message))


def _default_logger():
    try:
        import dummy_controller
        return dummy_controller.get_controller().logger
    except Exception:
        return _PrintLogger()


class VisionService:
    """Start, observe and cooperatively stop one vision worker."""

    def __init__(self, runner=None, status_provider=None, logger=None,
                 clock=None):
        import _thread

        self._thread_module = _thread
        self._lock = _thread.allocate_lock()
        self._runner = runner
        self._active_runner = None
        self._active_session = None
        self._status_provider = status_provider
        self.logger = logger or _default_logger()
        self.clock = clock or ticks_ms

        self.state = STOPPED
        self._thread_running = False
        self._stop_requested_value = False
        self.started_ms = None
        self.stopped_ms = None
        self.last_error = None

    def _snapshot_core(self):
        self._lock.acquire()
        try:
            return {
                "state": self.state,
                "thread_running": self._thread_running,
                "stop_requested": self._stop_requested_value,
                "started_ms": self.started_ms,
                "stopped_ms": self.stopped_ms,
                "last_error": self.last_error,
            }
        finally:
            self._lock.release()

    def _transition(self, new_state):
        self._lock.acquire()
        try:
            old_state = self.state
            if old_state == new_state:
                return
            self.state = new_state
        finally:
            self._lock.release()
        self.logger.info(
            "VISION", "服务状态 %s -> %s" % (old_state, new_state))

    def _prepare_runner(self):
        if self._runner is not None:
            return self._runner
        import vision_main
        self._status_provider = vision_main.get_runtime_status
        # CanMV v1.8 的 Sensor/Display/Media 初始化和第一帧必须在调用
        # start() 的主解释器线程完成；识别循环随后才交给后台线程。
        self._active_session = vision_main.prepare_vision()

        def run(stop_requested, ready_callback):
            return self._active_session.run(
                stop_requested=stop_requested,
                ready_callback=ready_callback,
                raise_errors=True)
        return run

    def _should_stop(self):
        self._lock.acquire()
        try:
            return self._stop_requested_value
        finally:
            self._lock.release()

    def _mark_running(self):
        self._lock.acquire()
        try:
            if self._stop_requested_value:
                return
            self.started_ms = self.clock()
        finally:
            self._lock.release()
        self._transition(RUNNING)

    def _worker(self):
        fault = None
        try:
            self._active_runner(
                self._should_stop, self._mark_running)
        except BaseException as error:
            fault = error
            self._lock.acquire()
            try:
                self.last_error = "%s: %s" % (
                    type(error).__name__, str(error))
            finally:
                self._lock.release()
            self.logger.error(
                "VISION", "后台任务异常：%s" % self.last_error)
            self._transition(FAULT)
        finally:
            self._lock.acquire()
            try:
                self._thread_running = False
                self.stopped_ms = self.clock()
                self._active_runner = None
                self._active_session = None
            finally:
                self._lock.release()
            if fault is None:
                self._transition(STOPPED)

    def start(self, allow_initialize=True):
        """Start vision in the background; never starts it on import/boot."""

        if not isinstance(allow_initialize, bool):
            raise ValueError("allow_initialize 必须是 bool")

        self._lock.acquire()
        try:
            if self._thread_running:
                already = self.state
                initialize_blocked = False
            elif not allow_initialize:
                already = None
                initialize_blocked = True
            else:
                already = None
                initialize_blocked = False
                self._stop_requested_value = False
                self._thread_running = True
                self.last_error = None
                self.started_ms = None
                self.stopped_ms = None
        finally:
            self._lock.release()

        if already is not None:
            self.logger.warn("VISION", "视觉已在运行，状态=%s" % already)
            return False
        if initialize_blocked:
            self.logger.warn(
                "VISION", "非阻塞检查发现视觉未运行，未在后台动作线程初始化相机")
            return False

        self._transition(STARTING)
        self.logger.info(
            "VISION", "正在调用线程初始化摄像头和 Media（不改变夹爪状态）")
        try:
            active_runner = self._prepare_runner()
        except BaseException as error:
            self._lock.acquire()
            try:
                self._thread_running = False
                self.last_error = "%s: %s" % (
                    type(error).__name__, str(error))
                self._active_runner = None
                self._active_session = None
            finally:
                self._lock.release()
            self._transition(FAULT)
            self.logger.error(
                "VISION", "调用线程初始化失败：%s" % self.last_error)
            return False

        self._lock.acquire()
        try:
            self._active_runner = active_runner
        finally:
            self._lock.release()
        try:
            self._thread_module.start_new_thread(self._worker, ())
        except Exception as error:
            self._lock.acquire()
            try:
                self._thread_running = False
                self.last_error = "%s: %s" % (
                    type(error).__name__, str(error))
                session = self._active_session
                self._active_runner = None
                self._active_session = None
            finally:
                self._lock.release()
            if session is not None:
                try:
                    session.close(fault=True)
                except Exception:
                    pass
            self._transition(FAULT)
            self.logger.error("VISION", "无法启动后台任务：%s" % self.last_error)
            return False

        self.logger.info(
            "VISION", "视觉硬件初始化完成，后台识别循环已启动")
        return True

    def stop(self, wait_ms=8000):
        """Request a clean frame-boundary stop and optionally wait for cleanup."""

        if not isinstance(wait_ms, int) or wait_ms < 0 or wait_ms > 30000:
            raise ValueError("wait_ms 必须是 0～30000 的整数")

        self._lock.acquire()
        try:
            running = self._thread_running
            current = self.state
            if running:
                self._stop_requested_value = True
        finally:
            self._lock.release()

        if not running:
            if current == FAULT:
                self.logger.warn(
                    "VISION", "视觉已故障并停止；请先查看 vision status")
            else:
                self.logger.info("VISION", "视觉当前未运行")
            return True

        self._transition(STOPPING)
        self.logger.info("VISION", "已请求停止，等待相机和 PWM 资源清理")
        started = self.clock()
        while wait_ms > 0:
            if not self._snapshot_core()["thread_running"]:
                return True
            if ticks_diff(self.clock(), started) >= wait_ms:
                break
            _sleep_ms(50)

        stopped = not self._snapshot_core()["thread_running"]
        if not stopped:
            self.logger.warn(
                "VISION", "停止仍在进行；后台任务会继续完成资源清理")
        return stopped

    def status(self, log=True):
        snapshot = self._snapshot_core()
        provider = self._status_provider
        if provider is not None:
            try:
                runtime = provider()
                if isinstance(runtime, dict):
                    for key in runtime:
                        if key not in ("state", "actuation_enabled"):
                            snapshot[key] = runtime[key]
            except Exception as error:
                snapshot["status_error"] = "%s: %s" % (
                    type(error).__name__, str(error))
        # This phase is observation-only by construction.
        snapshot["actuation_enabled"] = False
        if log:
            self.logger.info(
                "VISION",
                "状态=%s 线程=%s 帧数=%s 目标=%s 动作=关闭" %
                (snapshot["state"],
                 "运行" if snapshot["thread_running"] else "停止",
                 str(snapshot.get("frames", 0)),
                 str(snapshot.get("target", None))))
            if snapshot.get("last_error"):
                self.logger.error(
                    "VISION", "最近错误=%s" % snapshot["last_error"])
        return snapshot


_service = None


def get_service():
    global _service
    if _service is None:
        _service = VisionService()
    return _service


def start(allow_initialize=True):
    return get_service().start(allow_initialize=allow_initialize)


def stop(wait_ms=8000):
    return get_service().stop(wait_ms)


def status():
    return get_service().status(log=True)
