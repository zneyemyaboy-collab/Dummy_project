# ============================================================
# K230 五色实体方块视觉主程序
#
# config.CALIBRATION_MODE = False：运行实时识别
# config.CALIBRATION_MODE = True ：进入中心 ROI 阈值标定
# ============================================================

import gc
import os
import time

import config
from color_detect import ColorDetector
from color_detect import get_detections


_runtime_status = {
    "state": "STOPPED",
    "frames": 0,
    "fps": 0.0,
    "detections": 0,
    "target": None,
    "last_error": None,
    "actuation_enabled": False,
}


def _copy_value(value):
    if isinstance(value, dict):
        result = {}
        for key in value:
            result[key] = _copy_value(value[key])
        return result
    if isinstance(value, list):
        return [_copy_value(item) for item in value]
    if isinstance(value, tuple):
        return tuple(_copy_value(item) for item in value)
    return value


def get_runtime_status():
    """Return a thread-safe-enough shallow snapshot for vision_service."""
    result = {}
    for key in _runtime_status:
        result[key] = _copy_value(_runtime_status[key])
    return result


def _set_runtime(**values):
    for key in values:
        _runtime_status[key] = values[key]
    # Vision remains observe-only until calibrated grasp is implemented.
    _runtime_status["actuation_enabled"] = False


def _start_dummy_bridge():
    """Reuse the verified USB controller without sending a control command."""
    try:
        import dummy_controller
        from vision_bridge import VisionBridge
        from vision_geometry import VisionGeometry

        dummy_controller.start()
        controller = dummy_controller.get_controller()

        def read_current_joints():
            # 只走 RISK_READ 高层接口；不会解锁或发送运动请求。
            return controller.robot_api().joint_angles(True, 30)

        bridge = VisionBridge(
            controller=controller,
            logger=controller.logger,
            target_color=config.INTEGRATION_TARGET_COLOR,
            image_center=(config.PROC_W // 2, config.PROC_H // 2),
            geometry=VisionGeometry(),
            joint_provider=read_current_joints,
        )
        controller.logger.info(
            "VISION", "视觉桥已就绪 目标颜色=%s 坐标=Eye-in-Hand只读" %
            (config.INTEGRATION_TARGET_COLOR or "ANY"))
        return bridge
    except Exception as error:
        print("[VISION][WARN] Dummy 桥接不可用：%s" % repr(error))
        return None


def _print_debug(detector, detections, fps_value):
    print("[VISION] 帧率=%.1f 原始候选=%d 过滤后=%d 稳定目标=%d" % (
        fps_value,
        detector.raw_candidate_count,
        detector.filtered_candidate_count,
        len(detections),
    ))

    for item in detections:
        print("  颜色=%s#%d 来源=%s 框=(%d,%d,%d,%d) 中心=(%d,%d) "
              "像素=%d 填充率=%.2f LAB=%s 置信度=%.2f" % (
                  item["color"], item["track_id"],
                  item["source"],
                  item["x"], item["y"], item["w"], item["h"],
                  item["cx"], item["cy"], item["area"],
                  item["fill_ratio"], str(item["lab"]),
                  item["confidence"],
              ))


class VisionSession:
    """在调用线程初始化硬件，随后在视觉工作线程运行识别循环。"""

    def __init__(self):
        self.detector = None
        self.gripper_controller = None
        self.bridge = None
        self.prepared = False
        self.closed = False

    def prepare(self):
        """在调用线程完成 Sensor/Display/Media 初始化和曝光预热。"""
        if self.prepared:
            return self
        _set_runtime(state="STARTING", frames=0, fps=0.0,
                     detections=0, target=None, last_error=None)
        try:
            os.exitpoint(os.EXITPOINT_ENABLE)
            self.bridge = _start_dummy_bridge()

            if config.GRIPPER_ENABLED and config.GRIPPER_OPEN_ON_START:
                try:
                    import gripper
                    self.gripper_controller = gripper
                    print("[GRIPPER] 正在初始化 PCA9685...")
                    open_us = gripper.open()
                    print("[GRIPPER] 已张开，脉宽=%dus，保持中" % open_us)
                except Exception as error:
                    print("[GRIPPER] 初始化或张开失败：%s" % error)
                    if config.GRIPPER_REQUIRED:
                        raise
                    self.gripper_controller = None

            print("[VISION] 正在调用线程初始化摄像头...")
            self.detector = ColorDetector()
            print("[VISION] 正在进行自动曝光预热，帧数=%d..." %
                  config.WARMUP_FRAMES)
            self.detector.warmup()
            print("[VISION] 视觉硬件就绪，准备启动后台识别循环")
            self.prepared = True
            return self
        except BaseException as error:
            _set_runtime(
                state="FAULT",
                last_error="%s: %s" %
                (type(error).__name__, str(error)))
            self.close(fault=True)
            raise

    def close(self, fault=False):
        if self.closed:
            return
        self.closed = True
        if self.bridge is not None:
            self.bridge.stopped()
        if self.detector is not None:
            self.detector.deinit()
            self.detector = None
        if self.gripper_controller is not None:
            # 程序运行期间一直保持张开；仅在停止/异常退出时关闭 PWM。
            self.gripper_controller.deinit()
            self.gripper_controller = None
            print("[GRIPPER] PWM 输出已关闭")
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
        if not fault:
            _set_runtime(state="STOPPED", detections=0, target=None)

    def run(self, stop_requested=None, ready_callback=None,
            raise_errors=False):
        """运行识别循环；prepare() 必须已在调用线程成功执行。"""
        fault = None
        frame = 0
        try:
            if not self.prepared:
                raise RuntimeError("视觉硬件尚未在主线程准备")
            _set_runtime(state="RUNNING")
            if ready_callback is not None:
                ready_callback()
            print("[VISION] 视觉就绪：RED红 / BLUE蓝 / SKIN肉色 / YELLOW黄 / GREEN绿")
            fps = time.clock()

            while True:
                if stop_requested is not None and stop_requested():
                    print("[VISION] 收到后台停止请求")
                    break
                os.exitpoint()
                fps.tick()

                img = self.detector.snapshot()
                detections = self.detector.detect(img)
                self.detector.show(
                    self.detector.draw(detections, fps.fps()))
                img = None

                if self.bridge is not None:
                    target = self.bridge.update(detections, fps.fps())
                else:
                    target = None

                frame += 1
                _set_runtime(
                    frames=frame,
                    fps=float(fps.fps()),
                    detections=len(detections),
                    target=_copy_value(target),
                )
                if (config.DEBUG and
                        frame % config.SUMMARY_EVERY == 0):
                    _print_debug(
                        self.detector, detections, fps.fps())

                if frame % config.GC_EVERY == 0:
                    gc.collect()

        except KeyboardInterrupt:
            print("[VISION] 用户停止")
        except BaseException as error:
            fault = error
            _set_runtime(
                state="FAULT",
                last_error="%s: %s" %
                (type(error).__name__, str(error)))
            import sys
            print("[VISION] 致命错误：")
            sys.print_exception(error)
        finally:
            self.close(fault=fault is not None)

        if fault is not None and raise_errors:
            raise fault


def prepare_vision():
    """由 vision_service.start() 在调用线程同步完成。"""
    return VisionSession().prepare()


def vision_main(stop_requested=None, ready_callback=None,
                raise_errors=False):
    session = prepare_vision()
    return session.run(
        stop_requested=stop_requested,
        ready_callback=ready_callback,
        raise_errors=raise_errors)


def main():
    if config.CALIBRATION_MODE:
        print("[VISION] 标定模式：%s" %
              config.CALIBRATION_COLOR)
        from color_threshold_calib import main as calibration_main
        calibration_main()
    else:
        vision_main()


if __name__ == "__main__":
    main()
