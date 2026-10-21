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
from vision_pipeline import ticks_diff, ticks_ms


_runtime_status = {
    "state": "STOPPED",
    "frames": 0,
    "fps": 0.0,
    "detections": 0,
    "target": None,
    "observation_target": None,
    "last_error": None,
    "actuation_enabled": False,
    "stable_state": "SEARCH",
    "diagnostics": {},
    "cube_pose": None,
    "cube_pose_error": None,
    "fast_mode": False,
}
_active_bridge = None
# 视觉伺服无缝衔接（10-21）：识别循环在帧边界暂停，相机与 LCD 保持运行，伺服直接用同一个 sensor 取帧、
# 在 OSD 上画伺服界面；归还后识别循环从下一帧继续。全程不关相机、不关屏幕。
_lend_state = {"session": None, "requested": False, "lent": False}


def lend_camera(timeout_ms=2000):
    """借出正在运行的相机：识别循环暂停后返回 sensor；没有运行中的视觉会话或超时返回 None。"""
    session = _lend_state["session"]
    if session is None or session.closed or session.detector is None:
        return None
    _lend_state["requested"] = True
    started = ticks_ms()
    while not _lend_state["lent"]:
        if session.closed or ticks_diff(ticks_ms(), started) > timeout_ms:
            _lend_state["requested"] = False
            return None
        time.sleep_ms(5)
    return session.detector.sensor


def return_camera():
    """归还相机：识别循环从下一帧继续（检测、6D、普通 OSD、视觉桥照常）。"""
    _lend_state["requested"] = False
    return True


def camera_lent():
    return bool(_lend_state["lent"])


def set_target_color(color):
    """运行时仅选择视觉目标颜色；ANY用None，不重新初始化相机。"""
    from vision_bridge import normalize_target_color
    color = normalize_target_color(color)
    config.INTEGRATION_TARGET_COLOR = color
    # 切换目标（抓取流程每次都会调用）一律退出单目标快速模式，保证抓取时其他物块参与避障
    config.VISION_FAST_MODE = False
    if _active_bridge is not None:
        _active_bridge.set_target_color(color)
    _set_runtime(target=None, observation_target=None, fast_mode=False)
    return color


def set_fast_mode(enabled):
    """单目标快速模式（只供视觉伺服测试）：只检测目标颜色、跳过 6D、缩短读关节等待。

    须先 set_target_color 指定目标；任何 set_target_color 都会自动关闭本模式。"""
    if not isinstance(enabled, bool):
        raise ValueError("enabled 必须是 bool")
    if enabled and config.INTEGRATION_TARGET_COLOR is None:
        raise ValueError("快速模式须先 set_target_color 指定目标颜色")
    config.VISION_FAST_MODE = enabled
    _set_runtime(fast_mode=enabled)
    return config.VISION_FAST_MODE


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
    snapshot = _runtime_status  # 绑定一次，防止循环中跨帧读取新旧字段。
    result = {}
    for key in snapshot:
        result[key] = _copy_value(snapshot[key])
    now = ticks_ms()
    cube_pose = result.get("cube_pose")
    if cube_pose is not None:
        from vision_pipeline import ticks_diff
        if (result["state"] != "RUNNING" or
                ticks_diff(now, cube_pose["ticks_ms"]) > 300):
            cube_pose["valid"] = False
            cube_pose["state"] = "STALE"
            cube_pose["T_camera_cube"] = None
    observation = result.get("observation_target")
    if observation is not None:
        from vision_pipeline import ticks_diff
        age = max(0, ticks_diff(now, observation["last_observed_timestamp_ms"]))
        observation["observation_age_ms"] = age
        if age > config.TRACK_STALE_MAX_MS:
            result["observation_target"] = None
        else:
            # 此字段仅用于连续视觉展示；规划仍须读取严格 target 接口。
            observation.update(planning_ready=False, grasp_ready=False, geometry=None,
                               base_coordinates_mm=None, actuation_enabled=False)
    target = result.get("target")
    if target is not None:
        stamp = target.get("last_observed_timestamp_ms")
        if stamp is not None:
            from vision_pipeline import ticks_diff
            age = max(0, ticks_diff(now, stamp))
            target["observation_age_ms"] = age
            if age > config.TRACK_STALE_MAX_MS:
                result["target"] = None
        geometry = target.get("geometry")
        if geometry is not None:
            from vision_pipeline import ticks_diff
            joint_age = max(0, ticks_diff(now, geometry["joint_timestamp_ms"]))
            geometry["joint_age_ms"] = joint_age
            if joint_age > config.VISION_MAX_GEOMETRY_JOINT_AGE_MS:
                target["planning_ready"] = False
                geometry["pose_quality_valid"] = False
    result["target_fresh"] = result.get("target") is not None and result["state"] == "RUNNING"
    result["observation_fresh"] = result.get("observation_target") is not None and result["state"] == "RUNNING"
    return result


def _set_runtime(**values):
    global _runtime_status
    snapshot = dict(_runtime_status)
    snapshot.update(values)
    # Vision remains observe-only until calibrated grasp is implemented.
    snapshot["actuation_enabled"] = False
    _runtime_status = snapshot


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
            wait = (config.VISION_FAST_JOINT_WAIT_MS if config.VISION_FAST_MODE
                    else config.VISION_JOINT_WAIT_MS)
            return controller.robot_api().joint_angles(True, wait)

        bridge = VisionBridge(
            controller=controller,
            logger=controller.logger,
            target_color=config.INTEGRATION_TARGET_COLOR,
            image_center=(config.PROC_W // 2, config.PROC_H // 2),
            geometry=VisionGeometry(
                surface_height_mm=config.VISION_OBJECT_SURFACE_HEIGHT_MM),
            joint_provider=read_current_joints,
            geometry_interval_ms=config.VISION_JOINT_SAMPLE_INTERVAL_MS,
            max_joint_age_ms=config.VISION_MAX_GEOMETRY_JOINT_AGE_MS,
            arm_static_tolerance_deg=config.VISION_ARM_STATIC_TOLERANCE_DEG,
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
    print("  状态/过滤/耗时=%s" % str(detector.diagnostics()))

    for item in detections:
        print("  颜色=%s#%d 来源=%s 框=(%d,%d,%d,%d) 中心=(%d,%d) "
              "像素=%d 填充率=%.2f LAB=%s 置信度=%.2f 状态=%s 中心估计=%s" % (
                  item["color"], item["track_id"],
                  item["source"],
                  item["x"], item["y"], item["w"], item["h"],
                  item["cx"], item["cy"], item["area"],
                  item["fill_ratio"], str(item["lab"]),
                  item["confidence"],
                  item.get("stable_state"), item.get("center_is_estimated", False),
              ))


class VisionSession:
    """在调用线程初始化硬件，随后在视觉工作线程运行识别循环。"""

    def __init__(self):
        self.detector = None
        self.cube_pose_runtime = None
        self.cube_pose_error = None
        self.gripper_controller = None
        self.bridge = None
        self.prepared = False
        self.closed = False
        self._last_heap_free_bytes = None

    def prepare(self):
        """在调用线程完成 Sensor/Display/Media 初始化和曝光预热。"""
        global _active_bridge
        if self.prepared:
            return self
        _set_runtime(state="STARTING", frames=0, fps=0.0,
                     detections=0, target=None, observation_target=None,
                     cube_pose=None, cube_pose_error=None, last_error=None)
        try:
            os.exitpoint(os.EXITPOINT_ENABLE)
            self.bridge = _start_dummy_bridge()
            _active_bridge = self.bridge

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
            if config.CUBE_POSE_ENABLED:
                try:
                    from cube_pose_runtime import CubePoseRuntime
                    self.cube_pose_runtime = CubePoseRuntime()
                    print("[VISION] 6D 位姿已接入同帧只读检测")
                except Exception as error:
                    self.cube_pose_error = "%s: %s" % (
                        type(error).__name__, str(error))
                    _set_runtime(cube_pose_error=self.cube_pose_error)
                    print("[VISION][WARN] 6D 位姿不可用：%s" %
                          self.cube_pose_error)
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
        global _active_bridge
        if self.closed:
            return
        self.closed = True
        if _lend_state["session"] is self:
            _lend_state.update(session=None, requested=False, lent=False)
        if self.bridge is not None:
            self.bridge.stopped()
            if _active_bridge is self.bridge:
                _active_bridge = None
        if self.detector is not None:
            self.detector.deinit()
            self.detector = None
        if self.cube_pose_runtime is not None:
            self.cube_pose_runtime.stop()
            self.cube_pose_runtime = None
        if self.gripper_controller is not None:
            # 程序运行期间一直保持张开；仅在停止/异常退出时关闭 PWM。
            self.gripper_controller.deinit()
            self.gripper_controller = None
            print("[GRIPPER] PWM 输出已关闭")
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
        if not fault:
            _set_runtime(state="STOPPED", detections=0, target=None,
                         observation_target=None, stable_state="SEARCH",
                         diagnostics={}, cube_pose=None)
        else:
            _set_runtime(detections=0, target=None, observation_target=None,
                         cube_pose=None)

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
            _lend_state.update(session=self, requested=False, lent=False)

            while True:
                if stop_requested is not None and stop_requested():
                    print("[VISION] 收到后台停止请求")
                    break
                os.exitpoint()
                if _lend_state["requested"]:
                    # 相机借给视觉伺服：本线程不取帧、不画 OSD，只等归还（停止请求照样响应）
                    _lend_state["lent"] = True
                    time.sleep_ms(10)
                    continue
                _lend_state["lent"] = False
                fps.tick()

                img = self.detector.snapshot()
                frame_timestamp_ms = ticks_ms()
                cube_pose = None
                fast = config.VISION_FAST_MODE
                if self.cube_pose_runtime is not None and not fast:
                    try:
                        self.cube_pose_runtime.process(
                            img, frame + 1, frame_timestamp_ms)
                        cube_pose = self.cube_pose_runtime.snapshot()
                    except Exception as error:
                        self.cube_pose_error = "%s: %s" % (
                            type(error).__name__, str(error))
                        self.cube_pose_runtime.stop()
                        self.cube_pose_runtime = None
                        print("[VISION][WARN] 6D 位姿处理关闭：%s" %
                              self.cube_pose_error)
                detections = self.detector.detect(img, frame_timestamp_ms)
                diagnostics = self.detector.diagnostics()
                osd = self.detector.draw(detections, fps.fps())
                if self.cube_pose_runtime is not None and osd is not None and not fast:
                    try:
                        self.cube_pose_runtime.draw(self.detector, fps.fps())
                    except Exception as error:
                        self.cube_pose_error = "OSD %s: %s" % (
                            type(error).__name__, str(error))
                        self.cube_pose_runtime.stop()
                        self.cube_pose_runtime = None
                        cube_pose = None
                        print("[VISION][WARN] 6D 叠画关闭：%s" %
                              self.cube_pose_error)
                self.detector.show(osd)
                img = None

                if self.bridge is not None:
                    target = self.bridge.update(detections, fps.fps(), diagnostics)
                else:
                    target = None

                frame += 1
                if frame % config.GC_EVERY == 0:
                    gc.collect()
                    mem_free = getattr(gc, "mem_free", None)
                    if mem_free is not None:
                        self._last_heap_free_bytes = mem_free()
                diagnostics["heap_free_bytes"] = self._last_heap_free_bytes
                _set_runtime(
                    frames=frame,
                    fps=float(fps.fps()),
                    detections=len(detections),
                    target=_copy_value(target),
                    observation_target=(_copy_value(self.bridge.latest_observation_target)
                                        if self.bridge is not None else None),
                    stable_state=diagnostics["stable_state"],
                    diagnostics=diagnostics,
                    cube_pose=cube_pose,
                    cube_pose_error=self.cube_pose_error,
                )
                if (config.DEBUG and
                        frame % config.SUMMARY_EVERY == 0):
                    _print_debug(
                        self.detector, detections, fps.fps())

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
