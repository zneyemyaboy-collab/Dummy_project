"""K230 上运行的 Dummy 离线动作顺序测试。

该文件由上电启动器或 CanMV REPL 显式调用。蓝灯阶段先在调用线程完成相机准备，
随后视觉识别循环与机械臂动作并行；红灯阶段只做非阻塞运行状态确认，最终绿灯
请求停止。流程经过 DummyController 的 READY 检查、运动口令和自动 disarm 安全门。
"""

import time

import dummy_controller as dc


MOTION_TOKEN = "I_UNDERSTAND_MOTION"
READY = "READY"
# 优化前完整协议校验实测约需 5 分 10 秒。当前先保留 10 分钟保守窗口，
# 等待优化版完成真机计时后再缩短，避免校验期间脱机线程提前退出。
READY_TIMEOUT_MS = 600000
READY_POLL_MS = 200
READY_LOG_INTERVAL_MS = 30000
MOVE_J_TARGET_DEG = (-170.0, -4.0, 38.0, -165.0, 58.0, 0.0)
MOVE_J_RETURN_TARGET_DEG = (0.0, -73.0, 180.0, 0.0, 0.0, 0.0)
JOINT_SPEED_DEG_S = 10.0
SECOND_STAGE_SPEED_DEG_S = 60.0
RGB_START_MODE = 5
RGB_END_MODE = 4
RGB_SECOND_STAGE_MODE = 3
VISION_STOP_WAIT_MS = 0
# MoveJ 返回的是“命令已接收”，而不是“机械臂已到位”。给真实机械臂
# 预留独立的物理运动时间，避免过早发送 resting 或切换结束灯效。
# 15 秒是用户要求的最低预留时间；当前目标最大单关节位移为 165°，
# 在 10°/s 下理论上约需 16.5 秒，因此实际采用 20 秒更稳妥。
MOVE_TIME_RESERVE_MS = 20000
SECOND_STAGE_ACTION_TIME_MS = 5000


def _sleep_ms(delay_ms):
    if hasattr(time, "sleep_ms"):
        time.sleep_ms(delay_ms)
    else:
        time.sleep(delay_ms / 1000.0)


def _ticks_ms():
    if hasattr(time, "ticks_ms"):
        return time.ticks_ms()
    return int(time.time() * 1000.0)


def _elapsed_ms(start_ms):
    if hasattr(time, "ticks_diff"):
        return time.ticks_diff(_ticks_ms(), start_ms)
    return _ticks_ms() - start_ms


def _wait_ready(timeout_ms=READY_TIMEOUT_MS):
    """启动监测线程并等待协议校验进入 READY。"""

    if not dc.start():
        raise RuntimeError("Dummy 控制器后台线程无法启动")
    started_ms = _ticks_ms()
    next_log_ms = READY_LOG_INTERVAL_MS
    controller = dc.get_controller()
    while controller.state != READY:
        elapsed_ms = _elapsed_ms(started_ms)
        if elapsed_ms >= timeout_ms:
            # CanMV MicroPython 不提供 CPython 的 TimeoutError，使用
            # RuntimeError 保证超时原因能够正确写入 .failed 标记。
            raise RuntimeError(
                "等待 Dummy READY 超时，当前状态=%s" % controller.state)
        if elapsed_ms >= next_log_ms:
            print("[OFFLINE-TEST] 等待 Dummy READY，当前状态=%s，已等待=%ds" %
                  (controller.state, elapsed_ms // 1000))
            next_log_ms += READY_LOG_INTERVAL_MS
        _sleep_ms(READY_POLL_MS)


def _vision_start(stage):
    """在主调用线程准备相机，再把识别循环交给后台线程。"""

    try:
        import vision_service
        started = vision_service.start()
        print("[OFFLINE-TEST] %s视觉%s" %
              (stage, "已启动" if started else "已在运行"))
        snapshot = vision_service.get_service().status(log=False)
        return bool(snapshot.get("thread_running"))
    except Exception as error:
        print("[OFFLINE-TEST][WARN] %s视觉启动失败，动作流程继续：%s" %
              (stage, str(error)))
        return False


def _vision_confirm_running_nonblocking(stage):
    """红灯阶段只确认/复用现有视觉线程，绝不在动作线程初始化相机。"""

    try:
        import vision_service
        vision_service.start(allow_initialize=False)
        snapshot = vision_service.get_service().status(log=False)
        running = bool(snapshot.get("thread_running"))
        print("[OFFLINE-TEST] %s视觉%s" %
              (stage, "保持运行" if running else "未运行，动作流程继续"))
        return running
    except Exception as error:
        print("[OFFLINE-TEST][WARN] %s视觉状态确认失败，动作流程继续：%s" %
              (stage, str(error)))
        return False


def _vision_stop_nonblocking(stage):
    """只发送停止请求，不等待相机资源清理。"""

    try:
        import vision_service
        vision_service.stop(VISION_STOP_WAIT_MS)
        print("[OFFLINE-TEST] %s视觉停止请求已提交" % stage)
        return True
    except Exception as error:
        print("[OFFLINE-TEST][WARN] %s视觉停止失败，动作流程继续：%s" %
              (stage, str(error)))
        return False


def prepare_blue_stage():
    """由 boot/REPL 主调用线程执行，避免相机在后台线程首帧死锁。"""

    _wait_ready()
    dc.rgb_enable(True)
    dc.rgb_mode(RGB_START_MODE)
    return _vision_start("蓝灯阶段")


def run(blue_stage_prepared=False, vision_active=False):
    """执行一次 RGB + MoveJ + Resting 离线测试。"""

    motion_armed = False
    try:
        if not blue_stage_prepared:
            # 手动从 REPL 调用时，当前线程就是相机所需的主调用线程。
            vision_active = prepare_blue_stage()

        dc.arm_motion(MOTION_TOKEN, 300)
        motion_armed = True
        dc.set_joint_speed(JOINT_SPEED_DEG_S)
        # MoveJ 需要电机处于 enable 状态；该调用不改变目标角度。
        dc.robot_enable(True)

        accepted = dc.move_j(*MOVE_J_TARGET_DEG)
        if accepted is False:
            raise RuntimeError("Dummy 拒绝 MoveJ 目标")
        print("[OFFLINE-TEST] MoveJ 已接受，预留 20 秒到位时间")

        # Dummy 的 MoveJ ACK 仅确认请求已被接受，不能代表物理运动已经完成。
        # 至少预留 15 秒；按当前目标和 10°/s 的最慢关节计算，使用 20 秒。
        _sleep_ms(MOVE_TIME_RESERVE_MS)

        # 公共控制器的 resting() 通过全局J2/J3调度器执行，并保持同步返回。
        rested = dc.resting()
        if rested is False:
            raise RuntimeError("Dummy 拒绝 Resting 请求")

        # 第一次回到 resting 后亮绿灯 5 秒，再进入红灯高速动作阶段。
        dc.rgb_mode(RGB_END_MODE)
        _sleep_ms(SECOND_STAGE_ACTION_TIME_MS)
        dc.rgb_mode(RGB_SECOND_STAGE_MODE)
        vision_active = _vision_confirm_running_nonblocking("红灯阶段")

        dc.set_joint_speed(SECOND_STAGE_SPEED_DEG_S)
        accepted = dc.move_j(*MOVE_J_TARGET_DEG)
        if accepted is False:
            raise RuntimeError("Dummy 拒绝第二阶段 MoveJ 目标")
        print("[OFFLINE-TEST] 第二阶段 MoveJ 已接受，速度=60，等待 5 秒")
        _sleep_ms(SECOND_STAGE_ACTION_TIME_MS)

        # 再次显式设置 speed=60，移动到用户指定的最终关节位姿。
        dc.set_joint_speed(SECOND_STAGE_SPEED_DEG_S)
        accepted = dc.move_j(*MOVE_J_RETURN_TARGET_DEG)
        if accepted is False:
            raise RuntimeError("Dummy 拒绝第二阶段返回 MoveJ 目标")
        print("[OFFLINE-TEST] 返回 MoveJ 已接受，速度=60，等待 5 秒")
        _sleep_ms(SECOND_STAGE_ACTION_TIME_MS)

        # 全部动作结束后切回绿色并持续保持。
        dc.rgb_mode(RGB_END_MODE)
        if vision_active:
            _vision_stop_nonblocking("最终绿灯阶段")
            vision_active = False
        return True
    finally:
        if vision_active:
            _vision_stop_nonblocking("流程收尾")
        # 无论 MoveJ/Resting 成功与否，都撤销临时运动授权。
        if motion_armed:
            try:
                dc.disarm()
            except Exception as error:
                print("[OFFLINE-TEST][WARN] 自动锁定失败：%s" % error)


if __name__ == "__main__":
    run()
