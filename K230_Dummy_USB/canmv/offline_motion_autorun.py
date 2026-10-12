"""受持久启用文件控制的 K230 脱机动作启动器。

普通上电不会动作。只有用户预先在 /sdcard 放置
``offline_motion_test.enable`` 后，每次上电才会后台执行一次
``offline_motion_test.run()``。启用文件不会被消费，因此可在不接电脑的情况下
连续重启并重复执行；删除该文件即可停止后续自动动作。
"""

import os


ENABLE_FILE = "/sdcard/offline_motion_test.enable"
RUNNING_FILE = "/sdcard/offline_motion_test.running"
DONE_FILE = "/sdcard/offline_motion_test.done"
FAILED_FILE = "/sdcard/offline_motion_test.failed"


def _exists(path):
    try:
        os.stat(path)
        return True
    except OSError:
        return False


def _write_marker(path, text):
    handle = open(path, "w")
    try:
        handle.write(text)
    finally:
        handle.close()


def _prepare_run():
    """保留启用文件，仅为本次上电建立运行标记。"""

    if not _exists(ENABLE_FILE):
        return False
    # 每次上电只保留本次运行的最终结果，避免旧的 done/failed 标记并存，
    # 让脱机诊断无法区分当前启动是否成功。
    for path in (DONE_FILE, FAILED_FILE):
        try:
            os.remove(path)
        except OSError:
            pass
    # 上一次运行可能在断电时来不及清理 running 标记；每次 boot 都是
    # 新的 Python 进程，此处可安全清除陈旧标记，避免永久阻塞后续上电。
    try:
        os.remove(RUNNING_FILE)
    except OSError:
        pass
    _write_marker(RUNNING_FILE, "offline motion test running\n")
    return True


def _worker(blue_stage_prepared=False, vision_active=False):
    try:
        import offline_motion_test
        offline_motion_test.run(
            blue_stage_prepared=blue_stage_prepared,
            vision_active=vision_active)
        _write_marker(DONE_FILE, "offline motion test completed\n")
    except Exception as error:
        try:
            _write_marker(FAILED_FILE, "%s: %s\n" %
                          (type(error).__name__, str(error)))
        except Exception:
            pass
        print("[OFFLINE-AUTORUN][ERROR] %s" % repr(error))
    finally:
        try:
            os.remove(RUNNING_FILE)
        except OSError:
            pass


def start():
    """检查持久启用文件；启用后每次 boot 启动一次后台动作。"""

    if not _prepare_run():
        return False
    vision_active = False
    try:
        # CanMV v1.8 的相机首帧不能从 _thread 初始化。boot.py 在主调用
        # 线程进入这里，先点亮蓝灯并完成相机准备，再把纯动作流程交给后台。
        import offline_motion_test
        vision_active = offline_motion_test.prepare_blue_stage()
        import _thread
        _thread.start_new_thread(_worker, (True, vision_active))
    except Exception:
        if vision_active:
            try:
                import vision_service
                vision_service.stop(0)
            except Exception:
                pass
        try:
            os.remove(RUNNING_FILE)
        except OSError:
            pass
        raise
    print("[OFFLINE-AUTORUN] 持久启用，每次上电将在 Dummy READY 后执行测试")
    return True


if __name__ == "__main__":
    start()
