# ============================================================
# 夹爪控制接口开合测试
# 张开保持 2 秒，然后闭合并保持，直到手动停止。
# ============================================================

import time

import gripper


def main():
    try:
        open_us = gripper.open()
        print("[OPEN] angle=90, pulse=%dus; hold 2s" % open_us)
        time.sleep_ms(2000)

        close_us = gripper.close()
        print("[CLOSED] angle=0, pulse=%dus; holding" % close_us)
        print("Press Stop / Ctrl+C to release PWM output")

        while True:
            time.sleep_ms(1000)
    except Exception as e:
        print("[FAIL] close test error: %s" % e)
    finally:
        gripper.deinit()
        print("gripper output off")


if __name__ == "__main__":
    main()
