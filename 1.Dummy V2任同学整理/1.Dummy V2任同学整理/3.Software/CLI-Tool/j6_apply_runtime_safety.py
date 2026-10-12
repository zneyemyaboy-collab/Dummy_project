#!/usr/bin/env python3
"""Apply non-persistent J6 safety settings before opening the interactive CLI."""

import time

from fibre import Event, Logger
import ref_tool


SERIAL_NUMBER = "315934803433"
MOTOR_ACCEL_DEG_S2 = 10.0


def main():
    shutdown = Event()
    try:
        print("[J6 safety] Connecting to apply the runtime acceleration limit ...", flush=True)
        device = ref_tool.find_any(
            path="usb",
            serial_number=SERIAL_NUMBER,
            search_cancellation_token=shutdown,
            channel_termination_token=shutdown,
            logger=Logger(verbose=False),
        )
        joint = device.robot.joint_6
        joint.set_enable(False)
        joint.set_acceleration(MOTOR_ACCEL_DEG_S2 / 360.0)
        time.sleep(0.3)
        print(
            "[J6 safety] J6 disabled; acceleration limited to "
            f"{MOTOR_ACCEL_DEG_S2:.1f} deg/s^2."
        )
    finally:
        shutdown.set()
        time.sleep(0.3)


if __name__ == "__main__":
    main()
