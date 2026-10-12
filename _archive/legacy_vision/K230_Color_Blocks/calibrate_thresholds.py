"""K230 CanMV LAB calibration helper.

Place one block so it fills the center rectangle.  This script prints robust
LAB lower/upper quartiles, which are better threshold starting points than the
absolute min/max values that often include glare and background pixels.
"""

import gc
import os
import time

from media.sensor import *
from media.display import *
from media.media import *


FRAME_WIDTH = 320
FRAME_HEIGHT = 240
ROI_SIZE = 60
CAL_ROI = (
    (FRAME_WIDTH - ROI_SIZE) // 2,
    (FRAME_HEIGHT - ROI_SIZE) // 2,
    ROI_SIZE,
    ROI_SIZE,
)

sensor = None

try:
    print("Place one color block inside the center rectangle.")
    print("Record the LAB LQ/UQ values once they become stable.")

    sensor = Sensor(width=FRAME_WIDTH, height=FRAME_HEIGHT)
    sensor.reset()
    sensor.set_framesize(width=FRAME_WIDTH, height=FRAME_HEIGHT)
    sensor.set_pixformat(Sensor.RGB565)

    Display.init(
        Display.VIRT,
        width=FRAME_WIDTH,
        height=FRAME_HEIGHT,
        fps=30,
        to_ide=True,
    )
    MediaManager.init()
    sensor.run()

    last_print_ms = time.ticks_ms()

    while True:
        os.exitpoint()
        img = sensor.snapshot()
        stats = img.get_statistics(roi=CAL_ROI)

        img.draw_rectangle(CAL_ROI, color=(255, 255, 255), thickness=2)
        img.draw_cross(FRAME_WIDTH // 2, FRAME_HEIGHT // 2, color=(255, 255, 255))
        Display.show_image(img)

        now_ms = time.ticks_ms()
        if time.ticks_diff(now_ms, last_print_ms) >= 500:
            print(
                "LAB LQ/UQ: (%d, %d, %d, %d, %d, %d)  MEAN: (%d, %d, %d)"
                % (
                    stats.l_lq(), stats.l_uq(),
                    stats.a_lq(), stats.a_uq(),
                    stats.b_lq(), stats.b_uq(),
                    stats.l_mean(), stats.a_mean(), stats.b_mean(),
                )
            )
            last_print_ms = now_ms
            gc.collect()

except KeyboardInterrupt:
    print("Stopped by user")
except BaseException as exc:
    print("Calibration error: %s" % exc)
finally:
    if isinstance(sensor, Sensor):
        sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    MediaManager.deinit()
