"""Safe boot launcher for the long-running Dummy status controller.

Boot normally only starts monitoring. A persistent marker on /sdcard is required
before the optional offline motion test can start; without that marker boot never
sends RGB or robot-control commands.
"""

import sys


if "/sdcard" not in sys.path:
    sys.path.append("/sdcard")

try:
    import dummy_controller

    dummy_controller.start()
    import offline_motion_autorun
    offline_motion_autorun.start()
except Exception as error:
    print("[00:00:00.000][BOOT][ERROR] 控制器启动失败：%s" %
          repr(error))
