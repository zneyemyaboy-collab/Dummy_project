"""Compare Vision FPS with its 6D adapter off/on in one unchanged scene.

Uses a temporary in-memory config override, always restores it and stops
Vision.  The only board calls are Vision lifecycle and status reads.
"""

import ast
import re
import time

import serial

from upload_canmv_files import command, enter_friendly_repl, prepare_hot_deploy


def checked(port, source, marker="BENCH=", timeout=15):
    response = command(port, source, timeout=timeout).decode("utf-8", "replace")
    match = re.search(r"^" + re.escape(marker) + r"\s*(.*)\r?$", response, re.M)
    if match is None:
        raise RuntimeError("板端未返回标记: " + response[-1000:])
    return ast.literal_eval(match.group(1))


def sample(port, enabled, seconds=10):
    checked(port, "import config; config.CUBE_POSE_ENABLED=%s; "
            "print('BENCH=',config.CUBE_POSE_ENABLED)" % enabled)
    started = checked(port, "import vision_service; "
                      "print('BENCH=',vision_service.start())", timeout=20)
    if not started:
        raise RuntimeError("Vision 未启动")
    time.sleep(seconds)
    return checked(port, "import vision_service; "
                   "_b=vision_service.get_service().status(log=False); "
                   "print('BENCH=',{'state':_b['state'],'fps':_b.get('fps'),"
                   "'frames':_b.get('frames'),'cube_pose':_b.get('cube_pose'),"
                   "'cube_pose_error':_b.get('cube_pose_error'),"
                   "'detections':_b.get('detections'),"
                   "'actuation_enabled':_b.get('actuation_enabled')}); del _b")


def main():
    port = serial.Serial(port=None, baudrate=115200, timeout=.1,
                         write_timeout=2)
    port.dtr = False
    port.rts = False
    port.port = "COM11"
    with port:
        enter_friendly_repl(port)
        prepare_hot_deploy(port, stop_vision=True)
        original = checked(port, "import config; "
                           "print('BENCH=',config.CUBE_POSE_ENABLED)")
        try:
            for enabled in (False, True):
                try:
                    print("RESULT", enabled, sample(port, enabled))
                finally:
                    checked(port, "import vision_service; "
                            "print('BENCH=',vision_service.stop(8000))", timeout=15)
        finally:
            checked(port, "import config; config.CUBE_POSE_ENABLED=%s; "
                    "print('BENCH=',config.CUBE_POSE_ENABLED)" % original)


if __name__ == "__main__":
    main()
