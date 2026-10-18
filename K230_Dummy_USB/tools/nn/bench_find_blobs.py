#!/usr/bin/env python3
"""板端测速：五色分别 find_blobs vs 一次调用带五个阈值（只用相机，不写 SD 卡，不动臂）。

    .venv-workbench/Scripts/python.exe tools/nn/bench_find_blobs.py [--frames 30] [--port COM11]

10-17 现场拆解：视觉每帧颜色连通域搜索约 65～70 ms，约 5 次 find_blobs、每次约 13 ms，
且与 ROI 大小关系不大。本脚本在同一帧上比较三种调用方式的耗时：
* separate：现行做法，每色一次、全检测 ROI；
* combined：一次调用传入五个阈值（merge=False），按 blob.code() 位区分颜色；
* small_roi：每色一次、只扫 60×70 的小 ROI（验证“固定开销与 ROI 无关”）；
并核对 combined 与 separate 每色找到的连通域数是否一致。
测试代码经 raw-paste 直接在板端内存执行，不写任何文件；会先停视觉服务，结束后不重启。
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
for path in (ROOT, ROOT / "tools"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

BOARD_CODE = r'''
def _fb_bench(frames):
    import time, gc, config
    from media.sensor import Sensor, CAM_CHN_ID_2
    from media.media import MediaManager
    sensor = None
    media = False
    try:
        sensor = Sensor()
        sensor.reset()
        if config.ROTATE_180:
            sensor.set_hmirror(True)
            sensor.set_vflip(True)
        sensor.set_framesize(width=config.PROC_W, height=config.PROC_H, chn=CAM_CHN_ID_2)
        sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_2)
        media = True
        MediaManager.init()
        sensor.run()
        sensor.auto_exposure(config.AUTO_EXPOSURE)
        for _ in range(20):
            sensor.snapshot(chn=CAM_CHN_ID_2, timeout=1500)
        names = list(config.COLOR_ORDER)
        th = [config.COLOR_THRESHOLDS[c] for c in names]
        roi = config.DETECTION_ROI
        small = (150, 90, 60, 70)
        kw = dict(pixels_threshold=config.PIXELS_THRESHOLD, area_threshold=config.AREA_THRESHOLD,
                  merge=False, margin=config.MARGIN)
        t = {'separate': 0, 'combined': 0, 'small_roi': 0}
        matched = 0
        last = None
        for i in range(frames):
            img = sensor.snapshot(chn=CAM_CHN_ID_2, timeout=1500)
            a = time.ticks_us()
            per = [img.find_blobs([x], roi=roi, **kw) for x in th]
            t['separate'] += time.ticks_diff(time.ticks_us(), a)
            a = time.ticks_us()
            comb = img.find_blobs(th, roi=roi, **kw)
            t['combined'] += time.ticks_diff(time.ticks_us(), a)
            a = time.ticks_us()
            for x in th:
                img.find_blobs([x], roi=small, **kw)
            t['small_roi'] += time.ticks_diff(time.ticks_us(), a)
            sep = [len(b) for b in per]
            com = [sum(1 for b in comb if b.code() & (1 << k)) for k in range(len(th))]
            matched += sep == com
            last = (sep, com)
            per = comb = img = None
            if i % 10 == 0:
                gc.collect()
        result = {k: round(v / frames / 1000, 2) for k, v in t.items()}
        result.update(frames=frames, counts_match_frames=matched, colors=names,
                      last_separate_counts=last[0], last_combined_counts=last[1])
        return result
    finally:
        if sensor is not None:
            try:
                sensor.stop()
            except Exception:
                pass
        if media:
            try:
                MediaManager.deinit()
            except Exception:
                pass
        gc.collect()
'''


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf8")
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--frames", type=int, default=30)
    parser.add_argument("--port", default="COM11")
    args = parser.parse_args(argv)

    import serial
    from tools.nn.fast_upload import RawRepl
    from upload_canmv_files import BAUDRATE, enter_friendly_repl, prepare_hot_deploy

    port = serial.Serial(port=None, baudrate=BAUDRATE, timeout=.2, write_timeout=60)
    port.dtr, port.rts, port.port = False, False, args.port
    port.open()
    try:
        enter_friendly_repl(port)
        prepare_hot_deploy(port, stop_vision=True)
        repl = RawRepl(port)
        repl.enter()
        try:
            repl.exec(BOARD_CODE)
            out = repl.exec("print('FB=' + repr(_fb_bench(%d)))\ndel _fb_bench" % args.frames)
        finally:
            repl.exit()
    finally:
        port.close()
    match = re.search(r"FB=(\{.*\})", out)
    if not match:
        raise SystemExit("板端没有返回结果：%r" % out[-400:])
    import ast
    result = ast.literal_eval(match.group(1))
    print(json.dumps(result, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
