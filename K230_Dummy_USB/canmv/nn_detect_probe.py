"""NPU 方块检测试运行（K230 板端）；导入不会启动任何硬件。

只用相机和 NPU：不导入 Dummy 控制器，不发送任何机械臂、夹爪、RGB 或授权命令。
调用前须先停止 vision_service（相机独占）。

    import nn_detect_probe as P
    P.run("/sdcard/nn_models/smoke.kmodel", seconds=10)

chn1 取 RGBP888 400×240（与训练图同源、同尺寸），四周各补 8 px 灰（114）成 416×256 送 NPU；
输出按 YOLOv8 导出头 (1, 4+nc, N) 解码：cx,cy,w,h（输入像素）+ 各类分数，阈值后做按类 NMS，
框坐标换回 400×240。返回逐阶段耗时与最后几帧的检测结果。
"""

import gc
import time

CLASSES = ("RED", "BLUE", "GREEN", "YELLOW")
W, H = 416, 256
SRC_W, SRC_H = 400, 240
PAD_X, PAD_Y = (W - SRC_W) // 2, (H - SRC_H) // 2
PAD_VALUE = 114


def _ms(start):
    return time.ticks_diff(time.ticks_ms(), start)


def _iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def decode(output, conf=0.25, iou=0.45):
    """output：ulab ndarray (1, 4+nc, N)。返回 [(类别名, 分数, [x0,y0,x1,y1]@400×240)]。"""
    from ulab import numpy as np

    pred = output[0]
    scores = pred[4:, :]
    best = np.max(scores, axis=0)
    cls = np.argmax(scores, axis=0)
    candidates = []
    for index in range(len(best)):
        if best[index] >= conf:
            cx, cy, w, h = pred[0, index], pred[1, index], pred[2, index], pred[3, index]
            candidates.append((float(best[index]), int(cls[index]),
                               [cx - w / 2 - PAD_X, cy - h / 2 - PAD_Y,
                                cx + w / 2 - PAD_X, cy + h / 2 - PAD_Y]))
    candidates.sort(key=lambda item: -item[0])
    kept = []
    for score, c, box in candidates:
        if all(k[1] != c or _iou(k[2], box) <= iou for k in kept):
            kept.append((score, c, box))
    return [(CLASSES[c], round(score, 3), [round(v, 1) for v in box]) for score, c, box in kept]


def capture_check(path, prefix="/sdcard/nn_models/check", conf=0.25):
    """拍一帧，把送进 NPU 的输入（1×3×256×416 uint8）和输出（float32）原样存盘，供电脑端
    用 nncase 模拟器跑同一输入逐数比对；同时存一张 400×240 JPEG 看画面。返回本帧检测。"""
    import nncase_runtime as nn
    from ulab import numpy as np
    import config
    from media.sensor import Sensor, CAM_CHN_ID_1, CAM_CHN_ID_2
    from media.media import MediaManager

    sensor = None
    media = False
    try:
        sensor = Sensor()
        sensor.reset()
        if config.ROTATE_180:
            sensor.set_hmirror(True)
            sensor.set_vflip(True)
        sensor.set_framesize(width=SRC_W, height=SRC_H, chn=CAM_CHN_ID_1)
        sensor.set_pixformat(Sensor.RGBP888, chn=CAM_CHN_ID_1)
        sensor.set_framesize(width=SRC_W, height=SRC_H, chn=CAM_CHN_ID_2)
        sensor.set_pixformat(Sensor.RGB888, chn=CAM_CHN_ID_2)
        media = True
        MediaManager.init()
        sensor.run()
        sensor.auto_exposure(config.AUTO_EXPOSURE)
        for _ in range(20):
            sensor.snapshot(chn=CAM_CHN_ID_1, timeout=1500)
        image = sensor.snapshot(chn=CAM_CHN_ID_1, timeout=1500)
        view = sensor.snapshot(chn=CAM_CHN_ID_2, timeout=1500)
        canvas = np.full((1, 3, H, W), PAD_VALUE, dtype=np.uint8)
        canvas[0, :, PAD_Y:PAD_Y + SRC_H, PAD_X:PAD_X + SRC_W] = image.to_numpy_ref()
        kpu = nn.kpu()
        kpu.load_kmodel(path)
        kpu.set_input_tensor(0, nn.from_numpy(canvas))
        kpu.run()
        output = kpu.get_output_tensor(0).to_numpy()
        with open(prefix + "_input.bin", "wb") as stream:
            stream.write(canvas.tobytes())
        with open(prefix + "_output.bin", "wb") as stream:
            stream.write(output.tobytes())
        jpeg = view.compress(quality=95)
        with open(prefix + "_view.jpg", "wb") as stream:
            stream.write(memoryview(jpeg))
        return {"detections": decode(output, conf), "output_dtype": str(output.dtype),
                "output_shape": list(output.shape)}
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


def run(path, seconds=10, conf=0.25, keep_last=3):
    import nncase_runtime as nn
    from ulab import numpy as np
    import config
    from media.sensor import Sensor, CAM_CHN_ID_1
    from media.media import MediaManager

    sensor = None
    media = False
    result = {"frames": 0}
    try:
        sensor = Sensor()
        sensor.reset()
        if config.ROTATE_180:
            sensor.set_hmirror(True)
            sensor.set_vflip(True)
        sensor.set_framesize(width=SRC_W, height=SRC_H, chn=CAM_CHN_ID_1)
        sensor.set_pixformat(Sensor.RGBP888, chn=CAM_CHN_ID_1)
        media = True
        MediaManager.init()
        sensor.run()
        sensor.auto_exposure(config.AUTO_EXPOSURE)
        kpu = nn.kpu()
        start = time.ticks_ms()
        kpu.load_kmodel(path)
        result["load_ms"] = _ms(start)
        canvas = np.full((1, 3, H, W), PAD_VALUE, dtype=np.uint8)
        for _ in range(20):                      # 让自动曝光稳定
            sensor.snapshot(chn=CAM_CHN_ID_1, timeout=1500)
        totals = {"snap": 0, "pad": 0, "infer": 0, "decode": 0}
        last = []
        begin = time.ticks_ms()
        while _ms(begin) < seconds * 1000:
            t = time.ticks_ms()
            image = sensor.snapshot(chn=CAM_CHN_ID_1, timeout=1500)
            totals["snap"] += _ms(t)
            t = time.ticks_ms()
            frame = image.to_numpy_ref()            # (3, 240, 400) uint8，平面 RGB
            canvas[0, :, PAD_Y:PAD_Y + SRC_H, PAD_X:PAD_X + SRC_W] = frame
            totals["pad"] += _ms(t)
            t = time.ticks_ms()
            kpu.set_input_tensor(0, nn.from_numpy(canvas))
            kpu.run()
            output = kpu.get_output_tensor(0).to_numpy()
            totals["infer"] += _ms(t)
            t = time.ticks_ms()
            detections = decode(output, conf)
            totals["decode"] += _ms(t)
            result["frames"] += 1
            last.append(detections)
            last = last[-keep_last:]
            if result["frames"] % 10 == 0:
                gc.collect()
        frames = max(1, result["frames"])
        result.update({key + "_ms": round(value / frames, 2) for key, value in totals.items()})
        result["fps"] = round(result["frames"] * 1000.0 / max(1, _ms(begin)), 2)
        result["output_shape"] = list(output.shape)
        result["last_detections"] = last
        kpu = None
        gc.collect()
        result["mem_free"] = gc.mem_free()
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
    return result
