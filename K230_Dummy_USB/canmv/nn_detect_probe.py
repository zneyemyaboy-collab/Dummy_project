"""NPU 方块检测试运行（K230 板端）；导入不会启动任何硬件。

只用相机和 NPU：不导入 Dummy 控制器，不发送任何机械臂、夹爪、RGB 或授权命令。
调用前须先停止 vision_service（相机独占）。

    import nn_detect_probe as P
    P.run("/sdcard/nn_models/smoke.kmodel", seconds=10)              # 默认 ai2d 补边
    P.run("/sdcard/nn_models/smoke.kmodel", seconds=10, pad="ulab")  # 对照：CPU 补边

chn1 取 RGBP888 400×240（与训练图同源、同尺寸），四周各补 8 px 灰（114）成 416×256 送 NPU。
补边默认交给 ai2d 硬件（结果直接写进 KPU 输入张量，两块缓冲只分配一次）；ai2d 不可用时
退回 ulab 切片赋值。输出按 YOLOv8 导出头 (1, 4+nc, N) 解码：先用 ulab 整体求每列最高分并按
阈值取出候选（通常只剩几十个），只对候选取框，再按类 NMS，框坐标换回 400×240。
返回逐阶段耗时与最后几帧的检测结果。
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


def _nms(candidates, iou):
    candidates.sort(key=lambda item: -item[0])
    kept = []
    for score, c, box in candidates:
        if all(k[1] != c or _iou(k[2], box) <= iou for k in kept):
            kept.append((score, c, box))
    return [(CLASSES[c], round(score, 3), [round(v, 1) for v in box]) for score, c, box in kept]


def _box(cx, cy, w, h):
    return [cx - w / 2 - PAD_X, cy - h / 2 - PAD_Y, cx + w / 2 - PAD_X, cy + h / 2 - PAD_Y]


def decode(output, conf=0.25, iou=0.45):
    """output：ulab ndarray (1, 4+nc, N)。返回 [(类别名, 分数, [x0,y0,x1,y1]@400×240)]。

    阈值筛选在 ulab 里整体完成，Python 循环只走过阈值的候选。"""
    from ulab import numpy as np

    pred = output[0]
    nc = pred.shape[0] - 4
    best = np.max(pred[4:, :], axis=0)
    index = np.arange(best.shape[0], dtype=np.uint16)[best >= conf]
    candidates = []
    for i in index:
        i = int(i)
        column = pred[:, i]
        scores = [float(column[4 + c]) for c in range(nc)]
        c = scores.index(max(scores))
        candidates.append((scores[c], c, _box(float(column[0]), float(column[1]),
                                              float(column[2]), float(column[3]))))
    return _nms(candidates, iou)


def decode_reference(output, conf=0.25, iou=0.45):
    """逐列 Python 循环的原版解码，只用来核对 decode 的结果。"""
    from ulab import numpy as np

    pred = output[0]
    scores = pred[4:, :]
    best = np.max(scores, axis=0)
    cls = np.argmax(scores, axis=0)
    candidates = []
    for index in range(len(best)):
        if best[index] >= conf:
            candidates.append((float(best[index]), int(cls[index]),
                               _box(float(pred[0, index]), float(pred[1, index]),
                                    float(pred[2, index]), float(pred[3, index]))))
    return _nms(candidates, iou)


class Padder:
    """400×240 RGBP888 → 1×3×256×416 uint8（四周补 114）；run(frame) 返回可直接送 KPU 的张量。

    mode="ai2d"：K230 ai2d 硬件补边，输出张量只建一次、每帧覆盖写；
    mode="ulab"：CPU 切片赋值进预填 114 的画布。ai2d 构建失败时自动退回 ulab，mode 记录实际用的。"""

    def __init__(self, mode="ai2d"):
        import nncase_runtime as nn
        from ulab import numpy as np

        self.nn = nn
        self.error = None
        self.mode = "ulab"
        if mode == "ai2d":
            try:
                ai2d = nn.ai2d()
                ai2d.set_dtype(nn.ai2d_format.NCHW_FMT, nn.ai2d_format.NCHW_FMT, np.uint8, np.uint8)
                ai2d.set_pad_param(True, [0, 0, 0, 0, PAD_Y, H - SRC_H - PAD_Y, PAD_X, W - SRC_W - PAD_X],
                                   0, [PAD_VALUE, PAD_VALUE, PAD_VALUE])
                self.builder = ai2d.build([1, 3, SRC_H, SRC_W], [1, 3, H, W])
                self.ai2d = ai2d
                self.output = nn.from_numpy(np.zeros((1, 3, H, W), dtype=np.uint8))
                self.mode = "ai2d"
            except Exception as exc:
                self.error = repr(exc)
        if self.mode == "ulab":
            self.canvas = np.full((1, 3, H, W), PAD_VALUE, dtype=np.uint8)

    def run(self, image):
        if self.mode == "ai2d":
            self.builder.run(self.nn.from_numpy(image.to_numpy_ref()), self.output)
            return self.output
        self.canvas[0, :, PAD_Y:PAD_Y + SRC_H, PAD_X:PAD_X + SRC_W] = image.to_numpy_ref()
        return self.nn.from_numpy(self.canvas)

    def close(self):
        for name in ("builder", "ai2d", "output", "canvas"):
            if hasattr(self, name):
                delattr(self, name)


def _open_sensor(config, view=False):
    from media.sensor import Sensor, CAM_CHN_ID_1, CAM_CHN_ID_2

    sensor = Sensor()
    sensor.reset()
    if config.ROTATE_180:
        sensor.set_hmirror(True)
        sensor.set_vflip(True)
    sensor.set_framesize(width=SRC_W, height=SRC_H, chn=CAM_CHN_ID_1)
    sensor.set_pixformat(Sensor.RGBP888, chn=CAM_CHN_ID_1)
    if view:
        sensor.set_framesize(width=SRC_W, height=SRC_H, chn=CAM_CHN_ID_2)
        sensor.set_pixformat(Sensor.RGB888, chn=CAM_CHN_ID_2)
    return sensor


def _close(sensor, media):
    if sensor is not None:
        try:
            sensor.stop()
        except Exception:
            pass
    if media:
        from media.media import MediaManager
        try:
            MediaManager.deinit()
        except Exception:
            pass
    gc.collect()


def capture_check(path, prefix="/sdcard/nn_models/check", conf=0.25, pad="ai2d"):
    """拍一帧，把送进 NPU 的输入（1×3×256×416 uint8）和输出（float32）原样存盘，供电脑端
    用 nncase 模拟器跑同一输入逐数比对；同时存一张 400×240 JPEG 看画面。
    另用 ulab 对同一帧补边，核对 ai2d 结果逐字节一致；并核对向量化解码与原版解码一致。"""
    import nncase_runtime as nn
    from ulab import numpy as np
    import config
    from media.sensor import CAM_CHN_ID_1, CAM_CHN_ID_2
    from media.media import MediaManager

    sensor = None
    media = False
    padder = None
    try:
        sensor = _open_sensor(config, view=True)
        media = True
        MediaManager.init()
        sensor.run()
        sensor.auto_exposure(config.AUTO_EXPOSURE)
        for _ in range(20):
            sensor.snapshot(chn=CAM_CHN_ID_1, timeout=1500)
        image = sensor.snapshot(chn=CAM_CHN_ID_1, timeout=1500)
        view = sensor.snapshot(chn=CAM_CHN_ID_2, timeout=1500)
        padder = Padder(pad)
        tensor = padder.run(image)
        canvas = tensor.to_numpy()
        reference = np.full((1, 3, H, W), PAD_VALUE, dtype=np.uint8)
        reference[0, :, PAD_Y:PAD_Y + SRC_H, PAD_X:PAD_X + SRC_W] = image.to_numpy_ref()
        pad_same = canvas.tobytes() == reference.tobytes()
        reference = None
        kpu = nn.kpu()
        kpu.load_kmodel(path)
        kpu.set_input_tensor(0, tensor)
        kpu.run()
        output = kpu.get_output_tensor(0).to_numpy()
        with open(prefix + "_input.bin", "wb") as stream:
            stream.write(canvas.tobytes())
        with open(prefix + "_output.bin", "wb") as stream:
            stream.write(output.tobytes())
        jpeg = view.compress(quality=95)
        with open(prefix + "_view.jpg", "wb") as stream:
            stream.write(memoryview(jpeg))
        detections = decode(output, conf)
        return {"pad_mode": padder.mode, "pad_error": padder.error,
                "pad_same_as_ulab": pad_same, "detections": detections,
                "decode_matches_reference": detections == decode_reference(output, conf),
                "output_dtype": str(output.dtype), "output_shape": list(output.shape)}
    finally:
        if padder is not None:
            padder.close()
        _close(sensor, media)


def run(path, seconds=10, conf=0.25, keep_last=3, pad="ai2d"):
    import nncase_runtime as nn
    import config
    from media.sensor import CAM_CHN_ID_1
    from media.media import MediaManager

    sensor = None
    media = False
    padder = None
    result = {"frames": 0}
    try:
        sensor = _open_sensor(config)
        media = True
        MediaManager.init()
        sensor.run()
        sensor.auto_exposure(config.AUTO_EXPOSURE)
        kpu = nn.kpu()
        start = time.ticks_ms()
        kpu.load_kmodel(path)
        result["load_ms"] = _ms(start)
        padder = Padder(pad)
        result["pad_mode"], result["pad_error"] = padder.mode, padder.error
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
            tensor = padder.run(image)
            totals["pad"] += _ms(t)
            t = time.ticks_ms()
            kpu.set_input_tensor(0, tensor)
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
        if padder is not None:
            padder.close()
        _close(sensor, media)
    return result


def bench_decode(path="/sdcard/nn_models/check_output.bin", shape=(1, 8, 2184), repeat=20, conf=0.25):
    """不开相机：读 capture_check 存下的输出，比较两种解码的耗时与结果。
    conf 可调低（如 0.01）制造大量候选，看最坏情况。"""
    from ulab import numpy as np

    with open(path, "rb") as stream:
        output = np.frombuffer(stream.read(), dtype=np.float)
    output = output.reshape(shape)
    timing = {}
    for name, function in (("vector", decode), ("reference", decode_reference)):
        t = time.ticks_us()
        for _ in range(repeat):
            dets = function(output, conf)
        timing[name + "_ms"] = round(time.ticks_diff(time.ticks_us(), t) / 1000 / repeat, 2)
        timing[name + "_count"] = len(dets)
    timing["same"] = decode(output, conf) == decode_reference(output, conf)
    return timing
