# ============================================================
# K230 NPU 方块检测（YOLOv8n，红/蓝/绿/黄四类）
#
# 只负责“在哪里、什么颜色”：返回 400x240 识别画面坐标下的框和分数。
# 连通域几何、颜色复核、跟踪与规划资格仍由 color_detect 的 LAB 管线决定。
#
#   chn1 RGBP888 400x240 → ai2d 四周补 8 px 灰（114）→ 1x3x256x416 uint8
#   → KPU → (1, 4+nc, N) 输出：cx,cy,w,h（输入像素）+ 各类分数
#   → ulab 一次求每列最高分并按阈值取候选 → 按类 NMS → 换回 400x240 坐标
#
# 模型由电脑端 tools/nn/train_yolo.py + compile_kmodel.py 生成（推荐 NoClip 校准、
# 16 位激活 / 8 位权重）；板上实测 ai2d 补边 <1 ms、推理 17～23 ms、解码约 2.5 ms。
# 导入本模块不会加载模型或占用任何硬件。
# ============================================================

CLASSES = ("RED", "BLUE", "GREEN", "YELLOW")
SRC_W, SRC_H = 400, 240
IN_W, IN_H = 416, 256
PAD_X, PAD_Y = (IN_W - SRC_W) // 2, (IN_H - SRC_H) // 2
PAD_VALUE = 114


def _iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def decode(output, np, conf=0.35, iou=0.45, max_boxes=12):
    """output：ndarray (1, 4+nc, N)。返回按分数降序的 [(类别下标, 分数, [x0,y0,x1,y1]@400x240)]。"""
    pred = output[0]
    nc = pred.shape[0] - 4
    best = np.max(pred[4:, :], axis=0)
    index = np.arange(best.shape[0], dtype=np.uint16)[best >= conf]
    candidates = []
    for i in index:
        column = pred[:, int(i)]
        scores = [float(column[4 + c]) for c in range(nc)]
        c = scores.index(max(scores))
        cx, cy, w, h = float(column[0]), float(column[1]), float(column[2]), float(column[3])
        candidates.append((scores[c], c, [cx - w / 2 - PAD_X, cy - h / 2 - PAD_Y,
                                          cx + w / 2 - PAD_X, cy + h / 2 - PAD_Y]))
    candidates.sort(key=lambda item: -item[0])
    kept = []
    for score, c, box in candidates:
        if all(k[0] != c or _iou(k[2], box) <= iou for k in kept):
            kept.append((c, score, box))
            if len(kept) >= max_boxes:
                break
    return kept


def to_detections(kept):
    """裁到画面内并换成整数 x/y/w/h；退化框丢弃。"""
    result = []
    for c, score, box in kept:
        x0 = int(max(0, min(SRC_W, box[0])))
        y0 = int(max(0, min(SRC_H, box[1])))
        x1 = int(max(0, min(SRC_W, box[2]) + 0.999))
        y1 = int(max(0, min(SRC_H, box[3]) + 0.999))
        if x1 - x0 < 2 or y1 - y0 < 2:
            continue
        result.append({"color": CLASSES[c], "score": score,
                       "x": x0, "y": y0, "w": x1 - x0, "h": y1 - y0})
    return result


class NpuCubeDetector:
    """持有 KPU 与 ai2d；detect(frame) 输入 chn1 的 400x240 RGBP888 图像。"""

    def __init__(self, cfg, nn=None, np=None):
        if (cfg.PROC_W, cfg.PROC_H) != (SRC_W, SRC_H):
            raise ValueError("NPU 模型按 400x240 训练，当前识别画面为 %dx%d" % (cfg.PROC_W, cfg.PROC_H))
        if nn is None:
            import nncase_runtime as nn
        if np is None:
            from ulab import numpy as np
        self.cfg, self.nn, self.np = cfg, nn, np
        self.kpu = None
        self.builder = None
        self.tensor = None
        self.last_ms = None
        self.kpu = nn.kpu()
        self.kpu.load_kmodel(cfg.NPU_KMODEL_PATH)
        ai2d = nn.ai2d()
        ai2d.set_dtype(nn.ai2d_format.NCHW_FMT, nn.ai2d_format.NCHW_FMT, np.uint8, np.uint8)
        ai2d.set_pad_param(True, [0, 0, 0, 0, PAD_Y, IN_H - SRC_H - PAD_Y, PAD_X, IN_W - SRC_W - PAD_X],
                           0, [PAD_VALUE, PAD_VALUE, PAD_VALUE])
        self.builder = ai2d.build([1, 3, SRC_H, SRC_W], [1, 3, IN_H, IN_W])
        self._ai2d = ai2d
        # ai2d 输出直接作 KPU 输入；张量只建一次，每帧覆盖写。
        self.tensor = nn.from_numpy(np.zeros((1, 3, IN_H, IN_W), dtype=np.uint8))

    def detect(self, frame):
        self.builder.run(self.nn.from_numpy(frame.to_numpy_ref()), self.tensor)
        self.kpu.set_input_tensor(0, self.tensor)
        self.kpu.run()
        output = self.kpu.get_output_tensor(0).to_numpy()
        cfg = self.cfg
        return to_detections(decode(output, self.np, cfg.NPU_CONF_THRESHOLD,
                                    cfg.NPU_NMS_IOU, cfg.NPU_MAX_BOXES))

    def deinit(self):
        self.tensor = None
        self.builder = None
        self._ai2d = None
        self.kpu = None
