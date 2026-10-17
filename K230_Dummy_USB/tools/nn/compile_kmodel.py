#!/usr/bin/env python3
"""YOLOv8 ONNX → K230 kmodel（nncase 2.11.0，int8 量化），并在 nncase 模拟器上与 ONNX 比对。

用 .venv-nncase 运行：
    .venv-nncase/Scripts/python.exe tools/nn/compile_kmodel.py --onnx runs/nn/smoke/weights/best.onnx \
        --data datasets/nn_cubes/yolo/smoke --out build/nn/smoke

* 输入：1×3×256×416 uint8 RGB（NCHW）。400×240 的相机图上下左右各补 8 px 灰（114），
  与板上推理时的补边方式一致；kmodel 内部做 /255，板上直接送 uint8。
* 量化校准：从训练集均匀取若干张；默认 NoClip（取完整激活范围）。Kld 会裁掉框回归分支的激活
  范围，smoke 模型上框的平均 IoU 只有 0.889，NoClip 为 0.925；--quant-type int16（a16w8）为 0.937。
  不要用 16 位激活 × 16 位权重：K230 后端不支持，卷积会落到 CPU 上（见 mixed_quant_scheme.py）；
* 比对：验证集每张在 ONNX（onnxruntime，浮点）与 kmodel（模拟器，int8）上各跑一遍，
  解码后比较检出框（同类 IoU）与对标注的召回，写 compare.json。
本机只有 .NET 8：脚本内设置 DOTNET_ROLL_FORWARD=Major 与 nncase 插件路径（见第 0 步记录）。
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

H, W = 256, 416
PAD_X, PAD_Y = (W - 400) // 2, (H - 240) // 2
PAD_VALUE = 114
CLASSES = ("RED", "BLUE", "GREEN", "YELLOW")


def setup_nncase_env():
    site = Path(sys.executable).resolve().parents[1] / "Lib" / "site-packages"
    os.environ.setdefault("DOTNET_ROLL_FORWARD", "Major")
    os.environ["NNCASE_PLUGIN_PATH"] = "%s;%s" % (site, site / "nncase" / "modules" / "kpu")
    os.environ["PATH"] = str(site) + os.pathsep + os.environ.get("PATH", "")


def cpu_conv_count(dump_dir):
    """数 IR dump 里没并进 KPU 融合块、留在 CPU 上做 float32 的 Conv2D。

    nncase 2.11 的 K230 后端不支持“16 位激活 × 16 位权重”卷积，这类卷积会整个落到 CPU 上
    （板上实测 7 s/帧）；没有 dump（未开 --export-scheme）时返回 None。"""
    main = Path(dump_dir) / "7_TargetDependentAfterQuantPass" / "10_FusionToTirPass" / "End" / "main.il"
    if not main.exists():
        return None
    return main.read_text(encoding="utf-8", errors="replace").count("= Conv2D(")


def load_input(path):
    """jpg（400×240）→ 1×3×256×416 uint8 RGB，四周补 114。"""
    from PIL import Image

    with Image.open(path) as image:
        rgb = np.asarray(image.convert("RGB"))
    if rgb.shape != (240, 400, 3):
        raise ValueError("期望 400×240：%s %s" % (path, rgb.shape))
    canvas = np.full((H, W, 3), PAD_VALUE, np.uint8)
    canvas[PAD_Y:PAD_Y + 240, PAD_X:PAD_X + 400] = rgb
    return np.ascontiguousarray(canvas.transpose(2, 0, 1)[None])


def decode(output, conf=0.25, iou=0.45):
    """YOLOv8 导出头 (1, 4+nc, N)：cx,cy,w,h（输入像素）+ 各类分数 → [(cls, score, xyxy@400×240)]。"""
    pred = np.asarray(output, np.float32)[0]
    boxes, scores = pred[:4].T, pred[4:].T
    cls = scores.argmax(1)
    best = scores[np.arange(len(cls)), cls]
    keep = best >= conf
    boxes, cls, best = boxes[keep], cls[keep], best[keep]
    xyxy = np.stack([boxes[:, 0] - boxes[:, 2] / 2 - PAD_X, boxes[:, 1] - boxes[:, 3] / 2 - PAD_Y,
                     boxes[:, 0] + boxes[:, 2] / 2 - PAD_X, boxes[:, 1] + boxes[:, 3] / 2 - PAD_Y], 1)
    order = best.argsort()[::-1]
    result = []
    taken = np.zeros(len(order), bool)
    for i, index in enumerate(order):
        if taken[i]:
            continue
        result.append((int(cls[index]), float(best[index]), xyxy[index].tolist()))
        for j in range(i + 1, len(order)):
            other = order[j]
            if not taken[j] and cls[other] == cls[index] and box_iou(xyxy[index], xyxy[other]) > iou:
                taken[j] = True
    return result


def box_iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def read_labels(path):
    labels = []
    if path.exists():
        for line in path.read_text(encoding="utf-8").split("\n"):
            if line.strip():
                c, cx, cy, w, h = [float(v) for v in line.split()]
                labels.append((int(c), [(cx - w / 2) * 400, (cy - h / 2) * 240,
                                        (cx + w / 2) * 400, (cy + h / 2) * 240]))
    return labels


def match(dets, truths, threshold=0.5):
    used, hits, ious = set(), 0, []
    for c, box in truths:
        best, best_j = 0.0, None
        for j, (dc, _, dbox) in enumerate(dets):
            if dc == c and j not in used:
                value = box_iou(box, dbox)
                if value > best:
                    best, best_j = value, j
        if best >= threshold:
            used.add(best_j)
            hits += 1
            ious.append(best)
    return hits, len(dets) - len(used), ious


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--onnx", required=True, type=Path)
    parser.add_argument("--data", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--calib", type=int, default=100)
    parser.add_argument("--quant-type", default="uint8", choices=("uint8", "int8", "int16"),
                        help="激活量化位宽；int16 框坐标更准、模型更大更慢")
    parser.add_argument("--w-quant-type", default="uint8", choices=("uint8", "int8", "int16"))
    parser.add_argument("--calibrate", default="NoClip", choices=("NoClip", "Kld"), help="激活范围校准方法")
    parser.add_argument("--finetune", default="NoFineTuneWeights", choices=("NoFineTuneWeights", "UseSquant"),
                        help="权重量化微调（UseSquant：按 SQuant 调整权重取整方向）")
    parser.add_argument("--mse-w", action="store_true", help="权重量化范围按 MSE 最优选取（默认取最小/最大值）")
    parser.add_argument("--export-scheme", action="store_true",
                        help="导出本次量化方案 QuantScheme.json（在 dump 目录下，需同时打开 IR dump），"
                             "作为混合量化的起点")
    parser.add_argument("--no-eval", action="store_true", help="只编译，不跑 ONNX/模拟器比对")
    parser.add_argument("--dump-quant-error", action="store_true", help="逐层量化误差写入 dump 目录")
    parser.add_argument("--quant-scheme", type=Path,
                        help="混合量化方案 JSON（由 mixed_quant_scheme.py 生成）；其余层仍按上面两个位宽")
    args = parser.parse_args(argv)
    setup_nncase_env()
    import nncase
    import onnxruntime as ort

    args.out.mkdir(parents=True, exist_ok=True)
    train = sorted((args.data / "images" / "train").glob("*.jpg"))
    val = sorted((args.data / "images" / "val").glob("*.jpg"))
    calib = train[::max(1, len(train) // args.calib)][:args.calib]

    options = nncase.CompileOptions()
    options.target = "k230"
    options.preprocess = True
    options.input_type = "uint8"
    options.input_shape = [1, 3, H, W]
    options.input_range = [0, 1]
    options.input_layout = "NCHW"
    options.mean = [0, 0, 0]
    options.std = [1, 1, 1]
    options.swapRB = False
    options.dump_dir = str(args.out / "dump")
    options.dump_ir = args.export_scheme
    compiler = nncase.Compiler(options)
    compiler.import_onnx(args.onnx.read_bytes(), nncase.ImportOptions())
    ptq = nncase.PTQTensorOptions()
    ptq.samples_count = len(calib)
    ptq.set_tensor_data([[load_input(p) for p in calib]])
    ptq.quant_type = args.quant_type
    ptq.w_quant_type = args.w_quant_type
    ptq.calibrate_method = args.calibrate
    ptq.finetune_weights_method = args.finetune
    ptq.use_mse_quant_w = args.mse_w
    ptq.export_quant_scheme = args.export_scheme
    ptq.export_weight_range_by_channel = args.export_scheme
    ptq.dump_quant_error = args.dump_quant_error
    if args.quant_scheme:
        ptq.quant_scheme = str(args.quant_scheme.resolve())
    compiler.use_ptq(ptq)
    started = time.time()
    compiler.compile()
    kmodel = compiler.gencode_tobytes()
    kpath = args.out / (args.onnx.stem + ".kmodel")
    kpath.write_bytes(kmodel)
    compile_s = time.time() - started
    cpu_convs = cpu_conv_count(options.dump_dir)
    if cpu_convs:
        print("警告：%d 个卷积留在 CPU 上（float32），板上会极慢" % cpu_convs, file=sys.stderr)
    if args.no_eval:
        print(json.dumps({"kmodel": str(kpath), "kmodel_bytes": len(kmodel), "cpu_conv2d": cpu_convs,
                          "compile_s": round(compile_s, 1)}, ensure_ascii=False))
        return 0

    session = ort.InferenceSession(str(args.onnx), providers=["CPUExecutionProvider"])
    input_name = session.get_inputs()[0].name
    simulator = nncase.Simulator()
    simulator.load_model(kmodel)
    stats = {"onnx": [0, 0, 0, []], "kmodel": [0, 0, 0, []]}
    agree, max_abs = [], 0.0
    for image in val:
        x = load_input(image)
        onnx_out = session.run(None, {input_name: x.astype(np.float32) / 255.0})[0]
        simulator.set_input_tensor(0, nncase.RuntimeTensor.from_numpy(x))
        simulator.run()
        k_out = simulator.get_output_tensor(0).to_numpy()
        max_abs = max(max_abs, float(np.abs(onnx_out[:, 4:] - k_out[:, 4:]).max()))
        truths = read_labels(args.data / "labels" / "val" / (image.stem + ".txt"))
        for key, out in (("onnx", onnx_out), ("kmodel", k_out)):
            dets = decode(out)
            hits, false_pos, ious = match(dets, truths)
            s = stats[key]
            s[0] += hits
            s[1] += false_pos
            s[2] += len(truths)
            s[3] += ious
        od, kd = decode(onnx_out), decode(k_out)
        agree.append(match([(c, 1.0, b) for c, _, b in od], [(c, b) for c, _, b in kd], 0.8)[0] ==
                     len(od) == len(kd))
    report = {"quant_type": args.quant_type, "w_quant_type": args.w_quant_type,
              "quant_scheme": str(args.quant_scheme) if args.quant_scheme else None,
              "calibrate": args.calibrate, "finetune": args.finetune, "mse_w": args.mse_w,
              "kmodel": str(kpath), "kmodel_bytes": len(kmodel), "cpu_conv2d": cpu_convs,
              "compile_s": round(compile_s, 1),
              "calib_images": len(calib), "val_images": len(val),
              "max_abs_score_diff": round(max_abs, 4),
              "frames_same_detections": "%d/%d" % (sum(agree), len(agree))}
    for key, (hits, false_pos, total, ious) in stats.items():
        report[key] = {"recall@iou0.5": round(hits / max(total, 1), 4), "false_positives": false_pos,
                       "truths": total, "mean_iou": round(float(np.mean(ious)) if ious else 0.0, 4)}
    (args.out / "compare.json").write_text(json.dumps(report, ensure_ascii=False, indent=1),
                                           encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
