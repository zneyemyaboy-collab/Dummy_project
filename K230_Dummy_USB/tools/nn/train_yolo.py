#!/usr/bin/env python3
"""在本机 CPU 上训练 YOLOv8n 方块检测并导出 ONNX（用 .venv-train 运行）。

    .venv-train/Scripts/python.exe tools/nn/train_yolo.py --data datasets/nn_cubes/yolo/smoke/data.yaml \
        --name smoke --epochs 40

* 颜色就是类别：关闭色相增强（hsv_h=0），饱和度/亮度只做轻微扰动；左右翻转可以，上下不翻；
* 训练用 416 正方形（含 mosaic），导出 ONNX 为 416×256（H=256、W=416）矩形输入——全卷积网络，
  400×240 补边到 416×256 时缩放比与训练时相同（都是 400→416），与板上 NPU 输入一致；
* Ultralytics 为 AGPL-3.0（用户 10-16 确认采用）。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RUNS = ROOT / "runs" / "nn"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--data", required=True, type=Path)
    parser.add_argument("--name", required=True)
    parser.add_argument("--epochs", type=int, default=40)
    parser.add_argument("--batch", type=int, default=16)
    parser.add_argument("--model", default="yolov8n.pt")
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args(argv)

    from ultralytics import YOLO

    model = YOLO(args.model)
    model.train(data=str(args.data), imgsz=416, epochs=args.epochs, batch=args.batch,
                device="cpu", workers=args.workers, project=str(RUNS), name=args.name,
                exist_ok=True, seed=0, deterministic=True,
                hsv_h=0.0, hsv_s=0.3, hsv_v=0.3, degrees=0.0, translate=0.1, scale=0.3,
                shear=0.0, perspective=0.0, flipud=0.0, fliplr=0.5, mosaic=1.0,
                close_mosaic=max(1, args.epochs // 8), plots=True, verbose=False)
    best = RUNS / args.name / "weights" / "best.pt"
    trained = YOLO(str(best))
    metrics = trained.val(data=str(args.data), imgsz=416, device="cpu", split="val",
                          project=str(RUNS), name=args.name + "_val", exist_ok=True, plots=False)
    onnx = trained.export(format="onnx", imgsz=(256, 416), opset=12, simplify=True,
                          dynamic=False, device="cpu")
    summary = {"best": str(best), "onnx": str(onnx),
               "map50": float(metrics.box.map50), "map50_95": float(metrics.box.map),
               "per_class_map50": {name: float(value) for name, value in
                                   zip(trained.names.values(), metrics.box.ap50)}}
    (RUNS / args.name / "summary.json").write_text(json.dumps(summary, indent=1), encoding="utf-8")
    print(json.dumps(summary, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
