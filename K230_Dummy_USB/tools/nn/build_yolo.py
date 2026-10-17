#!/usr/bin/env python3
"""把复核后的会话整理成 Ultralytics YOLO 数据集（硬链接图片，不额外占空间）。

    python tools/nn/build_yolo.py --name smoke --train trainB trial1 --val-layouts trainB:5,10,15

输出 datasets/nn_cubes/yolo/<name>/{images,labels}/{train,val}/ 与 data.yaml。
* 标注来自 images/*.json（人工复核后的唯一来源），不是投影；
* 按摆放划分：同一个摆放（L###）的帧只出现在训练或验证一边，避免近似重复帧抬高验证分数；
* 文件名加会话前缀，避免不同会话的同名帧冲突。
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.nn import dataset  # noqa: E402
from tools.nn.review_set import doc_to_yolo  # noqa: E402

YOLO_DIR = dataset.DATASET_DIR / "yolo"


def parse_val(items):
    val = {}
    for item in items or ():
        session, ids = item.split(":")
        val[session] = {int(v) for v in ids.split(",") if v}
    return val


def build(name, train_sessions, val_layouts, test_sessions=()):
    out = YOLO_DIR / name
    if out.exists():
        shutil.rmtree(out)
    counts = {}
    for session in list(train_sessions) + list(test_sessions):
        folder = dataset.DATASET_DIR / dataset.safe_session(session)
        for row in dataset.read_manifest(folder / "manifest.jsonl"):
            image = folder / "images" / row["image"]
            review = image.with_suffix(".json")
            if not image.exists() or not review.exists():
                continue
            split = ("test" if session in test_sessions else
                     "val" if row["layout_id"] in val_layouts.get(session, ()) else "train")
            stem = "%s_%s" % (session, image.stem)
            (out / "images" / split).mkdir(parents=True, exist_ok=True)
            (out / "labels" / split).mkdir(parents=True, exist_ok=True)
            target = out / "images" / split / (stem + ".jpg")
            try:
                os.link(image, target)
            except OSError:
                shutil.copy2(image, target)
            lines = doc_to_yolo(json.loads(review.read_text(encoding="utf-8")))
            (out / "labels" / split / (stem + ".txt")).write_text(
                "\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")
            split_counts = counts.setdefault(split, {"images": 0, "boxes": 0})
            split_counts["images"] += 1
            split_counts["boxes"] += len(lines)
    lines = ["path: %s" % out.as_posix(), "train: images/train", "val: images/val"]
    if test_sessions:
        lines.append("test: images/test")
    lines.append("names:")
    lines += ["  %d: %s" % (index, cls) for index, cls in enumerate(dataset.CLASSES)]
    (out / "data.yaml").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return out, counts


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--name", required=True)
    parser.add_argument("--train", nargs="+", required=True)
    parser.add_argument("--val-layouts", nargs="*", default=[])
    parser.add_argument("--test", nargs="*", default=[])
    args = parser.parse_args(argv)
    out, counts = build(args.name, args.train, parse_val(args.val_layouts), args.test)
    print(out, json.dumps(counts, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
