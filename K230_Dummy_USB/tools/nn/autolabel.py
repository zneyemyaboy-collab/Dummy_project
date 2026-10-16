#!/usr/bin/env python3
"""按采集记录（manifest.jsonl）为每张图生成预标注，供 X-AnyLabeling 人工复核。

用法：
    把读卡器里 /nn_dataset/<session>/ 的 jpg 拷到 datasets/nn_cubes/<session>/images/
    python tools/nn/autolabel.py --session day1

输出（与图片同名，放在 images/ 旁边的 labels/）：
* ``<name>.txt``：YOLO 格式（类别 cx cy w h，归一化到 400×240）；
* ``images/<name>.json``：labelme 格式，X-AnyLabeling 打开 images/ 目录即可逐张复核、拖框修正；
* ``autolabel_report.json``：每类数量、被画面截断的框、缺图、关节漂移大的帧。

预标注误差主要来自手工摆放（方块偏离标签中心 2～3 mm ≈ 3～5 px）和标定（约 2 px），
所以必须人工复核；复核时以图像为准修正框，不要迁就预标注。
"""

from __future__ import annotations

import argparse
import json
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.nn import dataset  # noqa: E402

MAX_DRIFT_DEG = 0.3


def run(session, overwrite_review=False):
    folder = dataset.DATASET_DIR / dataset.safe_session(session)
    rows = dataset.read_manifest(folder / "manifest.jsonl")
    images, labels_dir = folder / "images", folder / "labels"
    labels_dir.mkdir(parents=True, exist_ok=True)
    counts, truncated, missing, drifted, kept_review = Counter(), 0, [], [], []
    for row in rows:
        image = images / row["image"]
        if not image.exists():
            missing.append(row["image"])
            continue
        if row.get("joint_drift_deg", 0.0) > MAX_DRIFT_DEG:
            drifted.append(row["image"])
        labels = dataset.project_layout(row["layout"], row["joints_deg"])
        stem = Path(row["image"]).stem
        (labels_dir / (stem + ".txt")).write_text("\n".join(dataset.yolo_lines(labels)) +
                                                  ("\n" if labels else ""), encoding="utf-8")
        review = images / (stem + ".json")
        if review.exists() and not overwrite_review:
            kept_review.append(review.name)       # 已人工修改过的复核文件不覆盖
        else:
            review.write_text(json.dumps(dataset.labelme_document(row["image"], labels),
                                         ensure_ascii=False, indent=1), encoding="utf-8")
        for label in labels:
            counts[label["color"]] += 1
            truncated += int(label["truncated"])
    report = {"session": session, "frames": len(rows), "labelled": len(rows) - len(missing),
              "instances": dict(counts), "truncated_boxes": truncated,
              "missing_images": missing, "joint_drift_over_%.1f_deg" % MAX_DRIFT_DEG: drifted,
              "existing_review_files_kept": kept_review}
    (folder / "autolabel_report.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--session", required=True)
    parser.add_argument("--overwrite-review", action="store_true",
                        help="覆盖已存在的 labelme 复核文件（会丢掉人工修改）")
    args = parser.parse_args(argv)
    report = run(args.session, args.overwrite_review)
    print(json.dumps({key: (len(value) if isinstance(value, list) else value)
                      for key, value in report.items()}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
