#!/usr/bin/env python3
"""人工复核：只把需要精修的帧导到一个文件夹，改完再导回。

    python tools/nn/review_set.py export --session trainB    # → datasets/nn_cubes/trainB/review/
    （用 X-AnyLabeling 打开 review/ 逐张修框、保存）
    python tools/nn/review_set.py import --session trainB    # 改好的框写回 images/，并重建 labels/*.txt

需要精修的帧：
* 扫位帧里有框被夹爪手指挡住一部分（只导出该位姿的 _00；导回时同一位姿的 _01 自动套用
  同样的框——两帧是静止机械臂在同一位姿连拍，画面相同）；
* 记录里注明需人工复核的帧（手遮挡、纸外漏记的方块）：每一张都导出，因为手在动。

框的约定：框住方块**看得见的部分**；被挡住超过约七成、看不出是方块的，删掉这个框。
images/ 里每张图旁的 .json 是最终标注的唯一来源，labels/*.txt 由它生成。
"""

from __future__ import annotations

import argparse
import json
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.nn import dataset  # noqa: E402


def review_plan(session):
    """[(图名, 原因, 导回时一并套用的同位姿帧)]。"""
    folder = dataset.DATASET_DIR / dataset.safe_session(session)
    rows = dataset.read_manifest(folder / "manifest.jsonl")
    plan = []
    for row in rows:
        manual = "复核" in (row.get("note") or "")
        if manual:
            plan.append((row["image"], row.get("note"), []))
            continue
        if not row["image"].endswith("_00.jpg"):
            continue
        flagged = [label for label in dataset.project_layout(row["layout"], row["joints_deg"])
                   if label["review"]]
        if flagged:
            siblings = [other["image"] for other in rows
                        if other is not row and other["layout_id"] == row["layout_id"]
                        and other["pose"] == row["pose"] and other["mode"] == "sweep"]
            plan.append((row["image"], "夹爪手指挡住：%s" % "、".join(
                "%s %.0f%%" % (label["color"], 100 * label["finger_overlap"]) for label in flagged),
                siblings))
    return plan


def shape_xyxy(shape):
    xs = [point[0] for point in shape["points"]]
    ys = [point[1] for point in shape["points"]]
    return [min(xs), min(ys), max(xs), max(ys)]


def doc_to_yolo(doc):
    width, height = doc.get("imageWidth", 400), doc.get("imageHeight", 240)
    lines = []
    for shape in doc.get("shapes", []):
        if shape.get("shape_type") != "rectangle" or shape.get("label") not in dataset.CLASSES:
            continue
        x0, y0, x1, y1 = shape_xyxy(shape)
        x0, x1 = max(0.0, x0), min(float(width), x1)
        y0, y1 = max(0.0, y0), min(float(height), y1)
        if x1 - x0 < 2 or y1 - y0 < 2:
            continue
        lines.append("%d %.6f %.6f %.6f %.6f" % (
            dataset.CLASSES.index(shape["label"]), (x0 + x1) / 2 / width,
            (y0 + y1) / 2 / height, (x1 - x0) / width, (y1 - y0) / height))
    return lines


def export(session):
    folder = dataset.DATASET_DIR / dataset.safe_session(session)
    review = folder / "review"
    review.mkdir(exist_ok=True)
    plan = review_plan(session)
    lines = ["# %s 需要精修的 %d 张（框住看得见的部分；挡住七成以上的删掉）" % (session, len(plan))]
    for name, reason, siblings in plan:
        for suffix in (".jpg", ".json"):
            source = folder / "images" / (Path(name).stem + suffix)
            if source.exists():
                shutil.copy2(source, review / source.name)
        lines.append("%s\t%s%s" % (name, reason,
                                   "（导回时同步到 %s）" % "、".join(siblings) if siblings else ""))
    (review / "待办清单.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
    (review / "classes.txt").write_text("\n".join(dataset.CLASSES) + "\n", encoding="utf-8")
    return plan


def import_(session):
    folder = dataset.DATASET_DIR / dataset.safe_session(session)
    review, images, labels = folder / "review", folder / "images", folder / "labels"
    labels.mkdir(exist_ok=True)
    updated = 0
    for name, _, siblings in review_plan(session):
        edited = review / (Path(name).stem + ".json")
        if not edited.exists():
            continue
        doc = json.loads(edited.read_text(encoding="utf-8"))
        for target in [name] + siblings:
            copy = dict(doc, imagePath=target)
            (images / (Path(target).stem + ".json")).write_text(
                json.dumps(copy, ensure_ascii=False, indent=1), encoding="utf-8")
            updated += 1
    rebuilt = 0
    for review_json in images.glob("*.json"):
        doc = json.loads(review_json.read_text(encoding="utf-8"))
        lines = doc_to_yolo(doc)
        (labels / (review_json.stem + ".txt")).write_text(
            "\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")
        rebuilt += 1
    return updated, rebuilt


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("action", choices=("export", "import"))
    parser.add_argument("--session", required=True)
    args = parser.parse_args(argv)
    if args.action == "export":
        plan = export(args.session)
        print("已导出 %d 张到 datasets/nn_cubes/%s/review/" % (len(plan), args.session))
    else:
        updated, rebuilt = import_(args.session)
        print("写回 %d 个标注文件（含同位姿套用），重建 %d 个 YOLO 标注" % (updated, rebuilt))
    return 0


if __name__ == "__main__":
    sys.exit(main())
