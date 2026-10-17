#!/usr/bin/env python3
"""把一个会话的预标注叠到图上、拼成缩略图页，并列出可疑的框，供人工复核前快速过一遍。

    python tools/nn/contact_sheet.py --session trainB

输出 datasets/nn_cubes/<会话>/sheets/sheet_XX.png（每页 6×5 张，框色=类别；虚线=被夹爪
手指挡住一部分、需复核；被画面截断的框画细线），以及 suspicious.json：
* 框内亮度离散度 > 45（像空标签格，摆放/投影可能不对；手遮挡场景除外）；
* 框内色相不在该颜色 ±12 内（可能放错了颜色）；
* 被夹爪手指部分遮挡的框；
* 记录里注明需人工复核的帧（如手遮挡）。
同一位姿的两帧几乎相同，缩略图只取每个位姿的第 1 帧（_00）。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.nn import dataset  # noqa: E402

COLORS_BGR = {"RED": (40, 40, 240), "BLUE": (240, 120, 30), "GREEN": (40, 200, 40),
              "YELLOW": (30, 230, 240)}
TILE = (200, 120)
GRID = (6, 5)


def _dashed_rect(cv2, image, p0, p1, color):
    (x0, y0), (x1, y1) = p0, p1
    for x in range(x0, x1, 6):
        cv2.line(image, (x, y0), (min(x + 3, x1), y0), color, 1)
        cv2.line(image, (x, y1), (min(x + 3, x1), y1), color, 1)
    for y in range(y0, y1, 6):
        cv2.line(image, (x0, y), (x0, min(y + 3, y1)), color, 1)
        cv2.line(image, (x1, y), (x1, min(y + 3, y1)), color, 1)


def run(session):
    import cv2
    import numpy as np

    folder = dataset.DATASET_DIR / dataset.safe_session(session)
    rows = [row for row in dataset.read_manifest(folder / "manifest.jsonl")
            if row["image"].endswith("_00.jpg")]
    sheets = folder / "sheets"
    sheets.mkdir(exist_ok=True)
    tiles, suspicious, missing = [], [], []
    for row in rows:
        path = folder / "images" / row["image"]
        image = cv2.imread(str(path))
        if image is None:
            missing.append(row["image"])
            continue
        clean = image.copy()
        manual_review = "复核" in (row.get("note") or "")
        for label in dataset.project_layout(row["layout"], row["joints_deg"]):
            x0, y0, x1, y1 = [int(round(v)) for v in label["xyxy"]]
            color = COLORS_BGR[label["color"]]
            if label["review"]:
                _dashed_rect(cv2, image, (x0, y0), (x1, y1), color)
            else:
                cv2.rectangle(image, (x0, y0), (x1, y1), color, 1 if label["truncated"] else 2)
            std = None if label["truncated"] else dataset.box_texture_std(clean, label["xyxy"])
            reasons = []
            if std is not None and std > dataset.PRESENCE_MAX_STD and not manual_review:
                reasons.append("框内像空标签格 std=%.0f" % std)
            elif std is not None and not manual_review and not label["review"]:
                hue = dataset.box_hue(clean, label["xyxy"])
                if not dataset.hue_matches(label["color"], hue):
                    reasons.append("颜色不符 色相=%s" % ("无" if hue is None else "%.0f" % hue))
            if label["review"]:
                reasons.append("夹爪手指遮挡 %.0f%%" % (100 * label["finger_overlap"]))
            if manual_review:
                reasons.append("记录注明需复核：%s" % row.get("note"))
            if reasons:
                suspicious.append({"image": row["image"], "color": label["color"],
                                   "xyxy": [round(v, 1) for v in label["xyxy"]],
                                   "reasons": reasons})
        cv2.putText(image, "L%03d %s" % (row["layout_id"], row["pose"]), (3, 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1, cv2.LINE_AA)
        tiles.append(cv2.resize(image, TILE, interpolation=cv2.INTER_AREA))
    per_page = GRID[0] * GRID[1]
    pages = []
    for start in range(0, len(tiles), per_page):
        chunk = tiles[start:start + per_page]
        chunk += [np.zeros_like(tiles[0])] * (per_page - len(chunk))
        page = np.vstack([np.hstack(chunk[r * GRID[0]:(r + 1) * GRID[0]]) for r in range(GRID[1])])
        name = sheets / ("sheet_%02d.png" % (len(pages) + 1))
        cv2.imwrite(str(name), page)
        pages.append(name.name)
    report = {"session": session, "frames_shown": len(tiles), "pages": pages,
              "missing_images": missing, "suspicious": suspicious}
    (folder / "suspicious.json").write_text(json.dumps(report, ensure_ascii=False, indent=1),
                                            encoding="utf-8")
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--session", required=True)
    args = parser.parse_args(argv)
    report = run(args.session)
    kinds = {}
    for item in report["suspicious"]:
        for reason in item["reasons"]:
            key = reason.split(" ")[0].split("：")[0]
            kinds[key] = kinds.get(key, 0) + 1
    print(json.dumps({"frames_shown": report["frames_shown"], "pages": len(report["pages"]),
                      "missing": len(report["missing_images"]), "suspicious": kinds},
                     ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
