#!/usr/bin/env python3
"""生成具有精确毫米尺寸的 A4 AprilTag 36h11 标定板。"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

try:
    from .board_model import (
        DEFAULT_DICTIONARY,
        SCHEMA_VERSION,
        board_dimensions_mm,
        make_dictionary,
        sha256_file,
        validate_board_config,
    )
except ImportError:
    from board_model import (  # type: ignore
        DEFAULT_DICTIONARY,
        SCHEMA_VERSION,
        board_dimensions_mm,
        make_dictionary,
        sha256_file,
        validate_board_config,
    )


A4_WIDTH_MM = 210.0
A4_HEIGHT_MM = 297.0


def _mm_to_px(value_mm: float, dpi: int) -> int:
    return int(round(value_mm * dpi / 25.4))


def _marker_cells(dictionary, marker_id: int) -> np.ndarray:
    # AprilTag 36h11 = 6x6 数据 + 四周各 1 bit 黑边，共 8x8。
    side = int(dictionary.markerSize) + 2
    return cv2.aruco.generateImageMarker(
        dictionary, marker_id, side, borderBits=1)


def _svg_board(config: dict, page_width_mm: float,
               page_height_mm: float, top_margin_mm: float) -> str:
    board = validate_board_config(config)
    width_mm = board["board_width_mm"]
    height_mm = board["board_height_mm"]
    origin_x = (page_width_mm - width_mm) / 2.0
    origin_y = top_margin_mm
    if origin_x < 0 or origin_y + height_mm > page_height_mm - 30:
        raise ValueError("标定板无法放入当前纸张，请减小行列数或标签尺寸")

    dictionary = make_dictionary(board["dictionary"])
    marker_mm = board["marker_length_mm"]
    pitch_mm = marker_mm + board["marker_separation_mm"]
    marker_side = int(dictionary.markerSize) + 2
    cell_mm = marker_mm / marker_side

    parts = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<svg xmlns="http://www.w3.org/2000/svg" '
        'width="%.3fmm" height="%.3fmm" '
        'viewBox="0 0 %.3f %.3f">' %
        (page_width_mm, page_height_mm, page_width_mm, page_height_mm),
        '<rect width="100%" height="100%" fill="white"/>',
    ]
    marker_id = board["first_id"]
    for row in range(board["rows"]):
        for column in range(board["columns"]):
            cells = _marker_cells(dictionary, marker_id)
            marker_x = origin_x + column * pitch_mm
            marker_y = origin_y + row * pitch_mm
            for cell_y in range(marker_side):
                for cell_x in range(marker_side):
                    if int(cells[cell_y, cell_x]) == 0:
                        parts.append(
                            '<rect x="%.6f" y="%.6f" '
                            'width="%.6f" height="%.6f" fill="black"/>' %
                            (marker_x + cell_x * cell_mm,
                             marker_y + cell_y * cell_mm,
                             cell_mm, cell_mm))
            marker_id += 1

    scale_y = min(page_height_mm - 22.0,
                  origin_y + height_mm + 20.0)
    scale_x0 = (page_width_mm - 100.0) / 2.0
    scale_x1 = scale_x0 + 100.0
    parts.extend([
        '<line x1="%.3f" y1="%.3f" x2="%.3f" y2="%.3f" '
        'stroke="black" stroke-width="0.4"/>' %
        (scale_x0, scale_y, scale_x1, scale_y),
        '<line x1="%.3f" y1="%.3f" x2="%.3f" y2="%.3f" '
        'stroke="black" stroke-width="0.4"/>' %
        (scale_x0, scale_y - 2, scale_x0, scale_y + 2),
        '<line x1="%.3f" y1="%.3f" x2="%.3f" y2="%.3f" '
        'stroke="black" stroke-width="0.4"/>' %
        (scale_x1, scale_y - 2, scale_x1, scale_y + 2),
        '<text x="%.3f" y="%.3f" text-anchor="middle" '
        'font-family="sans-serif" font-size="4">100 mm - print at 100%%</text>' %
        (page_width_mm / 2.0, scale_y + 6.0),
        '</svg>',
    ])
    return "\n".join(parts) + "\n"


def _png_preview(config: dict, dpi: int, page_width_mm: float,
                 page_height_mm: float, top_margin_mm: float) -> np.ndarray:
    board = validate_board_config(config)
    width_px = _mm_to_px(page_width_mm, dpi)
    height_px = _mm_to_px(page_height_mm, dpi)
    canvas = np.full((height_px, width_px), 255, dtype=np.uint8)
    dictionary = make_dictionary(board["dictionary"])
    marker_px = _mm_to_px(board["marker_length_mm"], dpi)
    pitch_px = _mm_to_px(
        board["marker_length_mm"] + board["marker_separation_mm"], dpi)
    board_width_px = marker_px + (board["columns"] - 1) * pitch_px
    origin_x = (width_px - board_width_px) // 2
    origin_y = _mm_to_px(top_margin_mm, dpi)
    marker_id = board["first_id"]
    for row in range(board["rows"]):
        for column in range(board["columns"]):
            marker = cv2.aruco.generateImageMarker(
                dictionary, marker_id, marker_px, borderBits=1)
            x = origin_x + column * pitch_px
            y = origin_y + row * pitch_px
            canvas[y:y + marker_px, x:x + marker_px] = marker
            marker_id += 1

    board_bottom_mm = top_margin_mm + board["board_height_mm"]
    scale_y = _mm_to_px(
        min(page_height_mm - 22.0, board_bottom_mm + 20.0), dpi)
    scale_x0 = _mm_to_px((page_width_mm - 100.0) / 2.0, dpi)
    scale_x1 = scale_x0 + _mm_to_px(100.0, dpi)
    thickness = max(2, _mm_to_px(0.4, dpi))
    cv2.line(canvas, (scale_x0, scale_y), (scale_x1, scale_y), 0, thickness)
    tick = _mm_to_px(2.0, dpi)
    cv2.line(canvas, (scale_x0, scale_y - tick),
             (scale_x0, scale_y + tick), 0, thickness)
    cv2.line(canvas, (scale_x1, scale_y - tick),
             (scale_x1, scale_y + tick), 0, thickness)
    cv2.putText(canvas, "100 mm - PRINT AT 100%", (scale_x0, scale_y + 55),
                cv2.FONT_HERSHEY_SIMPLEX, 0.65, 0, 2, cv2.LINE_AA)
    return canvas


def generate(output_dir: str | Path, basename: str,
             columns: int = 5, rows: int = 6,
             marker_mm: float = 30.0, gap_mm: float = 8.0,
             first_id: int = 0, dpi: int = 300,
             top_margin_mm: float = 15.0) -> dict:
    if dpi < 72 or dpi > 1200:
        raise ValueError("dpi 必须是 72～1200")
    output = Path(output_dir)
    output.mkdir(parents=True, exist_ok=True)
    board_config = {
        "dictionary": DEFAULT_DICTIONARY,
        "columns": columns,
        "rows": rows,
        "first_id": first_id,
        "marker_length_mm": marker_mm,
        "marker_separation_mm": gap_mm,
    }
    normalized = validate_board_config(board_config)
    board_width_mm, board_height_mm = board_dimensions_mm(
        columns, rows, marker_mm, gap_mm)

    svg_path = output / (basename + ".svg")
    png_path = output / (basename + ".png")
    manifest_path = output / (basename + ".json")
    svg_path.write_text(
        _svg_board(board_config, A4_WIDTH_MM, A4_HEIGHT_MM, top_margin_mm),
        encoding="utf-8",
    )
    preview = _png_preview(
        board_config, dpi, A4_WIDTH_MM, A4_HEIGHT_MM, top_margin_mm)
    if not cv2.imwrite(str(png_path), preview):
        raise RuntimeError("PNG 标定板写入失败")

    manifest = {
        "schema_version": SCHEMA_VERSION,
        "board_type": "opencv_gridboard",
        "board": normalized,
        "page": {
            "name": "A4 portrait",
            "width_mm": A4_WIDTH_MM,
            "height_mm": A4_HEIGHT_MM,
            "top_margin_mm": float(top_margin_mm),
            "preview_dpi": int(dpi),
        },
        "coordinate_system": {
            "origin": "top-left outer corner of marker first_id",
            "x_axis": "right along printed board",
            "y_axis": "down along printed board",
            "z_axis": "right-handed +X cross +Y",
            "length_unit": "mm",
        },
        "print": {
            "primary_file": svg_path.name,
            "instruction": "Print SVG at 100 percent; disable fit-to-page",
            "verify_scale_bar_mm": 100.0,
            "expected_board_width_mm": board_width_mm,
            "expected_board_height_mm": board_height_mm,
        },
        "files": {
            "svg": {"name": svg_path.name,
                    "sha256": sha256_file(svg_path)},
            "png_preview": {"name": png_path.name,
                            "sha256": sha256_file(png_path)},
        },
    }
    manifest_path.write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    return {
        "svg": svg_path,
        "png": png_path,
        "manifest": manifest_path,
        "config": manifest,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="生成 A4 AprilTag 标定板")
    parser.add_argument("--output-dir", default="calibration_data/board")
    parser.add_argument("--basename", default="apriltag_36h11_5x6_a4")
    parser.add_argument("--columns", type=int, default=5)
    parser.add_argument("--rows", type=int, default=6)
    parser.add_argument("--marker-mm", type=float, default=30.0)
    parser.add_argument("--gap-mm", type=float, default=8.0)
    parser.add_argument("--first-id", type=int, default=0)
    parser.add_argument("--dpi", type=int, default=300)
    arguments = parser.parse_args()
    result = generate(
        arguments.output_dir, arguments.basename,
        columns=arguments.columns, rows=arguments.rows,
        marker_mm=arguments.marker_mm, gap_mm=arguments.gap_mm,
        first_id=arguments.first_id, dpi=arguments.dpi,
    )
    print("标定板已生成：")
    print("  可打印 SVG: %s" % result["svg"])
    print("  PNG 预览:   %s" % result["png"])
    print("  尺寸清单:   %s" % result["manifest"])
    print("打印时必须选择 100%，关闭适应页面，并实测 100 mm 标尺。")


if __name__ == "__main__":
    main()

