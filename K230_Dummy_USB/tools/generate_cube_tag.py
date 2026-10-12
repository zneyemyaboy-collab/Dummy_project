#!/usr/bin/env python3
"""生成可按 100% 比例打印的 25 mm 正方体面 AprilTag SVG。

16h5 在 400x240 相机距离约 500 mm 时比 36h11 有更大的单格像素数。
贴片总尺寸 25x25 mm；黑色外框 20x20 mm；四周白边各 2.5 mm。
生成后仍须用卡尺量打印后的黑色外框边长，填写 MARKER_SIZE_MM。
"""

from pathlib import Path

import cv2
import numpy as np


FAMILY = "APRILTAG_16h5"
TAG_ID = 0
TILE_MM = 25.0
BLACK_MM = 20.0
CELLS = 6  # 4x4 码元，加四周各一格黑边。


def marker_grid():
    dictionary = cv2.aruco.getPredefinedDictionary(
        cv2.aruco.DICT_APRILTAG_16h5)
    bitmap = cv2.aruco.generateImageMarker(
        dictionary, TAG_ID, 600, borderBits=1)
    grid = [[int(bitmap[(row * 2 + 1) * 50, (col * 2 + 1) * 50])
             for col in range(CELLS)] for row in range(CELLS)]
    assert all(value == 0 for value in grid[0] + grid[-1])
    assert all(row[0] == 0 and row[-1] == 0 for row in grid)
    # 用独立的 OpenCV 检测器回读生成图，避免把错误字典/ID印到物块上。
    detector = cv2.aruco.ArucoDetector(dictionary)
    white_tile = np.full((750, 750), 255, dtype=np.uint8)
    white_tile[75:675, 75:675] = bitmap
    corners, ids, _ = detector.detectMarkers(white_tile)
    if ids is None or ids.flatten().tolist() != [TAG_ID] or len(corners) != 1:
        raise RuntimeError("生成的 AprilTag 未通过 OpenCV 回读")
    return grid


def _tile(group_x_mm, group_y_mm, grid):
    margin_mm = (TILE_MM - BLACK_MM) / 2.0
    cell_mm = BLACK_MM / CELLS
    lines = ['<g transform="translate(%.3f %.3f)">' %
             (group_x_mm, group_y_mm),
             '<rect x="0" y="0" width="25" height="25" fill="white"/>',
             '<rect x="2.5" y="2.5" width="20" height="20" fill="black"/>']
    for row in range(CELLS):
        for col in range(CELLS):
            if grid[row][col] == 255:
                lines.append(
                    '<rect x="%.6f" y="%.6f" width="%.6f" height="%.6f" fill="white"/>' %
                    (margin_mm + col * cell_mm,
                     margin_mm + row * cell_mm, cell_mm, cell_mm))
    lines.append('</g>')
    return "\n".join(lines)


def _svg(width_mm, height_mm, body):
    return ('<?xml version="1.0" encoding="UTF-8"?>\n'
            '<svg xmlns="http://www.w3.org/2000/svg" '
            'width="%gmm" height="%gmm" viewBox="0 0 %g %g">\n%s\n</svg>\n' %
            (width_mm, height_mm, width_mm, height_mm, body))


def main():
    grid = marker_grid()
    assets = Path(__file__).resolve().parents[1] / "assets"
    assets.mkdir(exist_ok=True)
    tile_path = assets / "cube_apriltag16h5_id0_25mm.svg"
    tile_path.write_text(_svg(25, 25, _tile(0, 0, grid)), encoding="utf-8")
    # 预览 PNG 不含可靠的打印尺寸信息；实际打印必须使用 SVG。
    preview = np.full((1000, 1000), 255, dtype=np.uint8)
    for row in range(CELLS):
        for col in range(CELLS):
            if grid[row][col] == 0:
                y0 = 100 + round(row * 800 / CELLS)
                y1 = 100 + round((row + 1) * 800 / CELLS)
                x0 = 100 + round(col * 800 / CELLS)
                x1 = 100 + round((col + 1) * 800 / CELLS)
                preview[y0:y1, x0:x1] = 0
    preview_path = assets / "cube_apriltag16h5_id0_preview.png"
    cv2.imencode(".png", preview)[1].tofile(preview_path)

    # A4 上重复四枚，保留裁切间距；100 mm 基准尺用于确认打印未缩放。
    pieces = ['<rect width="210" height="297" fill="white"/>']
    for x, y in ((25, 35), (65, 35), (25, 85), (65, 85)):
        pieces.append(_tile(x, y, grid))
        pieces.append('<text x="%g" y="%g" font-size="3" fill="black">'
                      '16h5 ID 0 | 25 mm tile</text>' % (x, y + 30))
    pieces.append('<line x1="25" y1="155" x2="125" y2="155" '
                  'stroke="black" stroke-width="0.35"/>')
    for x in range(25, 126, 10):
        pieces.append('<line x1="%d" y1="153" x2="%d" y2="157" '
                      'stroke="black" stroke-width="0.35"/>' % (x, x))
    pieces.append('<text x="25" y="163" font-size="3" fill="black">'
                  '100 mm reference - print at 100%, no fit-to-page</text>')
    sheet_path = assets / "cube_apriltag16h5_id0_A4.svg"
    sheet_path.write_text(_svg(210, 297, "\n".join(pieces)), encoding="utf-8")
    print("TAG_OK family=%s id=%d tile=25mm black=20mm" % (FAMILY, TAG_ID))
    print(tile_path)
    print(sheet_path)
    print(preview_path)


if __name__ == "__main__":
    main()
