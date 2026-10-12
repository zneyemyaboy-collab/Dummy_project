"""AprilTag GridBoard 配置、校验和 OpenCV 对象构造。"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any

import cv2
import numpy as np


SCHEMA_VERSION = 1
DEFAULT_DICTIONARY = "DICT_APRILTAG_36h11"


def dictionary_id(name: str) -> int:
    """把受支持的字典名称转换为 OpenCV 常量。"""
    if name != DEFAULT_DICTIONARY:
        raise ValueError("当前仅支持 DICT_APRILTAG_36h11")
    value = getattr(cv2.aruco, name, None)
    if value is None:
        raise RuntimeError("当前 OpenCV 不支持 %s" % name)
    return int(value)


def make_dictionary(name: str = DEFAULT_DICTIONARY):
    return cv2.aruco.getPredefinedDictionary(dictionary_id(name))


def board_dimensions_mm(columns: int, rows: int, marker_mm: float,
                        gap_mm: float) -> tuple[float, float]:
    width = columns * marker_mm + (columns - 1) * gap_mm
    height = rows * marker_mm + (rows - 1) * gap_mm
    return float(width), float(height)


def validate_board_config(config: dict[str, Any]) -> dict[str, Any]:
    """校验并返回归一化的标定板配置。"""
    required = (
        "dictionary", "columns", "rows", "first_id",
        "marker_length_mm", "marker_separation_mm",
    )
    for key in required:
        if key not in config:
            raise ValueError("标定板配置缺少字段: %s" % key)

    columns = int(config["columns"])
    rows = int(config["rows"])
    first_id = int(config["first_id"])
    marker_mm = float(config["marker_length_mm"])
    gap_mm = float(config["marker_separation_mm"])
    if columns < 2 or rows < 2:
        raise ValueError("标定板至少需要 2x2 个标签")
    if marker_mm <= 0 or gap_mm <= 0:
        raise ValueError("标签尺寸和间距必须大于 0")
    if first_id < 0:
        raise ValueError("first_id 不能为负数")

    dictionary_name = str(config["dictionary"])
    dictionary = make_dictionary(dictionary_name)
    max_markers = int(dictionary.bytesList.shape[0])
    if first_id + columns * rows > max_markers:
        raise ValueError("标签编号超出字典范围")

    width_mm, height_mm = board_dimensions_mm(
        columns, rows, marker_mm, gap_mm)
    return {
        "dictionary": dictionary_name,
        "columns": columns,
        "rows": rows,
        "first_id": first_id,
        "marker_length_mm": marker_mm,
        "marker_separation_mm": gap_mm,
        "board_width_mm": width_mm,
        "board_height_mm": height_mm,
    }


def make_board(config: dict[str, Any]):
    normalized = validate_board_config(config)
    ids = np.arange(
        normalized["first_id"],
        normalized["first_id"] +
        normalized["columns"] * normalized["rows"],
        dtype=np.int32,
    )
    return cv2.aruco.GridBoard(
        (normalized["columns"], normalized["rows"]),
        normalized["marker_length_mm"],
        normalized["marker_separation_mm"],
        make_dictionary(normalized["dictionary"]),
        ids,
    )


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while True:
            chunk = stream.read(65536)
            if not chunk:
                break
            digest.update(chunk)
    return digest.hexdigest()


def load_board_manifest(path: str | Path) -> dict[str, Any]:
    manifest_path = Path(path)
    data = json.loads(manifest_path.read_text(encoding="utf-8"))
    if data.get("schema_version") != SCHEMA_VERSION:
        raise ValueError("不支持的标定板 schema_version")
    normalized = validate_board_config(data["board"])
    result = dict(data)
    result["board"] = normalized
    result["manifest_path"] = str(manifest_path.resolve())
    result["manifest_sha256"] = sha256_file(manifest_path)
    return result

