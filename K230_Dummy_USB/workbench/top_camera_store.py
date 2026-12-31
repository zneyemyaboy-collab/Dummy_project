"""俯视 K230 的离线证据与版本管理，独立于机械臂的活动标定。"""

from __future__ import annotations

import hashlib
import json
import re
from datetime import datetime, timezone
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import TYPE_CHECKING
from uuid import uuid4

from tools.calibration.board_model import load_board_manifest, sha256_file

if TYPE_CHECKING:
    from tools.imitation.cameras import CameraFrame

_DATA = Path(__file__).resolve().parents[1] / "calibration_data"
_BOARD = _DATA / "board" / "apriltag_36h11_5x6_a4.json"
_VERSION = re.compile(r"[0-9]{8}T[0-9]{12}Z_[0-9a-f]{12}")
_GROUPS = {"plane": ("fit", "verify"), "intrinsics": ("views",)}


def _groups(kind: str) -> tuple[str, ...]:
    if not isinstance(kind, str) or kind not in _GROUPS:
        raise ValueError("未知俯视相机标定类型")
    return _GROUPS[kind]


def _accepted(data: dict, kind: str) -> bool:
    quality = data.get("quality")
    return data.get("kind") == kind and isinstance(quality, dict) and quality.get("accepted") is True


def _read(path: Path) -> dict:
    if path.resolve() != path:
        raise ValueError("标定路径不能重定向")
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("标定文件格式错误")
    return data


class CalibrationStore:
    def __init__(self, root: Path | None = None):
        self.root = (Path(root) if root is not None else _DATA / "cam_top").resolve()
        manifest = load_board_manifest(_BOARD)
        self.board = manifest["board"]
        self._source = {
            "camera": "cam_top", "channel": 0, "rotate_180": False,
            "image": {"width": 640, "height": 480, "channel": 0, "rotate_180": False},
            "image_size": [640, 480], "board": self.board, "manifest_sha256": manifest["manifest_sha256"],
        }

    def save(self, kind: str, result: dict, batches: dict[str, list[CameraFrame]]) -> str:
        groups = _groups(kind)
        if set(batches) != set(groups) or not all(batches.values()):
            raise ValueError("标定帧分组不正确或为空")
        source = {**self._source, "kind": kind}
        if any(result.get(k, v) != v for k, v in source.items()):
            raise ValueError("结果与俯视相机配置不匹配")
        now = datetime.now(timezone.utc)
        version = now.strftime("%Y%m%dT%H%M%S%fZ_") + uuid4().hex[:12]
        self.root.mkdir(parents=True, exist_ok=True)
        # 先在同一文件系统写完整批次，最后一次性发布，失败时不遗留半个版本。
        with TemporaryDirectory(dir=self.root) as tmp:
            stage = Path(tmp) / version
            stage.mkdir()
            records = {}
            for group in groups:
                records[group] = []
                for i, frame in enumerate(batches[group]):
                    if getattr(frame, "name", "cam_top") != "cam_top" or not frame.jpeg:
                        raise ValueError("俯视相机帧无效")
                    filename = f"{group}_{i:04d}.jpg"
                    (stage / filename).write_bytes(frame.jpeg)
                    records[group].append({
                        "path": filename, "sha256": hashlib.sha256(frame.jpeg).hexdigest(),
                        "seq": frame.seq, "board_ms": frame.board_ms, "pc_time": frame.pc_time,
                    })
            data = {**result, **source, "version": version, "created_at": now.isoformat(),
                    "batches": records}
            (stage / "result.json").write_text(
                json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
            stage.rename(self.root / version)
        return version

    def load(self, version: str) -> dict:
        if not isinstance(version, str) or not _VERSION.fullmatch(version):
            raise ValueError("无效的标定版本号")
        data = _read(self.root / version / "result.json")
        _groups(data.get("kind"))
        expected = {**self._source, "version": version}
        if any(data.get(k) != v for k, v in expected.items()):
            raise ValueError("标定版本、相机配置或标定板清单不匹配")
        return data

    def versions(self, kind: str) -> list[str]:
        _groups(kind)
        if not self.root.is_dir():
            return []
        versions = []
        for path in self.root.iterdir():
            if _VERSION.fullmatch(path.name):
                try:
                    if _accepted(self.load(path.name), kind):
                        versions.append(path.name)
                except (OSError, ValueError):
                    continue
        return sorted(versions, reverse=True)

    def active(self, kind: str) -> dict | None:
        _groups(kind)
        try:
            pointer = _read(self.root / f"active_{kind}.json")
            data = self.load(pointer.get("version"))
        except (FileNotFoundError, ValueError):
            return None
        return data if _accepted(data, kind) else None

    def activate(self, kind: str, version: str) -> dict:
        groups = _groups(kind)
        data = self.load(version)
        if not _accepted(data, kind):
            raise ValueError("标定类型不匹配或未通过质量检查")
        # 只在切换时重新核对 JPEG，避免实时预览反复读取所有历史图片。
        batches = data.get("batches")
        for group in groups:
            records = batches.get(group) if isinstance(batches, dict) else None
            if not isinstance(records, list) or not records:
                raise ValueError("缺少原始标定帧")
            for i, record in enumerate(records):
                path = self.root / version / f"{group}_{i:04d}.jpg"
                if (not isinstance(record, dict) or record.get("path") != path.name
                        or path.resolve() != path or sha256_file(path) != record.get("sha256")):
                    raise ValueError("原始标定帧校验失败")
        with TemporaryDirectory(dir=self.root) as tmp:
            pointer = Path(tmp) / f"active_{kind}.json"
            pointer.write_text(json.dumps({"version": version}) + "\n", encoding="utf-8")
            pointer.replace(self.root / pointer.name)
        return data
