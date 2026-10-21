"""预设姿态：固件 resting、抓取观察位（取自 auto_grasp，单一来源）和用户保存的姿态。"""

from __future__ import annotations

import json
import math
import threading
from datetime import datetime
from pathlib import Path

from canmv.dummy_interface import JOINT_LIMITS_DEG


ROOT = Path(__file__).resolve().parents[1]
USER_POSES_PATH = ROOT / "calibration_data" / "workbench" / "poses.json"


def builtin_poses():
    from tools.grasp.auto_grasp import BOARD_OBSERVATION_POSES, RESTING_JOINTS_DEG

    poses = [("Resting（固件同款）", tuple(float(v) for v in RESTING_JOINTS_DEG))]
    poses += [("观察位 %d" % (index + 1), tuple(float(v) for v in joints))
              for index, joints in enumerate(BOARD_OBSERVATION_POSES)]
    return poses


def place_position_xy(text):
    """“放置位置”输入 → 纸面 (x, y) mm：一个整数 = 标签格号（中心 15+38·列, 15+38·行），两个数 = x y。"""
    parts = text.replace(",", " ").replace("，", " ").replace("格", " ").replace("#", " ").split()
    try:
        values = [float(v) for v in parts]
    except ValueError:
        raise ValueError("放置位置请填格号（如 12）或纸面 x y（mm）") from None
    if len(values) == 1 and values[0].is_integer() and 0 <= values[0] <= 29:
        tag = int(values[0])
        return 15.0 + 38.0 * (tag % 5), 15.0 + 38.0 * (tag // 5)
    if len(values) == 2:
        return values[0], values[1]
    raise ValueError("放置位置请填格号 0～29（如 12）或纸面 x y（mm）")


def validate_joints(joints):
    values = tuple(float(value) for value in joints)
    if len(values) != 6 or not all(math.isfinite(v) for v in values):
        raise ValueError("姿态必须是 6 个有限角度")
    for index, (value, (lower, upper)) in enumerate(zip(values, JOINT_LIMITS_DEG)):
        if not lower <= value <= upper:
            raise ValueError("J%d=%.2f° 超出限位" % (index + 1, value))
    return values


class PoseLibrary:
    def __init__(self, path: Path = USER_POSES_PATH):
        self.path = Path(path)
        self._lock = threading.Lock()

    def user_poses(self):
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
            return [(item["name"], validate_joints(item["joints_deg"]))
                    for item in data.get("poses", [])]
        except (OSError, ValueError, KeyError, TypeError):
            return []

    def all_poses(self):
        return builtin_poses() + [("★ " + name, joints) for name, joints in self.user_poses()]

    def save(self, name, joints):
        name = " ".join(str(name).split())[:40]
        if not name:
            raise ValueError("请填写姿态名称")
        joints = validate_joints(joints)
        with self._lock:
            poses = [item for item in self.user_poses() if item[0] != name]
            poses.append((name, joints))
            self.path.parent.mkdir(parents=True, exist_ok=True)
            payload = {"schema_version": 1,
                       "note": "工作台保存的关节角（实际角，度）；仅供载入为目标，不会自动执行",
                       "updated": datetime.now().isoformat(timespec="seconds"),
                       "poses": [{"name": n, "joints_deg": list(j)} for n, j in poses]}
            temporary = self.path.with_suffix(".tmp")
            temporary.write_text(json.dumps(payload, ensure_ascii=False, indent=2),
                                 encoding="utf-8")
            temporary.replace(self.path)
        return name

    def delete(self, name):
        with self._lock:
            poses = [item for item in self.user_poses() if item[0] != name]
            if not self.path.exists():
                return
            payload = json.loads(self.path.read_text(encoding="utf-8"))
            payload["poses"] = [{"name": n, "joints_deg": list(j)} for n, j in poses]
            self.path.write_text(json.dumps(payload, ensure_ascii=False, indent=2),
                                 encoding="utf-8")
