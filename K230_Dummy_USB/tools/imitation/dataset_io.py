"""模仿学习数据集读写、统计量计算与云端上传打包（零额外依赖：numpy + json + zipfile）。

目录结构：
  datasets/<task_name>/
    meta.json
    episode_0000/
      info.json
      data.npz          # timestamps, obs_state(T,7), action(T,7), cam_top_age_ms, cam_wrist_age_ms
      cam_top/000000.jpg ...
      cam_wrist/000000.jpg ...
"""

from __future__ import annotations

import json
import re
import time
import zipfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, Optional

import numpy as np

try:
    from tools.imitation.config import CAMERA_NAMES, DEFAULT_FPS, DEFAULT_IMG_HEIGHT, DEFAULT_IMG_WIDTH
except ImportError:
    CAMERA_NAMES = ("cam_top", "cam_wrist")
    DEFAULT_FPS = 15
    DEFAULT_IMG_WIDTH = 640
    DEFAULT_IMG_HEIGHT = 480

STATE_NAMES = ("j1_deg", "j2_deg", "j3_deg", "j4_deg", "j5_deg", "j6_deg", "gripper_0_1")
EP_PATTERN = re.compile(r"^episode_(\d{4,})$")


@dataclass
class RecordedStep:
    timestamp: float
    obs_state: np.ndarray          # (7,) float32: [j1..j6_deg, grip_0_1]
    action: np.ndarray             # (7,) float32: [j1..j6_deg, grip_0_1]
    images: dict[str, bytes]       # {"cam_top": jpg, "cam_wrist": jpg}
    ages_ms: dict[str, float]      # {"cam_top": age_ms, "cam_wrist": age_ms}
    sequences: dict[str, int] = field(default_factory=dict)
    sent_ns: dict[str, int] = field(default_factory=dict)


def list_episodes(dataset_dir: Path) -> list[Path]:
    root = Path(dataset_dir)
    if not root.is_dir():
        return []
    eps = [p for p in root.iterdir() if p.is_dir() and EP_PATTERN.match(p.name) and (p / "data.npz").is_file()]
    eps.sort(key=lambda p: int(EP_PATTERN.match(p.name).group(1)))
    return eps


def next_episode_index(dataset_dir: Path) -> int:
    eps = list_episodes(dataset_dir)
    if not eps:
        return 0
    return int(EP_PATTERN.match(eps[-1].name).group(1)) + 1


def save_episode(
    dataset_dir: Path,
    task_name: str,
    steps: list[RecordedStep],
    *,
    fps: int = DEFAULT_FPS,
    cameras: tuple[str, ...] = CAMERA_NAMES,
    image_size: tuple[int, int] = (DEFAULT_IMG_WIDTH, DEFAULT_IMG_HEIGHT),
) -> Path:
    if not steps:
        raise ValueError("空轨迹无法保存")
    root = Path(dataset_dir)
    root.mkdir(parents=True, exist_ok=True)

    idx = next_episode_index(root)
    ep_dir = root / f"episode_{idx:04d}"
    ep_dir.mkdir(parents=True, exist_ok=False)
    for cam in cameras:
        (ep_dir / cam).mkdir(parents=True, exist_ok=True)

    timestamps = np.array([s.timestamp for s in steps], dtype=np.float64)
    obs_state = np.stack([np.asarray(s.obs_state, dtype=np.float32) for s in steps], axis=0)
    action = np.stack([np.asarray(s.action, dtype=np.float32) for s in steps], axis=0)

    npz_kwargs = {
        "timestamps": timestamps,
        "obs_state": obs_state,
        "action": action,
    }
    max_age = {}
    repeated = {}
    for cam in cameras:
        if all(cam in s.sequences for s in steps):
            seq = np.asarray([s.sequences[cam] for s in steps], dtype=np.int64)
            npz_kwargs[f"{cam}_seq"] = seq
            repeated[cam] = int((np.diff(seq) == 0).sum())
        if all(cam in s.sent_ns for s in steps):
            npz_kwargs[f"{cam}_sent_ns"] = np.asarray([s.sent_ns[cam] for s in steps], dtype=np.int64)
        ages = np.array([float(s.ages_ms.get(cam, -1.0)) for s in steps], dtype=np.float32)
        npz_kwargs[f"{cam}_age_ms"] = ages
        valid = ages[ages >= 0]
        max_age[cam] = round(float(valid.max()), 1) if len(valid) else -1.0
        cam_dir = ep_dir / cam
        for t, s in enumerate(steps):
            jpg = s.images.get(cam)
            if jpg is None:
                raise ValueError(f"第 {t} 帧缺少相机 {cam} 图像")
            (cam_dir / f"{t:06d}.jpg").write_bytes(jpg)

    if "cam_top_sent_ns" in npz_kwargs and "cam_wrist_sent_ns" in npz_kwargs:
        diff = npz_kwargs["cam_top_sent_ns"] - npz_kwargs["cam_wrist_sent_ns"]
        npz_kwargs["pair_skew_ms"] = np.abs(diff) / 1e6
    np.savez_compressed(ep_dir / "data.npz", **npz_kwargs)

    duration_s = float(timestamps[-1] - timestamps[0]) if len(timestamps) > 1 else 0.0
    fps_actual = (len(steps) - 1) / duration_s if duration_s > 1e-3 else float(fps)
    info = {
        "episode_index": idx,
        "task": task_name,
        "num_steps": len(steps),
        "duration_s": round(duration_s, 2),
        "fps_target": int(fps),
        "fps_actual": round(fps_actual, 2),
        "cameras": list(cameras),
        "max_camera_age_ms": max_age,
        "created_at": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    if repeated:
        info["repeated_steps"] = repeated
    if "pair_skew_ms" in npz_kwargs:
        info["pair_skew_p95_ms"] = float(np.percentile(npz_kwargs["pair_skew_ms"],95))
        info["camera_age_basis"] = "estimated_board_send"
    (ep_dir / "info.json").write_text(json.dumps(info, ensure_ascii=False, indent=2), encoding="utf-8")

    # Update dataset meta.json
    meta = {
        "format": "dummy_il_v1",
        "task": task_name,
        "fps": int(fps),
        "state_dim": len(STATE_NAMES),
        "action_dim": len(STATE_NAMES),
        "state_names": list(STATE_NAMES),
        "cameras": list(cameras),
        "image_size": [int(image_size[0]), int(image_size[1])],
        "num_episodes": len(list_episodes(root)),
        "updated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    (root / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    return ep_dir


def load_episode_arrays(ep_dir: Path) -> dict[str, np.ndarray]:
    with np.load(Path(ep_dir) / "data.npz") as z:
        return {k: z[k] for k in z.files}


def build_target_actions(
    obs_state: np.ndarray,
    action: np.ndarray,
    mode: str = "action",
    lead_steps: int = 2,
) -> np.ndarray:
    """构造监督动作序列 (T, 7)。

    - mode='action'：直接使用遥操作原始主手目标 action[t]（兼容 V1）。
    - mode='obs_next'（V2 推荐）：6 轴关节使用真机实测的未来平滑轨迹 obs_state[min(t+lead, T-1), :6]，
      彻底消除不同批次/手速造成的 15°~46° 主手超前滞后噪声；夹爪第 7 维无速度滞后，保留 action[t, 6]。
    """
    obs = np.asarray(obs_state, dtype=np.float32)
    act = np.asarray(action, dtype=np.float32)
    if mode == "action":
        return act.copy()
    if mode != "obs_next":
        raise ValueError(f"不支持的 target_mode: {mode}（可选 action / obs_next）")
    lead = max(1, int(lead_steps))
    n = len(obs)
    idx = np.minimum(np.arange(n) + lead, n - 1)
    target = act.copy()
    target[:, :6] = obs[idx, :6]
    return target


def compute_dataset_stats(
    dataset_dir: Path,
    eps: Optional[Iterable[Path]] = None,
    *,
    target_mode: str = "action",
    target_lead: int = 2,
) -> dict[str, list[float]]:
    ep_list = list(eps) if eps is not None else list_episodes(dataset_dir)
    if not ep_list:
        raise ValueError(f"数据集为空：{dataset_dir}")
    states, actions = [], []
    for ep in ep_list:
        arr = load_episode_arrays(ep)
        obs = arr["obs_state"]
        act = build_target_actions(obs, arr["action"], mode=target_mode, lead_steps=target_lead)
        states.append(obs)
        actions.append(act)
    all_s = np.concatenate(states, axis=0)
    all_a = np.concatenate(actions, axis=0)
    return {
        "state_mean": all_s.mean(axis=0, dtype=np.float64).tolist(),
        "state_std": np.maximum(all_s.std(axis=0, dtype=np.float64), 1e-2).tolist(),
        "action_mean": all_a.mean(axis=0, dtype=np.float64).tolist(),
        "action_std": np.maximum(all_a.std(axis=0, dtype=np.float64), 1e-2).tolist(),
    }


def pack_dataset_zip(
    dataset_dir: Path,
    out_zip: Optional[Path] = None,
    *,
    include_trainer: bool = True,
) -> Path:
    """将整个任务数据集打成单个 zip（JPEG 仅归档不二次压缩，速度极快），直接上传云端训练。
    当 include_trainer=True（默认）时，同步在 zip 根目录打包最新 act_model.py / dataset_io.py / train_act.py，
    上传云端解压后一条命令即可开训。"""
    root = Path(dataset_dir).resolve()
    if not root.is_dir():
        raise FileNotFoundError(f"数据集目录不存在：{root}")
    out = Path(out_zip) if out_zip else root.parent / f"{root.name}.zip"
    this_dir = Path(__file__).resolve().parent
    with zipfile.ZipFile(out, "w", compression=zipfile.ZIP_STORED) as zf:
        if include_trainer:
            for script_name in ("act_model.py", "dataset_io.py", "train_act.py"):
                sp = this_dir / script_name
                if sp.is_file():
                    zf.write(sp, arcname=script_name)
        for file_path in sorted(root.rglob("*")):
            if file_path.is_file():
                rel = file_path.relative_to(root.parent)
                zf.write(file_path, arcname=rel.as_posix())
    return out
