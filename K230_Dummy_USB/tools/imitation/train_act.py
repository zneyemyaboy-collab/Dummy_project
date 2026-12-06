#!/usr/bin/env python3
"""ACT (Action Chunking with Transformers) 云端 GPU 训练脚本（单文件独立可运行）。

在云端（AutoDL / Google Colab / Kaggle）只需拷贝 `act_model.py`、`dataset_io.py`、`train_act.py`
和打包好的数据集 zip，执行一条命令即可开始训练：

    python train_act.py --data_dir ./pick_blue_cube --out_dir ./runs/pick_blue_cube --epochs 300 --batch_size 32

训练完成后下载 `runs/<task>/best.pt` 回本地 Windows，用 `eval_policy.py` 即可真机闭环推理。
"""

from __future__ import annotations

import argparse
import csv
import io
import json
import math
import random
import sys
import time
from pathlib import Path
from typing import Optional

import numpy as np
import torch
from PIL import Image
from torch.utils.data import DataLoader, Dataset
from torchvision import transforms

# 兼容仓库内运行与云端平铺目录独立运行
_THIS_DIR = Path(__file__).resolve().parent
_ROOT = _THIS_DIR.parents[1] if len(_THIS_DIR.parents) >= 2 else _THIS_DIR
for _p in (_ROOT, _THIS_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

try:
    from tools.imitation.act_model import ACTConfig, ACTPolicy, save_checkpoint
    from tools.imitation.dataset_io import (
        build_target_actions,
        compute_dataset_stats,
        list_episodes,
        load_episode_arrays,
    )
except ImportError:
    from act_model import ACTConfig, ACTPolicy, save_checkpoint  # type: ignore
    from dataset_io import (  # type: ignore
        build_target_actions,
        compute_dataset_stats,
        list_episodes,
        load_episode_arrays,
    )


IMAGENET_MEAN = (0.485, 0.456, 0.406)
IMAGENET_STD = (0.229, 0.224, 0.225)


def parse_img_size(spec: str) -> tuple[int, int]:
    """解析图像尺寸：支持 '192,256' / '192x256'（高,宽）或单整数 '224'。"""
    s = str(spec).strip().lower().replace("x", ",")
    if "," in s:
        h, w = [int(v.strip()) for v in s.split(",", 1)]
        return (h, w)
    v = int(s)
    return (v, v)


class TrayRegionAugment:
    """仅作用于 cam_top 右上角托盘区域的随机扰动增强（模拟托盘里已有不同颜色方块或轻微移位），
    绝不触碰左下/中央桌面标定纸抓取工作区，提升连续多轮抓取时的抗干扰鲁棒性。"""

    # 模拟蓝/红/绿/木色方块及托盘阴影色（0..1 归一化 RGB）
    _PALETTE = (
        (0.12, 0.35, 0.78),  # 蓝方块
        (0.76, 0.22, 0.20),  # 红方块
        (0.20, 0.58, 0.28),  # 绿方块
        (0.72, 0.62, 0.44),  # 原木块
        (0.45, 0.40, 0.34),  # 托盘纸浆底色/阴影
    )

    def __init__(self, p: float = 0.35):
        self.p = float(p)

    def __call__(self, tensor: torch.Tensor) -> torch.Tensor:
        if self.p <= 0.0 or random.random() >= self.p:
            return tensor
        out = tensor.clone()
        _, h, w = out.shape
        # 右上角托盘 ROI（严格限定 x in [0.64, 0.96], y in [0.02, 0.42]，远离抓取工作区）
        x_min, x_max = int(w * 0.64), int(w * 0.96)
        y_min, y_max = int(h * 0.02), int(h * 0.42)
        n_patches = random.randint(1, 2)
        for _ in range(n_patches):
            pw = random.randint(max(4, int(w * 0.05)), max(6, int(w * 0.14)))
            ph = random.randint(max(4, int(h * 0.06)), max(6, int(h * 0.16)))
            x0 = random.randint(x_min, max(x_min, x_max - pw))
            y0 = random.randint(y_min, max(y_min, y_max - ph))
            color = random.choice(self._PALETTE)
            jitter = [max(0.0, min(1.0, c + random.uniform(-0.08, 0.08))) for c in color]
            patch = torch.tensor(jitter, dtype=out.dtype).view(3, 1, 1)
            alpha = random.uniform(0.65, 1.0)
            out[:, y0:y0 + ph, x0:x0 + pw] = alpha * patch + (1.0 - alpha) * out[:, y0:y0 + ph, x0:x0 + pw]
        return out


def build_image_transform(
    img_size: tuple[int, int],
    augment: bool,
    *,
    affine_aug: bool = False,
    tray_aug: bool = False,
) -> transforms.Compose:
    ops = [transforms.Resize(img_size, interpolation=transforms.InterpolationMode.BICUBIC)]
    if augment:
        ops.append(
            transforms.RandomApply(
                [transforms.ColorJitter(brightness=0.25, contrast=0.25, saturation=0.2, hue=0.03)],
                p=0.75,
            )
        )
        # V2 默认彻底关闭 RandomAffine（无标签校正的平移/缩放会给眼在手外定位注入 ±15 mm 噪声）
        if affine_aug:
            ops.append(transforms.RandomAffine(degrees=3.0, translate=(0.03, 0.03), scale=(0.96, 1.04)))
    ops.append(transforms.ToTensor())
    if augment and tray_aug:
        ops.append(TrayRegionAugment(p=0.35))
    ops.append(transforms.Normalize(mean=IMAGENET_MEAN, std=IMAGENET_STD))
    return transforms.Compose(ops)


class EpisodeChunkDataset(Dataset):
    """按时间步采样 (多视角图像, 归一化状态, 未来 chunk_size 步归一化动作, pad 掩码)。"""

    def __init__(
        self,
        episodes: list[Path],
        camera_names: tuple[str, ...],
        norm_stats: dict,
        chunk_size: int = 30,
        img_size: tuple[int, int] = (192, 256),
        augment: bool = True,
        *,
        affine_aug: bool = False,
        tray_aug: bool = False,
        target_mode: str = "action",
        target_lead: int = 2,
        cache_images: bool = False,
    ):
        self.camera_names = tuple(camera_names)
        self.chunk_size = int(chunk_size)
        self.tf_by_cam = {
            cam: build_image_transform(
                img_size,
                augment=augment,
                affine_aug=affine_aug,
                # 托盘区防干扰增强仅作用于全局俯视相机 cam_top，绝不遮挡腕部特写 cam_wrist
                tray_aug=(tray_aug and cam == "cam_top"),
            )
            for cam in self.camera_names
        }
        self.cache_images = bool(cache_images)

        self.s_mean = np.asarray(norm_stats["state_mean"], dtype=np.float32)
        self.s_std = np.asarray(norm_stats["state_std"], dtype=np.float32)
        self.a_mean = np.asarray(norm_stats["action_mean"], dtype=np.float32)
        self.a_std = np.asarray(norm_stats["action_std"], dtype=np.float32)

        self.ep_data = []
        self.jpeg_cache: dict[tuple[int, str, int], bytes] = {}
        self.index: list[tuple[int, int]] = []
        for ep_i, ep_dir in enumerate(episodes):
            arr = load_episode_arrays(ep_dir)
            obs = arr["obs_state"].astype(np.float32)
            act = build_target_actions(obs, arr["action"], mode=target_mode, lead_steps=target_lead)
            length = len(obs)
            self.ep_data.append((ep_dir, obs, act))
            for t in range(length):
                self.index.append((ep_i, t))
                if self.cache_images:
                    for cam in self.camera_names:
                        self.jpeg_cache[(ep_i, cam, t)] = (ep_dir / cam / f"{t:06d}.jpg").read_bytes()

    def __len__(self) -> int:
        return len(self.index)

    def __getitem__(self, idx: int) -> dict:
        ep_i, t = self.index[idx]
        ep_dir, obs, act = self.ep_data[ep_i]
        length = len(obs)

        state = (obs[t] - self.s_mean) / self.s_std

        end = min(length, t + self.chunk_size)
        chunk_raw = act[t:end]
        valid_len = len(chunk_raw)
        if valid_len < self.chunk_size:
            pad_n = self.chunk_size - valid_len
            pad_tail = np.repeat(chunk_raw[-1:], pad_n, axis=0)
            chunk_raw = np.concatenate([chunk_raw, pad_tail], axis=0)
            is_pad = np.zeros(self.chunk_size, dtype=bool)
            is_pad[valid_len:] = True
        else:
            is_pad = np.zeros(self.chunk_size, dtype=bool)

        chunk_norm = (chunk_raw - self.a_mean) / self.a_std

        imgs = {}
        for cam in self.camera_names:
            tf = self.tf_by_cam[cam]
            if self.cache_images:
                raw = self.jpeg_cache[(ep_i, cam, t)]
                with Image.open(io.BytesIO(raw)) as im:
                    imgs[cam] = tf(im.convert("RGB"))
            else:
                jpg_path = ep_dir / cam / f"{t:06d}.jpg"
                with Image.open(jpg_path) as im:
                    imgs[cam] = tf(im.convert("RGB"))

        return {
            "images": imgs,
            "state": torch.from_numpy(state),
            "actions": torch.from_numpy(chunk_norm),
            "is_pad": torch.from_numpy(is_pad),
        }


def _make_grad_scaler(enabled: bool):
    """兼容 PyTorch 2.0~2.6+ 的 GradScaler 构造，避免云端不同版本镜像报 TypeError。"""
    if hasattr(torch, "amp") and hasattr(torch.amp, "GradScaler"):
        try:
            return torch.amp.GradScaler("cuda", enabled=enabled)
        except TypeError:
            pass
    return torch.cuda.amp.GradScaler(enabled=enabled)


def seed_everything(seed: int) -> None:
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(seed)


def train(args: argparse.Namespace) -> Path:
    seed_everything(args.seed)
    data_dir = Path(args.data_dir)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    meta_path = data_dir / "meta.json"
    meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.is_file() else {}
    camera_names = tuple(args.cameras.split(",")) if args.cameras else tuple(meta.get("cameras", ("cam_top", "cam_wrist")))

    episodes = list_episodes(data_dir)
    if not episodes:
        raise RuntimeError(f"在 {data_dir} 中未找到任何 episode_XXXX 目录")

    # 按 episode 划分训练/验证集（至少保留 1 条验证集；仅 1 条时复用用于快速冒烟）
    shuffled = list(episodes)
    rng = random.Random(args.seed)
    rng.shuffle(shuffled)
    if len(shuffled) >= 5:
        n_val = max(1, int(round(len(shuffled) * args.val_ratio)))
        val_eps = sorted(shuffled[:n_val])
        train_eps = sorted(shuffled[n_val:])
    elif len(shuffled) >= 2:
        val_eps = [shuffled[0]]
        train_eps = sorted(shuffled[1:])
    else:
        val_eps = list(shuffled)
        train_eps = list(shuffled)

    img_hw = parse_img_size(args.img_size)
    norm_stats = compute_dataset_stats(
        data_dir, train_eps,
        target_mode=args.target_mode, target_lead=args.target_lead,
    )
    (out_dir / "norm_stats.json").write_text(json.dumps(norm_stats, indent=2), encoding="utf-8")

    train_ds = EpisodeChunkDataset(
        train_eps, camera_names, norm_stats,
        chunk_size=args.chunk_size, img_size=img_hw, augment=True,
        affine_aug=args.affine_aug, tray_aug=bool(args.tray_aug),
        target_mode=args.target_mode, target_lead=args.target_lead,
        cache_images=(not args.no_cache_images),
    )
    val_ds = EpisodeChunkDataset(
        val_eps, camera_names, norm_stats,
        chunk_size=args.chunk_size, img_size=img_hw, augment=False,
        affine_aug=False, tray_aug=False,
        target_mode=args.target_mode, target_lead=args.target_lead,
        cache_images=(not args.no_cache_images),
    )

    device = torch.device("cuda" if torch.cuda.is_available() and not args.cpu else "cpu")
    pin = device.type == "cuda"
    train_loader = DataLoader(
        train_ds, batch_size=min(args.batch_size, len(train_ds)), shuffle=True,
        num_workers=args.num_workers, pin_memory=pin, drop_last=len(train_ds) >= args.batch_size,
    )
    val_loader = DataLoader(
        val_ds, batch_size=min(args.batch_size, len(val_ds)), shuffle=False,
        num_workers=args.num_workers, pin_memory=pin,
    )

    cfg = ACTConfig(
        state_dim=len(norm_stats["state_mean"]),
        action_dim=len(norm_stats["action_mean"]),
        chunk_size=args.chunk_size,
        d_model=args.d_model,
        kl_weight=args.kl_weight,
        camera_names=camera_names,
        img_size=img_hw,
        pretrained_backbone=not args.no_pretrained,
        backbone_stage=args.backbone_stage,
        pos_embed_2d=(not args.no_pos_embed_2d),
    )
    model = ACTPolicy(cfg).to(device)

    # 动作各维度权重（可选略微提高夹爪第 7 维 L1 权重，让抓合/放爪脉冲干脆）
    dim_weights = torch.ones(cfg.action_dim, dtype=torch.float32, device=device)
    if cfg.action_dim >= 7 and args.gripper_loss_weight != 1.0:
        dim_weights[6] = float(args.gripper_loss_weight)

    # 视觉主干用较小学习率微调，Transformer 用标准学习率；带前 5% Epoch 线性 Warmup + 余弦衰减
    backbone_params = [p for n, p in model.named_parameters() if n.startswith("backbones.") and p.requires_grad]
    other_params = [p for n, p in model.named_parameters() if not n.startswith("backbones.") and p.requires_grad]
    optimizer = torch.optim.AdamW(
        [
            {"params": backbone_params, "lr": args.lr * 0.2},
            {"params": other_params, "lr": args.lr},
        ],
        weight_decay=1e-4,
    )
    warmup_epochs = max(1, int(round(args.epochs * 0.05))) if args.epochs >= 10 else 0

    def _lr_lambda(ep_idx: int) -> float:
        if warmup_epochs > 0 and ep_idx < warmup_epochs:
            return float(ep_idx + 1) / float(warmup_epochs)
        prog = float(ep_idx - warmup_epochs) / float(max(1, args.epochs - warmup_epochs))
        return 0.05 + 0.95 * 0.5 * (1.0 + math.cos(math.pi * min(1.0, prog)))

    scheduler = torch.optim.lr_scheduler.LambdaLR(optimizer, lr_lambda=_lr_lambda)
    use_amp = device.type == "cuda" and not args.no_amp
    scaler = _make_grad_scaler(use_amp)

    print(
        f"=== ACT V2 训练启动 ===\n"
        f"设备: {device} (AMP={use_amp}) | 相机: {camera_names} | 尺寸: {img_hw} | 主干: {cfg.backbone_stage} | 2D-PE={cfg.pos_embed_2d}\n"
        f"训练集: {len(train_eps)} episodes ({len(train_ds)} 样本) | 验证集: {len(val_eps)} episodes ({len(val_ds)} 样本)\n"
        f"目标: {args.target_mode}(lead={args.target_lead}) | 托盘增强={bool(args.tray_aug)} | Affine={args.affine_aug} | 爪权={args.gripper_loss_weight}\n"
        f"Chunk={cfg.chunk_size} | Epochs={args.epochs} (warmup={warmup_epochs}) | Batch={args.batch_size} | LR={args.lr} | KL={args.kl_weight}\n"
        f"输出目录: {out_dir}"
    )

    best_val_l1 = float("inf")
    best_path = out_dir / "best.pt"
    last_path = out_dir / "last.pt"
    csv_path = out_dir / "loss_curve.csv"

    with open(csv_path, "w", newline="", encoding="utf-8") as cf:
        writer = csv.writer(cf)
        writer.writerow(["epoch", "train_loss", "train_l1", "train_kl", "val_l1", "lr", "elapsed_s"])

        t_all = time.time()
        for epoch in range(1, args.epochs + 1):
            model.train()
            tr_loss = tr_l1 = tr_kl = 0.0
            n_batches = 0
            for batch in train_loader:
                imgs = {k: v.to(device, non_blocking=pin) for k, v in batch["images"].items()}
                st = batch["state"].to(device, non_blocking=pin)
                ac = batch["actions"].to(device, non_blocking=pin)
                pad = batch["is_pad"].to(device, non_blocking=pin)

                optimizer.zero_grad(set_to_none=True)
                with torch.amp.autocast("cuda", enabled=use_amp):
                    out = model(imgs, st, actions=ac, is_pad=pad, dim_weights=dim_weights)
                    loss = out["loss"]
                scaler.scale(loss).backward()
                scaler.unscale_(optimizer)
                torch.nn.utils.clip_grad_norm_(model.parameters(), 1.0)
                scaler.step(optimizer)
                scaler.update()

                tr_loss += float(loss.item())
                tr_l1 += float(out["l1_loss"].item())
                tr_kl += float(out["kl_loss"].item())
                n_batches += 1

            scheduler.step()
            tr_loss /= max(1, n_batches)
            tr_l1 /= max(1, n_batches)
            tr_kl /= max(1, n_batches)

            # 验证集按真实推理方式（z=0）计算 L1 误差，最能反映真机效果
            model.eval()
            val_l1_sum = 0.0
            val_n = 0
            with torch.no_grad():
                for batch in val_loader:
                    imgs = {k: v.to(device, non_blocking=pin) for k, v in batch["images"].items()}
                    st = batch["state"].to(device, non_blocking=pin)
                    ac = batch["actions"].to(device, non_blocking=pin)
                    pad = batch["is_pad"].to(device, non_blocking=pin)
                    with torch.amp.autocast("cuda", enabled=use_amp):
                        pred = model(imgs, st, actions=None)["pred_actions"]
                        diff = (pred - ac).abs()
                        valid = (~pad).unsqueeze(-1).float()
                        l1 = (diff * valid).sum() / valid.sum().clamp_min(1.0)
                    val_l1_sum += float(l1.item())
                    val_n += 1
            val_l1 = val_l1_sum / max(1, val_n)
            elapsed = time.time() - t_all
            lr_now = optimizer.param_groups[1]["lr"]
            writer.writerow([epoch, f"{tr_loss:.5f}", f"{tr_l1:.5f}", f"{tr_kl:.5f}", f"{val_l1:.5f}", f"{lr_now:.6f}", f"{elapsed:.1f}"])
            cf.flush()

            improved = val_l1 < best_val_l1
            if improved:
                best_val_l1 = val_l1
                save_checkpoint(best_path, model, norm_stats, extra={
                    "epoch": epoch, "val_l1": val_l1, "task": meta.get("task", data_dir.name),
                    "fps": meta.get("fps", 15),
                    "val_episodes": [p.name for p in val_eps],
                    "target_mode": args.target_mode,
                    "target_lead": args.target_lead,
                })

            if epoch == 1 or epoch % max(1, args.log_every) == 0 or epoch == args.epochs or improved:
                mark = " ★ NEW BEST" if improved else ""
                print(
                    f"[Epoch {epoch:03d}/{args.epochs}] "
                    f"train_l1={tr_l1:.4f} kl={tr_kl:.4f} | val_l1(z=0)={val_l1:.4f} | "
                    f"elapsed={elapsed:.0f}s{mark}",
                    flush=True,
                )

    save_checkpoint(last_path, model, norm_stats, extra={
        "epoch": args.epochs, "val_l1": val_l1, "task": meta.get("task", data_dir.name),
        "fps": meta.get("fps", 15),
        "val_episodes": [p.name for p in val_eps],
        "target_mode": args.target_mode,
        "target_lead": args.target_lead,
    })
    print(f"\n训练完成！最佳验证 L1 = {best_val_l1:.4f}，权重已保存至：{best_path}")
    return best_path


def parse_args(argv: Optional[list[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="ACT 双视角模仿学习云端 GPU 训练脚本")
    p.add_argument("--data_dir", required=True, help="数据集目录（含 meta.json 与 episode_XXXX）")
    p.add_argument("--out_dir", default="./runs/act_run", help="权重与日志输出目录")
    p.add_argument("--cameras", default="", help="逗号分隔相机名，留空自动从 meta.json 读取")
    p.add_argument("--epochs", type=int, default=200)
    p.add_argument("--batch_size", type=int, default=32)
    p.add_argument("--lr", type=float, default=1e-4)
    p.add_argument("--chunk_size", type=int, default=30)
    p.add_argument("--d_model", type=int, default=256)
    p.add_argument("--kl_weight", type=float, default=2.0, help="V2 默认 2.0（避免过强 KL 压制毫米级定位精度）")
    p.add_argument("--img_size", type=str, default="192,256",
                   help="图像尺寸 H,W（V2 双视角默认 192,256 保持 4:3 且本地 CPU 仅 44ms）或单整数")
    p.add_argument("--backbone_stage", choices=("layer3", "layer4"), default="layer3",
                   help="ResNet18 输出层级：layer3=stride16 4×密网格(V2默认), layer4=stride32(V1兼容)")
    p.add_argument("--no_pos_embed_2d", action="store_true", help="关闭 2D 空间位置编码（默认开启）")
    p.add_argument("--target_mode", choices=("obs_next", "action"), default="obs_next",
                   help="动作目标：obs_next=未来实测平滑关节轨迹(V2默认，消滞后), action=主手原始目标(V1)")
    p.add_argument("--target_lead", type=int, default=2, help="obs_next 模式的关节前瞻步数（默认 2 步 ≈ 133ms）")
    p.add_argument("--gripper_loss_weight", type=float, default=1.5, help="夹爪第 7 维 L1 损失权重（默认 1.5）")
    p.add_argument("--affine_aug", action="store_true", help="开启随机仿射平移/缩放（眼在手外默认关闭！）")
    p.add_argument("--tray_aug", action="store_true", help="开启 cam_top 右上角托盘防干扰遮挡增强（空盘单目标任务默认关闭）")
    p.add_argument("--no_cache_images", action="store_true", help="关闭内存预缓存 JPEG（内存紧张时启用）")
    p.add_argument("--val_ratio", type=float, default=0.15)
    p.add_argument("--num_workers", type=int, default=4)
    p.add_argument("--log_every", type=int, default=10)
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--cpu", action="store_true")
    p.add_argument("--no_amp", action="store_true")
    p.add_argument("--no_pretrained", action="store_true")
    return p.parse_args(argv)


if __name__ == "__main__":
    train(parse_args())
