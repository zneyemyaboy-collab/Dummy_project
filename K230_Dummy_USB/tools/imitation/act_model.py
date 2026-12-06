"""ACT (Action Chunking with Transformers) 双视角模仿学习策略模型（PyTorch 独立实现）。

特点：
- 不依赖外部 lerobot/ffmpeg/pyav，云端任意 PyTorch GPU 环境与本地 Windows CPU 环境开箱即用；
- 支持单视角或双视角（cam_top + cam_wrist）ResNet18 视觉编码器；
- 训练时带 CVAE 隐变量处理多模态演示，推理时零采样 + Temporal Ensembling 平滑执行；
- 归一化均值/方差直接打包进 checkpoint（.pt），本地部署零配置对齐。
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Optional

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from torchvision.models import ResNet18_Weights, resnet18


@dataclass
class ACTConfig:
    state_dim: int = 7
    action_dim: int = 7
    chunk_size: int = 30                  # 15 Hz × 2.0 s
    d_model: int = 256
    nhead: int = 4
    num_encoder_layers: int = 4
    num_decoder_layers: int = 4
    dim_feedforward: int = 1024
    dropout: float = 0.1
    latent_dim: int = 32
    kl_weight: float = 10.0
    camera_names: tuple[str, ...] = ("cam_top", "cam_wrist")
    img_size: tuple[int, int] = (224, 224)
    pretrained_backbone: bool = True
    # V2 高精度选项（默认值严格兼容 V1 checkpoint：layer4 + 1D PE）
    backbone_stage: str = "layer4"        # "layer3" (stride=16, 4× 密网格) 或 "layer4" (stride=32)
    pos_embed_2d: bool = False            # True = 标准 DETR/ACT 2D (row, col) 空间位置编码

    def to_dict(self) -> dict:
        d = asdict(self)
        d["camera_names"] = list(self.camera_names)
        d["img_size"] = list(self.img_size)
        return d

    @classmethod
    def from_dict(cls, data: dict) -> "ACTConfig":
        valid_fields = set(cls.__dataclass_fields__.keys())
        d = {k: v for k, v in dict(data).items() if k in valid_fields}
        d["camera_names"] = tuple(d.get("camera_names", ("cam_top", "cam_wrist")))
        d["img_size"] = tuple(int(x) for x in d.get("img_size", (224, 224)))
        d.setdefault("backbone_stage", "layer4")
        d.setdefault("pos_embed_2d", False)
        return cls(**d)


def _sinusoid_pe(length: int, d_model: int) -> torch.Tensor:
    pe = torch.zeros(length, d_model)
    pos = torch.arange(0, length, dtype=torch.float32).unsqueeze(1)
    div = torch.exp(torch.arange(0, d_model, 2, dtype=torch.float32) * (-math.log(10000.0) / d_model))
    pe[:, 0::2] = torch.sin(pos * div)
    pe[:, 1::2] = torch.cos(pos * div)
    return pe.unsqueeze(0)  # (1, L, D)


def _sinusoid_pe_2d(h: int, w: int, d_model: int) -> torch.Tensor:
    """标准 2D 正弦空间位置编码：前半通道编码行坐标 y，后半通道编码列坐标 x。"""
    if d_model % 4 != 0:
        raise ValueError(f"2D 位置编码要求 d_model 为 4 的倍数，收到 {d_model}")
    half = d_model // 2
    div = torch.exp(torch.arange(0, half, 2, dtype=torch.float32) * (-math.log(10000.0) / half))
    y_pos = torch.arange(h, dtype=torch.float32).unsqueeze(1)  # (H, 1)
    x_pos = torch.arange(w, dtype=torch.float32).unsqueeze(1)  # (W, 1)
    pe_y = torch.zeros(h, half)
    pe_y[:, 0::2] = torch.sin(y_pos * div)
    pe_y[:, 1::2] = torch.cos(y_pos * div)
    pe_x = torch.zeros(w, half)
    pe_x[:, 0::2] = torch.sin(x_pos * div)
    pe_x[:, 1::2] = torch.cos(x_pos * div)
    grid_y = pe_y.unsqueeze(1).expand(h, w, half)
    grid_x = pe_x.unsqueeze(0).expand(h, w, half)
    pe_2d = torch.cat([grid_y, grid_x], dim=-1).reshape(1, h * w, d_model)
    return pe_2d


class ResNetBackbone(nn.Module):
    """提取 ResNet18 空间特征图并投影到 d_model（支持 V1 layer4 与 V2 高分辨率 layer3）。"""

    def __init__(self, d_model: int, pretrained: bool = True, stage: str = "layer4"):
        super().__init__()
        if stage not in ("layer3", "layer4"):
            raise ValueError(f"不支持的 backbone_stage: {stage}（可选 layer3 / layer4）")
        self.stage = stage
        weights = ResNet18_Weights.DEFAULT if pretrained else None
        net = resnet18(weights=weights)
        layers = [
            net.conv1, net.bn1, net.relu, net.maxpool,
            net.layer1, net.layer2, net.layer3,
        ]
        in_ch = 256
        if stage == "layer4":
            layers.append(net.layer4)
            in_ch = 512
        self.stem_and_layers = nn.Sequential(*layers)
        self.proj = nn.Conv2d(in_ch, d_model, kernel_size=1)

    def forward_with_hw(self, x: torch.Tensor) -> tuple[torch.Tensor, tuple[int, int]]:
        feat = self.proj(self.stem_and_layers(x))   # (B, D, H', W')
        h_p, w_p = int(feat.shape[2]), int(feat.shape[3])
        return feat.flatten(2).transpose(1, 2), (h_p, w_p)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        tok, _ = self.forward_with_hw(x)
        return tok


class ACTPolicy(nn.Module):
    """双视角 ACT 策略网络。"""

    def __init__(self, cfg: ACTConfig):
        super().__init__()
        self.cfg = cfg
        d = cfg.d_model

        # 每个相机独立 ResNet18 视觉主干（cam_top 全局语义与 cam_wrist 局部指尖语义差异大，独立更准）
        self.backbones = nn.ModuleDict({
            cam: ResNetBackbone(d, pretrained=cfg.pretrained_backbone, stage=cfg.backbone_stage)
            for cam in cfg.camera_names
        })
        self.cam_embed = nn.ParameterDict({
            cam: nn.Parameter(torch.randn(1, 1, d) * 0.02)
            for cam in cfg.camera_names
        })

        # 状态与隐变量投影
        self.state_proj = nn.Linear(cfg.state_dim, d)
        self.latent_out_proj = nn.Linear(cfg.latent_dim, d)
        self.special_pos = nn.Parameter(torch.randn(1, 2, d) * 0.02)  # [z, state]

        # CVAE 编码器（仅训练阶段使用，把真实动作块压到 latent_dim）
        self.cvae_cls = nn.Parameter(torch.randn(1, 1, d) * 0.02)
        self.cvae_state_proj = nn.Linear(cfg.state_dim, d)
        self.cvae_action_proj = nn.Linear(cfg.action_dim, d)
        self.register_buffer("cvae_pe", _sinusoid_pe(cfg.chunk_size + 2, d), persistent=False)
        cvae_layer = nn.TransformerEncoderLayer(
            d_model=d, nhead=cfg.nhead, dim_feedforward=cfg.dim_feedforward,
            dropout=cfg.dropout, batch_first=True, norm_first=True,
        )
        self.cvae_encoder = nn.TransformerEncoder(cvae_layer, num_layers=2, enable_nested_tensor=False)
        self.latent_head = nn.Linear(d, cfg.latent_dim * 2)

        # 主策略 Transformer Encoder-Decoder
        enc_layer = nn.TransformerEncoderLayer(
            d_model=d, nhead=cfg.nhead, dim_feedforward=cfg.dim_feedforward,
            dropout=cfg.dropout, batch_first=True, norm_first=True,
        )
        dec_layer = nn.TransformerDecoderLayer(
            d_model=d, nhead=cfg.nhead, dim_feedforward=cfg.dim_feedforward,
            dropout=cfg.dropout, batch_first=True, norm_first=True,
        )
        self.encoder = nn.TransformerEncoder(enc_layer, num_layers=cfg.num_encoder_layers, enable_nested_tensor=False)
        self.decoder = nn.TransformerDecoder(dec_layer, num_layers=cfg.num_decoder_layers)
        self.action_queries = nn.Parameter(torch.randn(1, cfg.chunk_size, d) * 0.02)
        self.action_head = nn.Linear(d, cfg.action_dim)

    def _encode_cvae(self, state: torch.Tensor, actions: torch.Tensor,
                     is_pad: Optional[torch.Tensor] = None) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        bsz = state.shape[0]
        cls_tok = self.cvae_cls.expand(bsz, -1, -1)
        st_tok = self.cvae_state_proj(state).unsqueeze(1)
        act_tok = self.cvae_action_proj(actions)
        seq = torch.cat([cls_tok, st_tok, act_tok], dim=1) + self.cvae_pe[:, :actions.shape[1] + 2, :]

        pad_mask = None
        if is_pad is not None:
            prefix = torch.zeros((bsz, 2), dtype=torch.bool, device=state.device)
            pad_mask = torch.cat([prefix, is_pad], dim=1)
        h = self.cvae_encoder(seq, src_key_padding_mask=pad_mask)
        stats = self.latent_head(h[:, 0])
        mu, logvar = stats.chunk(2, dim=-1)
        std = torch.exp(0.5 * logvar.clamp(-10.0, 10.0))
        z = mu + torch.randn_like(std) * std
        return z, mu, logvar

    def forward(
        self,
        images: dict[str, torch.Tensor],
        state: torch.Tensor,
        actions: Optional[torch.Tensor] = None,
        is_pad: Optional[torch.Tensor] = None,
        dim_weights: Optional[torch.Tensor] = None,
    ) -> dict[str, torch.Tensor]:
        bsz = state.shape[0]
        device = state.device

        if actions is not None:
            z, mu, logvar = self._encode_cvae(state, actions, is_pad)
        else:
            z = torch.zeros((bsz, self.cfg.latent_dim), device=device, dtype=state.dtype)
            mu = logvar = None

        z_tok = self.latent_out_proj(z).unsqueeze(1)
        st_tok = self.state_proj(state).unsqueeze(1)
        special = torch.cat([z_tok, st_tok], dim=1) + self.special_pos

        vis_tokens = []
        for cam in self.cfg.camera_names:
            tok, (h_p, w_p) = self.backbones[cam].forward_with_hw(images[cam])  # (B, N, D)
            if self.cfg.pos_embed_2d:
                pe = _sinusoid_pe_2d(h_p, w_p, self.cfg.d_model).to(device=device, dtype=tok.dtype)
            else:
                pe = _sinusoid_pe(tok.shape[1], self.cfg.d_model).to(device=device, dtype=tok.dtype)
            vis_tokens.append(tok + pe + self.cam_embed[cam])

        src = torch.cat([special] + vis_tokens, dim=1)
        memory = self.encoder(src)
        tgt = self.action_queries.expand(bsz, -1, -1)
        hs = self.decoder(tgt, memory)
        pred_actions = self.action_head(hs)

        out = {"pred_actions": pred_actions}
        if actions is not None:
            l1_all = F.l1_loss(pred_actions, actions, reduction="none")  # (B, K, A)
            if dim_weights is not None:
                dw = dim_weights.to(device=device, dtype=l1_all.dtype).view(1, 1, -1)
                l1_all = l1_all * dw
            if is_pad is not None:
                valid = (~is_pad).unsqueeze(-1).float()
                l1 = (l1_all * valid).sum() / valid.sum().clamp_min(1.0)
            else:
                l1 = l1_all.mean()
            kl = -0.5 * torch.mean(1.0 + logvar - mu.pow(2) - logvar.exp())
            out["l1_loss"] = l1
            out["kl_loss"] = kl
            out["loss"] = l1 + self.cfg.kl_weight * kl
        return out


class TemporalEnsembler:
    """ACT 推理期时间集成（指数衰减加权平均重叠的动作块，极大消除抖动）。"""

    def __init__(self, chunk_size: int, action_dim: int, k: float = 0.01):
        self.chunk_size = int(chunk_size)
        self.action_dim = int(action_dim)
        self.k = float(k)
        self._chunks: list[tuple[int, np.ndarray]] = []
        self._step = 0

    def reset(self) -> None:
        self._chunks.clear()
        self._step = 0

    def update(self, predicted_chunk: np.ndarray) -> np.ndarray:
        """输入当前步预测的 (chunk_size, action_dim)，返回平滑后的当前步动作 (action_dim,)。"""
        chunk = np.asarray(predicted_chunk, dtype=np.float32)
        t = self._step
        self._chunks.append((t, chunk))
        # 只保留覆盖当前步 t 的历史块
        self._chunks = [(t0, c) for (t0, c) in self._chunks if t - t0 < self.chunk_size]

        actions = np.stack([c[t - t0] for (t0, c) in self._chunks], axis=0)
        # 越早的块权重越小（与原论文 exp(-k * i) 一致）
        weights = np.exp(-self.k * np.arange(len(actions), dtype=np.float32))
        weights /= weights.sum()
        self._step += 1
        return (actions * weights[:, None]).sum(axis=0)


def save_checkpoint(path: Path, model: ACTPolicy, norm_stats: dict, extra: Optional[dict] = None) -> None:
    payload = {
        "config": model.cfg.to_dict(),
        "norm_stats": norm_stats,
        "model_state": model.state_dict(),
        "extra": extra or {},
    }
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    torch.save(payload, path)


def load_checkpoint(path: Path, device: str | torch.device = "cpu") -> tuple[ACTPolicy, dict, dict]:
    ckpt = torch.load(path, map_location=device, weights_only=False)
    cfg = ACTConfig.from_dict(ckpt["config"])
    # 加载权重时无需联网下载 ImageNet 预训练权重
    cfg.pretrained_backbone = False
    model = ACTPolicy(cfg).to(device)
    model.load_state_dict(ckpt["model_state"])
    model.eval()
    return model, ckpt["norm_stats"], ckpt.get("extra", {})
